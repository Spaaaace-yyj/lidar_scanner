"""Crash-recoverable project metadata and append-only scan archives."""
from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
import queue
import shutil
import threading
import time
import uuid
from datetime import datetime, timezone


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def atomic_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name('.' + path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        with temp.open('x', encoding='utf-8') as stream:
            json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write('\n')
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def write_pcd_from_binary(binary, destination):
    """Stream a canonical little-endian XYZI archive into a PCL-readable PCD."""
    binary, destination = Path(binary), Path(destination)
    size = binary.stat().st_size
    # A crash may leave the final point incomplete; never include that tail.
    count = size // 16
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n'
        'FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
        f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {count}\nDATA binary\n'
    ).encode('ascii')
    temporary = destination.with_suffix('.pcd.tmp')
    with binary.open('rb') as src, temporary.open('wb') as dst:
        dst.write(header)
        remaining = count * 16
        while remaining:
            block = src.read(min(4 * 1024 * 1024, remaining))
            if not block:
                raise OSError('点云归档长度在导出期间发生变化')
            dst.write(block)
            remaining -= len(block)
        dst.flush()
        os.fsync(dst.fileno())
    os.replace(temporary, destination)
    return count


class ProjectStore:
    SCHEMA = 1
    ACTIVE = {'starting', 'recording', 'finalizing'}

    def __init__(self, root):
        self.root = Path(root).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=True)

    def path(self, project_id):
        if not isinstance(project_id, str) or not project_id or '/' in project_id or '\\' in project_id:
            raise ValueError('无效的项目 ID')
        path = (self.root / project_id).resolve()
        if path.parent != self.root or path.is_symlink():
            raise ValueError('项目路径不在项目目录内')
        return path

    def load(self, project_id):
        path = self.path(project_id)
        with (path / 'project.json').open(encoding='utf-8') as stream:
            value = json.load(stream)
        if value.get('schema_version') != self.SCHEMA or value.get('id') != project_id:
            raise ValueError('项目元数据版本或 ID 不匹配')
        return value

    def save(self, project_id, **changes):
        value = self.load(project_id)
        value.update(changes, updated_at=utc_now())
        atomic_json(self.path(project_id) / 'project.json', value)
        return value

    def create(self, name, config, demo=False):
        name = str(name).strip()
        if not name or len(name) > 100:
            raise ValueError('项目名称须为 1–100 个字符')
        identity = datetime.now().strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:8]
        path = self.path(identity)
        path.mkdir()
        for child in ['capture', 'pointlio', 'config', 'logs']:
            (path / child).mkdir()
        value = {
            'schema_version': self.SCHEMA, 'id': identity, 'name': name,
            'created_at': utc_now(), 'updated_at': utc_now(), 'status': 'draft',
            'mode': 'demo' if demo else 'live', 'frame_id': config['map_frame'],
            'duration': 0.0, 'point_count': 0, 'frame_count': 0,
            'odometry_count': 0, 'error': '', 'artifacts': {},
        }
        atomic_json(path / 'project.json', value)
        atomic_json(path / 'config' / 'scanner.json', config)
        return value

    def list(self):
        result = []
        if not self.root.is_dir():
            return result
        for path in self.root.iterdir():
            if not path.is_dir() or path.name.startswith('.') or path.is_symlink():
                continue
            try:
                value = self.load(path.name)
                value['path'] = str(path)
                result.append(value)
            except (OSError, ValueError, KeyError):
                continue
        return sorted(result, key=lambda item: item['created_at'], reverse=True)

    def rename(self, project_id, name):
        name = str(name).strip()
        if not name or len(name) > 100:
            raise ValueError('项目名称须为 1–100 个字符')
        return self.save(project_id, name=name)

    def trash(self, project_id):
        if self.load(project_id)['status'] in self.ACTIVE:
            raise ValueError('正在采集的项目不能移入回收站')
        trash = self.root / '.trash'
        trash.mkdir(exist_ok=True)
        target = trash / (project_id + '_' + uuid.uuid4().hex[:8])
        shutil.move(str(self.path(project_id)), str(target))
        return str(target)

    def recover(self):
        """Recover unfinished projects after an application/OS crash; never resume mapping."""
        recovered = []
        for item in self.list():
            if item['status'] not in self.ACTIVE:
                continue
            path = self.path(item['id'])
            errors = ['上次采集未正常结束，已恢复现有数据；请新建项目扫描']
            binary = path / 'capture' / 'clouds.bin'
            count = 0
            if binary.exists():
                try:
                    count = write_pcd_from_binary(binary, path / 'map.pcd')
                except OSError as error:
                    errors.append(str(error))
            self.save(item['id'], status='interrupted', error='；'.join(errors),
                      point_count=count, recovered=True)
            recovered.append(item['id'])
        return recovered


class CaptureSink:
    """One writer thread. A bounded queue fails the scan rather than silently dropping data."""
    def __init__(self, project_path, budget, on_error):
        self.path = Path(project_path)
        self.budget = budget
        self.on_error = on_error
        self.queue = queue.Queue()
        self.lock = threading.Lock()
        self.pending_bytes = 0
        self.accepting = True
        self.error = ''
        self.started_ns = time.monotonic_ns()
        self.frame_count = self.point_count = self.odom_count = 0
        self.duration = 0.0
        self.last_pose_ns = -100_000_000
        self.thread = threading.Thread(target=self._run, name='capture-writer', daemon=True)
        self.thread.start()

    def _enqueue(self, kind, value, weight):
        with self.lock:
            if not self.accepting or self.error:
                return False
            if self.pending_bytes + weight > self.budget:
                self.error = '写盘队列已满，已终止采集以保护已有数据'
                self.accepting = False
                threading.Thread(target=self.on_error, args=(self.error,), daemon=True).start()
                return False
            self.pending_bytes += weight
            self.queue.put((kind, value, weight, max(0, time.monotonic_ns() - self.started_ns)))
        return True

    def cloud(self, points, stamp_ns):
        if len(points) % 16:
            raise ValueError('XYZI 数据长度无效')
        return self._enqueue('cloud', (points, int(stamp_ns)), len(points))

    def odometry(self, pose, stamp_ns):
        if len(pose) != 7 or not all(math.isfinite(v) for v in pose):
            raise ValueError('里程计位姿无效')
        return self._enqueue('pose', (list(pose), int(stamp_ns)), 256)

    def _run(self):
        try:
            with (self.path / 'capture' / 'clouds.bin').open('xb') as binary, \
                 (self.path / 'capture' / 'frames.jsonl').open('x', encoding='utf-8') as frames, \
                 (self.path / 'capture' / 'poses.jsonl').open('x', encoding='utf-8') as poses, \
                 (self.path / 'trajectory.tum').open('x', encoding='utf-8') as tum, \
                 (self.path / 'odometry.csv').open('x', newline='', encoding='utf-8') as odom:
                writer = csv.writer(odom)
                writer.writerow(['stamp_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
                last_flush = time.monotonic()
                while True:
                    item = self.queue.get()
                    if item is None:
                        break
                    kind, value, weight, elapsed = item
                    self.duration = elapsed / 1e9
                    if kind == 'cloud':
                        data, stamp = value
                        offset = binary.tell()
                        binary.write(data)
                        frames.write(json.dumps({'t_ns': elapsed, 'stamp_ns': stamp,
                                                 'offset': offset, 'count': len(data) // 16}) + '\n')
                        self.frame_count += 1
                        self.point_count += len(data) // 16
                    else:
                        pose, stamp = value
                        writer.writerow([stamp] + pose)
                        tum.write(f'{stamp // 1_000_000_000}.{stamp % 1_000_000_000:09d} ' +
                                  ' '.join(f'{v:.12g}' for v in pose) + '\n')
                        self.odom_count += 1
                        if elapsed - self.last_pose_ns >= 50_000_000:
                            poses.write(json.dumps({'t_ns': elapsed, 'pose': pose}) + '\n')
                            self.last_pose_ns = elapsed
                    with self.lock:
                        self.pending_bytes -= weight
                    if time.monotonic() - last_flush > 1.0:
                        for stream in [binary, frames, poses, tum, odom]:
                            stream.flush()
                        last_flush = time.monotonic()
                for stream in [binary, frames, poses, tum, odom]:
                    stream.flush()
                    os.fsync(stream.fileno())
        except Exception as error:
            with self.lock:
                self.error = '保存扫描数据失败：' + str(error)
                self.accepting = False
            self.on_error(self.error)

    def close(self):
        with self.lock:
            if self.accepting:
                self.accepting = False
            self.queue.put(None)
        self.thread.join(timeout=60)
        if self.thread.is_alive():
            raise TimeoutError('扫描数据仍在写盘，请保留工程目录并重新打开软件恢复')
        if (self.path / 'capture' / 'clouds.bin').exists():
            write_pcd_from_binary(self.path / 'capture' / 'clouds.bin', self.path / 'map.pcd')
        return {'duration': self.duration, 'point_count': self.point_count,
                'frame_count': self.frame_count, 'odometry_count': self.odom_count,
                'capture_error': self.error}
