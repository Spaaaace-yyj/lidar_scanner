#!/usr/bin/env python3
"""Two-pass DUFOMap 1.1.1 runner. Only one input scan is held in Python memory."""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/scanner_backend'))
from scanner_backend.dufomap_export import read_frame
from scanner_backend.storage import atomic_json, write_pcd_from_binary


def run(data, output, resolution=.1, d_s=.2, d_p=1, threads=4, min_range=.2, max_range=50.):
    import dufomap as package
    if package.__version__ != '1.1.1': raise ValueError('本工具验证版本为dufomap==1.1.1，请使用requirements-dufomap.txt')
    data, output = Path(data).expanduser().resolve(), Path(output).expanduser().resolve()
    manifest = json.loads((data / 'export.json').read_text())
    if manifest.get('state') != 'completed' or manifest.get('format') != 'dufomap-world-pcd-v1':
        raise ValueError('需要已完成的export_dufomap.py导出目录')
    files = sorted((data / 'pcd').glob('*.pcd'))
    if len(files) != manifest['frames'] or len(files) < 2: raise ValueError('导出帧文件数量不匹配')
    if output == data or data in output.parents: raise ValueError('结果目录须与输入导出目录分开')
    if not (np.isfinite([resolution, d_s, min_range, max_range]).all() and
            0 < resolution <= 10 and d_s >= 0 and d_p >= 0 and threads >= 1 and 0 <= min_range < max_range):
        raise ValueError('DUFOMap参数或距离范围无效')
    output.mkdir(parents=True, exist_ok=False)
    report = {'state': 'integrating', 'engine': 'dufomap', 'version': package.__version__,
              'input': str(data), 'frames': len(files), 'resolution': resolution,
              'd_s': d_s, 'd_p': d_p, 'threads': threads, 'min_range': min_range,
              'max_range': max_range, 'integrated_frames': 0,
              'raw_points': 0, 'static_points': 0, 'dynamic_points': 0}
    atomic_json(output / 'result.json', report)
    started = time.monotonic()
    def scan(path):
        points, pose = read_frame(path)
        ranges = np.linalg.norm(points[:, :3] - np.array(pose[:3]), axis=1)
        mask = np.isfinite(points).all(axis=1) & (ranges > min_range) & (ranges < max_range)
        return np.ascontiguousarray(points[mask]), pose
    try:
        engine = package.dufomap(resolution, d_s, d_p, num_threads=threads)
        for i, path in enumerate(files):
            points, pose = scan(path)
            if len(points):
                engine.run(points[:, :3], pose, cloud_transform=False)
                report['integrated_frames'] += 1
            if i % 50 == 0: print(f'积分 {i+1}/{len(files)}', flush=True)
        if not report['integrated_frames']:
            raise ValueError('距离过滤后没有有效点，请检查输入坐标和min/max-range')
        engine.oncePropagateCluster(if_propagate=True, if_cluster=False)
        report['state'] = 'classifying'; atomic_json(output / 'result.json', report)
        streams = {}
        try:
            for kind in ['raw', 'static', 'dynamic']:
                streams[kind] = (output / (kind + '.bin')).open('xb')
            for i, path in enumerate(files):
                points, pose = scan(path)
                labels = engine.segment(points[:, :3], pose, cloud_transform=False) if len(points) else np.empty(0, dtype=np.uint8)
                labels = np.asarray(labels)
                if labels.shape != (len(points),) or not np.isin(labels, [0, 1]).all():
                    raise ValueError('DUFOMap返回了无效分类标签')
                for kind, subset in [('raw', points), ('static', points[labels == 0]), ('dynamic', points[labels == 1])]:
                    streams[kind].write(subset.astype('<f4', copy=False).tobytes())
                    report[kind + '_points'] += len(subset)
                if i % 50 == 0: print(f'分类 {i+1}/{len(files)}', flush=True)
        finally:
            for stream in streams.values(): stream.close()
        for kind, name in [('raw', 'raw_map.pcd'), ('static', 'static_map.pcd'), ('dynamic', 'dynamic_points.pcd')]:
            write_pcd_from_binary(output / (kind + '.bin'), output / name)
        report['state'] = 'completed'
        report['elapsed_seconds'] = time.monotonic() - started
        report['removed_fraction'] = report['dynamic_points'] / max(1, report['raw_points'])
        for kind in streams: (output / (kind + '.bin')).unlink()
    except Exception as error:
        report['state'], report['error'] = 'failed', str(error)
        raise
    finally:
        atomic_json(output / 'result.json', report)
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', required=True)
    parser.add_argument('--output', required=True, help='新的结果目录，拒绝覆盖')
    parser.add_argument('--resolution', type=float, default=.1)
    parser.add_argument('--d-s', type=float, default=.2)
    parser.add_argument('--d-p', type=int, default=1)
    parser.add_argument('--threads', type=int, default=4)
    parser.add_argument('--min-range', type=float, default=.2)
    parser.add_argument('--max-range', type=float, default=50.)
    args = parser.parse_args()
    run(args.data, args.output, args.resolution, args.d_s, args.d_p,
        args.threads, args.min_range, args.max_range)


if __name__ == '__main__':
    try: main()
    except (ImportError, RuntimeError, ValueError, OSError) as error:
        print('DUFOMap处理失败：' + str(error), file=sys.stderr); raise SystemExit(2)
