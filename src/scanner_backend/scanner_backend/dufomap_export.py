"""Read-only export of this scanner's Point-LIO output to DUFOMap's PCD format.

Clouds are already in world coordinates. Odometry is T_world_IMU and the fixed
extrinsic is T_IMU_LiDAR; VIEWPOINT must contain T_world_LiDAR, in wxyz order.
"""
from bisect import bisect_left
import csv
import json
from pathlib import Path

import numpy as np

from .ros_bridge import cloud_xyzi
from .storage import atomic_json


def quaternion(values):
    value = np.asarray(values, dtype=np.float64)
    if value.shape != (4,) or not np.isfinite(value).all() or np.linalg.norm(value) < 1e-12:
        raise ValueError('位姿四元数无效')
    return value / np.linalg.norm(value)


def rotation(q):
    x, y, z, w = quaternion(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def rotation_quaternion(r):
    # Symmetric eigenproblem, stable also for rotations near 180 degrees.
    a, b, c = r[0]; d, e, f = r[1]; g, h, i = r[2]
    k = np.array([[a-e-i, b+d, c+g, h-f], [b+d, e-a-i, f+h, c-g],
                  [c+g, f+h, i-a-e, d-b], [h-f, c-g, d-b, a+e+i]]) / 3
    _, vectors = np.linalg.eigh(k)
    q = quaternion(vectors[:, -1])
    return q if q[3] >= 0 else -q


def multiply_quaternion(first, second):
    x, y, z, w = quaternion(first); a, b, c, d = quaternion(second)
    return quaternion([w*a+x*d+y*c-z*b, w*b-x*c+y*d+z*a,
                       w*c+x*b-y*a+z*d, w*d-x*a-y*b-z*c])


def slerp(first, second, ratio):
    first, second = quaternion(first), quaternion(second)
    dot = float(first @ second)
    if dot < 0: second, dot = -second, -dot
    dot = min(1., max(-1., dot))
    if dot > .9995: return quaternion(first + ratio * (second - first))
    angle = np.arccos(dot)
    return (np.sin((1-ratio)*angle)*first + np.sin(ratio*angle)*second) / np.sin(angle)


class PoseSeries:
    def __init__(self, samples):
        # A repeated header timestamp uses the last published state.
        unique = {}
        for stamp, position, orientation in samples:
            position = np.asarray(position, dtype=np.float64)
            if position.shape != (3,) or not np.isfinite(position).all():
                raise ValueError('里程计位置无效')
            unique[int(stamp)] = (position, quaternion(orientation))
        self.times = sorted(unique)
        self.poses = [unique[t] for t in self.times]
        if not self.times: raise ValueError('录包没有有效里程计')

    def at(self, stamp, maximum_gap_ns):
        index = bisect_left(self.times, stamp)
        if index < len(self.times) and self.times[index] == stamp:
            return (*self.poses[index], 'exact')
        if index == 0 or index == len(self.times): return None
        first, last = self.times[index-1:index+1]
        if last - first > maximum_gap_ns: return None
        ratio = (stamp - first) / (last - first)
        p, q = self.poses[index-1]; p2, q2 = self.poses[index]
        return (p + ratio * (p2-p), slerp(q, q2, ratio), 'interpolated')


def lidar_viewpoint(position, orientation, translation, extrinsic_rotation):
    origin = position + rotation(orientation) @ translation
    q = multiply_quaternion(orientation, rotation_quaternion(extrinsic_rotation))
    return [*origin.tolist(), float(q[3]), *q[:3].tolist()]


def write_frame(path, binary, viewpoint):
    if len(binary) % 16: raise ValueError('XYZI 字节长度无效')
    viewpoint = np.asarray(viewpoint, dtype=np.float64)
    if viewpoint.shape != (7,) or not np.isfinite(viewpoint).all():
        raise ValueError('PCD VIEWPOINT 无效')
    count = len(binary) // 16
    header = ('# .PCD v0.7 - DUFOMap world-frame scan\nVERSION 0.7\n'
              'FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
              f'WIDTH {count}\nHEIGHT 1\nVIEWPOINT ' + ' '.join(f'{v:.17g}' for v in viewpoint) +
              f'\nPOINTS {count}\nDATA binary\n').encode('ascii')
    with Path(path).open('xb') as stream: stream.write(header); stream.write(binary)


def read_frame(path):
    """Read our explicit binary XYZI format, without sampling or ROS imports."""
    with Path(path).open('rb') as stream:
        header = {}
        for _ in range(100):
            raw = stream.readline(4096)
            if not raw: raise ValueError('PCD文件头不完整')
            line = raw.decode('ascii').strip()
            if not line or line.startswith('#'): continue
            key, *value = line.split(); header[key] = value
            if key == 'DATA': break
        if (header.get('FIELDS') != ['x', 'y', 'z', 'intensity'] or
                header.get('SIZE') != ['4'] * 4 or header.get('TYPE') != ['F'] * 4 or
                header.get('COUNT') != ['1'] * 4 or header.get('DATA') != ['binary']):
            raise ValueError('需要本工具导出的 binary XYZI PCD：' + str(path))
        count = int(header['POINTS'][0]); viewpoint = list(map(float, header['VIEWPOINT']))
        if count < 0 or len(viewpoint) != 7 or not np.isfinite(viewpoint).all():
            raise ValueError('PCD 点数或视点无效')
        binary = stream.read()
        if len(binary) != count * 16: raise ValueError('PCD 数据长度不匹配')
    return np.frombuffer(binary, dtype='<f4').reshape(-1, 4), viewpoint


def pointlio_parameters(paths):
    import yaml
    params = {}
    for path in paths:
        data = yaml.safe_load(Path(path).read_text())
        params.update(data['laserMapping']['ros__parameters'])
    if params.get('mapping/extrinsic_est_en', True):
        raise ValueError('该录包启用了在线外参估计，静态配置不能还原逐帧雷达位姿；请提供对应外参轨迹后适配')
    t = np.asarray(params.get('mapping/extrinsic_T'), dtype=float)
    r = np.asarray(params.get('mapping/extrinsic_R'), dtype=float)
    if t.shape != (3,) or r.size != 9 or not np.isfinite(t).all() or not np.isfinite(r).all():
        raise ValueError('Point-LIO 外参需要有限的3维T和9维R')
    r = r.reshape(3, 3)
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(r), 1., atol=1e-5):
        raise ValueError('Point-LIO 外参R不是有效旋转矩阵')
    return t, r


def project_source(project):
    project = Path(project).expanduser().resolve()
    item = json.loads((project / 'project.json').read_text())
    if item['status'] in {'draft', 'starting', 'recording', 'finalizing'}:
        raise ValueError('请先结束并保存扫描项目')
    config = json.loads((project / 'config/scanner.json').read_text())
    paths = [project / 'config/pointlio.yaml']
    override = project / 'config/pointlio.override.yaml'
    if override.is_file(): paths.append(override)
    return project / 'raw', paths, config


def bag_metadata(bag):
    import yaml
    metadata = yaml.safe_load((Path(bag) / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    topics = {r['topic_metadata']['name']: r['topic_metadata']['type']
              for r in metadata['topics_with_message_count']}
    return metadata['storage_identifier'], topics


def bag_messages(bag, storage, topics):
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as error:
        raise RuntimeError('需要系统Python和ROS 2：source /opt/ros/humble/setup.bash 后用 /usr/bin/python3 运行') from error
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes = {name: get_message(types[name]) for name in topics}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    while reader.has_next():
        name, data, _ = reader.read_next()
        yield name, deserialize_message(data, classes[name])


def stamp_ns(message):
    return int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)


def export_bag(bag, output, parameter_paths, cloud_topic='/cloud_registered',
               odom_topic='/aft_mapped_to_init', map_frame='camera_init',
               start=0., duration=None, stride=1, maximum_gap=.15,
               messages=bag_messages):
    bag, output = Path(bag).expanduser().resolve(), Path(output).expanduser().resolve()
    if output == bag or bag in output.parents:
        raise ValueError('导出目录不能位于原始录包目录内部')
    if output.exists(): raise ValueError('导出目录已存在，请使用一个新目录：' + str(output))
    numeric = [start, maximum_gap] + ([] if duration is None else [duration])
    if (not np.isfinite(numeric).all() or start < 0 or
            duration is not None and duration <= 0 or stride < 1 or maximum_gap <= 0):
        raise ValueError('时间范围、抽帧间隔或最大位姿间隔无效')
    translation, extrinsic_rotation = pointlio_parameters(parameter_paths)
    storage, topics = bag_metadata(bag)
    expected = {cloud_topic: 'sensor_msgs/msg/PointCloud2', odom_topic: 'nav_msgs/msg/Odometry'}
    for topic, type_name in expected.items():
        if topics.get(topic) != type_name:
            raise ValueError('缺少所需话题/类型：' + topic + ' ' + type_name +
                             '。如果仅有原始雷达/IMU，先离线运行Point-LIO，见 docs/09_dufomap.md')
    samples = []
    for _, message in messages(bag, storage, [odom_topic]):
        if message.header.frame_id != map_frame or message.child_frame_id != 'body':
            raise ValueError('需要本仓库Point-LIO的世界→IMU里程计：frame=' + map_frame + ', child=body')
        p, q = message.pose.pose.position, message.pose.pose.orientation
        samples.append((stamp_ns(message), [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))
    poses = PoseSeries(samples)
    output.mkdir(parents=True); (output / 'pcd').mkdir()
    report = {'format': 'dufomap-world-pcd-v1', 'state': 'exporting', 'bag': str(bag),
              'cloud_topic': cloud_topic, 'odom_topic': odom_topic, 'map_frame': map_frame,
              'point_coordinates': 'world', 'viewpoint': 'T_world_lidar [tx ty tz qw qx qy qz]',
              'extrinsic_T_lidar_to_imu': translation.tolist(),
              'extrinsic_R_lidar_to_imu': extrinsic_rotation.tolist(),
              'parameter_files': [str(Path(p).resolve()) for p in parameter_paths],
              'pose_count': len(poses.times), 'start_seconds': start, 'duration_seconds': duration,
              'stride': stride, 'maximum_pose_gap_seconds': maximum_gap,
              'frames': 0, 'points': 0, 'unmatched_frames': 0, 'empty_frames': 0,
              'exact_matches': 0, 'interpolated_matches': 0}
    atomic_json(output / 'export.json', report)
    first = previous = None; selected = 0
    try:
        with (output / 'frames.csv').open('x', newline='') as stream:
            writer = csv.writer(stream); writer.writerow(['pcd', 'header_stamp_ns', 'points', 'pose_match'])
            for _, message in messages(bag, storage, [cloud_topic]):
                stamp = stamp_ns(message)
                if previous is not None and stamp < previous:
                    raise ValueError('点云header时间倒退，请检查录包或先按时间整理')
                previous = stamp
                if first is None: first = stamp
                relative = (stamp-first) / 1e9
                if relative < start: continue
                if duration is not None and relative >= start+duration: break
                selected += 1
                if (selected-1) % stride: continue
                if message.header.frame_id != map_frame:
                    raise ValueError('点云必须已经位于世界坐标系 ' + map_frame)
                match = poses.at(stamp, int(maximum_gap * 1e9))
                if match is None: report['unmatched_frames'] += 1; continue
                binary = cloud_xyzi(message)
                if not binary: report['empty_frames'] += 1; continue
                p, q, kind = match
                viewpoint = lidar_viewpoint(p, q, translation, extrinsic_rotation)
                filename = f'{report["frames"]:06d}.pcd'
                write_frame(output / 'pcd' / filename, binary, viewpoint)
                writer.writerow([filename, stamp, len(binary)//16, kind])
                report['frames'] += 1; report['points'] += len(binary)//16
                report[kind + '_matches'] += 1
                if report['frames'] % 50 == 0:
                    print('已导出', report['frames'], '帧', report['points'], '点', flush=True)
        if report['frames'] < 2: raise ValueError('可用帧少于2帧，请检查话题、时间戳和位姿覆盖范围')
        report['state'] = 'completed'
    except Exception as error:
        report['state'], report['error'] = 'failed', str(error)
        raise
    finally:
        atomic_json(output / 'export.json', report)
    print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
    return report
