import contextlib
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np

from scanner_backend.dufomap_export import (PoseSeries, export_bag, lidar_viewpoint,
    pointlio_parameters, project_source, read_frame, rotation, rotation_quaternion, write_frame)


def header(stamp, frame='camera_init'):
    return NS(frame_id=frame, stamp=NS(sec=stamp//10**9, nanosec=stamp%10**9))


def odom(stamp, x=0., q=(0., 0., 0., 1.)):
    return NS(header=header(stamp), child_frame_id='body', pose=NS(pose=NS(
        position=NS(x=x, y=0., z=0.), orientation=NS(x=q[0], y=q[1], z=q[2], w=q[3]))))


def cloud(stamp, x=5.):
    return NS(header=header(stamp), width=1, height=1, is_bigendian=False,
              point_step=16, row_step=16, fields=[NS(name=n, offset=i*4, datatype=7, count=1)
              for i, n in enumerate(['x', 'y', 'z', 'intensity'])],
              data=np.array([[x, 0., 0., 42.]], dtype='<f4').tobytes())


class DufoExportTests(unittest.TestCase):
    def source(self, root):
        bag = Path(root)/'raw'; bag.mkdir()
        (bag/'metadata.yaml').write_text(json.dumps({'rosbag2_bagfile_information': {
            'storage_identifier': 'mcap', 'topics_with_message_count': [
                {'topic_metadata': {'name': '/cloud_registered', 'type': 'sensor_msgs/msg/PointCloud2'}},
                {'topic_metadata': {'name': '/aft_mapped_to_init', 'type': 'nav_msgs/msg/Odometry'}}]}}))
        params = Path(root)/'pointlio.yaml'
        params.write_text(json.dumps({'laserMapping': {'ros__parameters': {
            'mapping/extrinsic_est_en': False, 'mapping/extrinsic_T': [.1, .2, .3],
            'mapping/extrinsic_R': np.eye(3).reshape(-1).tolist()}}}))
        return bag, params

    def test_imu_pose_to_lidar_origin_and_wxyz_are_correct(self):
        z90 = np.array([0., 0., np.sqrt(.5), np.sqrt(.5)])
        x90 = rotation([np.sqrt(.5), 0., 0., np.sqrt(.5)])
        value = lidar_viewpoint(np.array([1., 2., 3.]), z90, np.array([.1, .2, .3]), x90)
        np.testing.assert_allclose(value, [.8, 2.1, 3.3, .5, .5, .5, .5], atol=1e-10)
        for q in [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]:
            r = rotation(q)
            np.testing.assert_allclose(rotation(rotation_quaternion(r)), r, atol=1e-10)

    def test_integer_ns_interpolation_shortest_quaternion_arc_and_no_extrapolation(self):
        base = 1797000000123456789
        series = PoseSeries([(base+100000000, [2, 0, 0], [0, 0, 0, -1]),
                             (base, [0, 0, 0], [0, 0, 0, 1])])
        p, q, kind = series.at(base+50000000, 150000000)
        self.assertEqual(kind, 'interpolated'); np.testing.assert_allclose(p, [1, 0, 0])
        np.testing.assert_allclose(rotation(q), np.eye(3))
        self.assertIsNone(series.at(base-1, 150000000))
        self.assertIsNone(series.at(base+100000001, 150000000))
        self.assertIsNone(series.at(base+50000000, 10000000))
        self.assertEqual(series.at(base+100000000, 1)[2], 'exact')

    def test_export_uses_header_time_keeps_world_coordinates_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as root:
            bag, params = self.source(root); output = Path(root)/'export'
            base = 1797000000123456789
            rows = {'/aft_mapped_to_init': [odom(base+100000000, 2), odom(base, 0)],
                    '/cloud_registered': [cloud(base+50000000, 5), cloud(base+100000000, 6),
                                          cloud(base+200000000, 7)]}
            reader = lambda bag, storage, topics: ((topic, row) for topic in topics for row in rows[topic])
            before = (bag/'metadata.yaml').read_bytes()
            with contextlib.redirect_stdout(io.StringIO()):
                report = export_bag(bag, output, [params], messages=reader)
            self.assertEqual((report['frames'], report['unmatched_frames']), (2, 1))
            self.assertEqual((report['exact_matches'], report['interpolated_matches']), (1, 1))
            points, pose = read_frame(output/'pcd/000000.pcd')
            np.testing.assert_allclose(points, [[5, 0, 0, 42]])  # No second world transform.
            np.testing.assert_allclose(pose, [1.1, .2, .3, 1, 0, 0, 0])
            self.assertIn(str(base+50000000), (output/'frames.csv').read_text())
            self.assertEqual((bag/'metadata.yaml').read_bytes(), before)
            with self.assertRaisesRegex(ValueError, '已存在'):
                export_bag(bag, output, [params], messages=reader)
            with self.assertRaisesRegex(ValueError, '原始录包'):
                export_bag(bag, bag/'bad', [params], messages=reader)

    def test_refuses_missing_mapping_topics_or_online_extrinsics(self):
        with tempfile.TemporaryDirectory() as root:
            bag, params = self.source(root)
            (bag/'metadata.yaml').write_text(json.dumps({'rosbag2_bagfile_information': {
                'storage_identifier': 'mcap', 'topics_with_message_count': []}}))
            with self.assertRaisesRegex(ValueError, '缺少所需话题'):
                export_bag(bag, Path(root)/'output', [params])
            data = json.loads(params.read_text())
            data['laserMapping']['ros__parameters']['mapping/extrinsic_est_en'] = True
            params.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, '在线外参估计'): pointlio_parameters([params])
            self.assertFalse((Path(root)/'output').exists())

    def test_project_uses_saved_config_and_rejects_active_recording(self):
        with tempfile.TemporaryDirectory() as root:
            project = Path(root); (project/'config').mkdir()
            (project/'project.json').write_text('{"status":"completed"}')
            (project/'config/scanner.json').write_text('{"cloud_topic":"/custom/cloud"}')
            (project/'config/pointlio.yaml').write_text('base')
            (project/'config/pointlio.override.yaml').write_text('override')
            bag, paths, config = project_source(project)
            self.assertEqual(bag, project/'raw'); self.assertEqual(len(paths), 2)
            self.assertEqual(config['cloud_topic'], '/custom/cloud')
            (project/'project.json').write_text('{"status":"recording"}')
            with self.assertRaisesRegex(ValueError, '结束并保存'): project_source(project)

    def test_frame_io_preserves_intensity_viewpoint_and_rejects_truncation(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root)/'scan.pcd'; binary = np.array([[10, 20, 30, 77]], dtype='<f4').tobytes()
            write_frame(path, binary, [1, 2, 3, 1, 0, 0, 0])
            values, pose = read_frame(path)
            self.assertEqual(values.tobytes(), binary); self.assertEqual(pose[:3], [1, 2, 3])
            with self.assertRaises(FileExistsError): write_frame(path, binary, pose)
            path.write_bytes(path.read_bytes()[:-1])
            with self.assertRaisesRegex(ValueError, '长度'): read_frame(path)
