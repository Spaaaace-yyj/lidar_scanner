"""Geometry and Nav2 bundle acceptance, independent of ROS and rendering."""
from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np
import yaml

from scanner_backend.config import load_config
from scanner_backend.manager import ScannerManager
from scanner_backend.navigation_export import NavigationOptions, export_navigation, robot_transform, rpy_matrix
from scanner_backend.pcd import iter_pcd_xyzi
from test_core import fixture_pcd, wait_until


def room():
    x, y = np.meshgrid(np.arange(-1.8, 1.81, .04), np.arange(-1.4, 1.41, .04))
    floor = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size), np.full(x.size, 19.)])
    # A wall with real low returns as well as high structure (for GICP).
    y, z = np.meshgrid(np.arange(-1.4, 1.41, .04), np.arange(.0, 2.01, .04))
    wall = np.column_stack([np.full(y.size, .8), y.ravel(), z.ravel(), np.full(y.size, 83.)])
    # A second return above the robot must remain in the GICP cloud, without
    # making the ground below it an occupied cell.
    overhead = np.array([[-.6, -.6, 1.8, 91], [-.6, .6, 1.8, 91]], dtype=float)
    marker = np.array([[-1.175, .825, .22, 111.]])
    return np.vstack([floor, wall, overhead, marker])


def terrain(height, length=8.):
    x, y = np.meshgrid(np.arange(.025, length, .04), np.arange(-.975, 1., .04))
    return np.column_stack([x.ravel(), y.ravel(), height(x, y).ravel(), np.full(x.size, 27.)])


def read_image(output):
    meta = yaml.safe_load((output/'map.yaml').read_text())
    with (output/meta['image']).open('rb') as stream:
        assert stream.readline().strip() == b'P5'
        line = stream.readline()
        while line.startswith(b'#'):
            line = stream.readline()
        width, height = map(int, line.split())
        assert stream.readline().strip() == b'255'
        image = np.frombuffer(stream.read(), np.uint8).reshape(height, width)
    return meta, image


def pixel(output, x, y):
    meta, image = read_image(output)
    col = int(np.floor((x-meta['origin'][0])/meta['resolution']))
    row = image.shape[0]-1-int(np.floor((y-meta['origin'][1])/meta['resolution']))
    return int(image[row, col])


class NavigationExportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.source = self.root/'input.pcd'
        self.source.write_bytes(fixture_pcd(room()))
        self.output = self.root/'navigation'
        self.options = NavigationOptions(ground_z=0., ground_fill_radius=0.)

    def tearDown(self):
        self.temp.cleanup()

    def export(self, **kwargs):
        return export_navigation(self.source, self.output, kwargs.pop('options', self.options), **kwargs)

    def test_default_urdf_comes_from_actual_navigation_chain_not_dummy_urdf(self):
        transform, info = robot_transform()
        expected = np.eye(4)
        for xyz, angles in [([0,0,.0513],[0,0,0]), ([0,0,.0573],[0,0,-.043174]),
                            ([0,-.1471,.075678],[.38397,0,0]), ([0,0,.047],[0,0,np.pi]),
                            ([.011,.02329,-.04412],[0,0,0])]:
            local = np.eye(4); local[:3,:3]=rpy_matrix(*angles); local[:3,3]=xyz
            expected = expected @ local
        np.testing.assert_allclose(transform, expected, atol=1e-12)
        self.assertTrue(info['bundled_snapshot'])
        self.assertEqual(info['lidar_frame'], 'mid360_imu')
        self.assertEqual(info['source']['branch'], 'dev_new_urdf')
        self.assertEqual(set(info['implicit_zero_joints']), {'yaw_joint'})
        changed, _ = robot_transform(joint_positions={'yaw_joint': np.pi/2})
        np.testing.assert_allclose(changed[:3,:3], rpy_matrix(0,0,np.pi/2) @ transform[:3,:3], atol=1e-12)

    def test_robot_mount_is_reference_only_and_scan_is_loaded_as_is(self):
        urdf = self.root/'tilted.urdf'
        urdf.write_text('<robot name="r"><link name="base_footprint"/><link name="mid360_imu"/>'
                        '<joint name="lidar" type="fixed"><parent link="base_footprint"/>'
                        '<child link="mid360_imu"/><origin xyz=".3 -.1 .6" rpy=".1 .4 -.3"/></joint></robot>')
        rotation = rpy_matrix(.14, -.23, .31)
        points = room()
        # Scanner input is tilted and has its origin 1.4 m above the floor.
        points[:, 2] -= 1.4
        points[:, :3] = points[:, :3] @ rotation
        self.source.write_bytes(fixture_pcd(points))
        options = replace(self.options, roll_deg=np.rad2deg(.14), pitch_deg=np.rad2deg(-.23),
                          yaw_deg=np.rad2deg(.31), ground_z=-1.4, offset_x=3., offset_y=-2.)
        report = self.export(options=options, robot_urdf=urdf)
        native = np.concatenate(list(iter_pcd_xyzi(self.output/'map_frame.pcd')))
        compatible = np.concatenate(list(iter_pcd_xyzi(self.output/'scan.pcd')))
        a = np.asarray(report['T_map_pcd_runtime'])
        np.testing.assert_equal(a, np.eye(4))
        self.assertEqual(report['prior_map_loading'], 'as_is_map_frame')
        self.assertEqual(report['schema_version'], 2)
        self.assertFalse(np.allclose(report['T_robot_base_body'], np.eye(4)))
        loaded_by_gicp = compatible[:, :3]
        np.testing.assert_allclose(loaded_by_gicp, native[:, :3], atol=1e-6)
        expected = room(); expected[:, :2] += [3, -2]
        np.testing.assert_allclose(native, expected, atol=1e-6)
        np.testing.assert_allclose(a @ np.asarray(report['T_pcd_input']), report['T_map_input'], atol=1e-12)
        self.assertEqual((self.output/'scan.pcd').read_bytes(), (self.output/'map_frame.pcd').read_bytes())

    def test_changing_yaw_joint_does_not_rotate_complete_world_map(self):
        first=self.export(joint_positions={'yaw_joint':0.})
        second=export_navigation(self.source,self.root/'yaw_changed',self.options,joint_positions={'yaw_joint':1.2})
        self.assertFalse(np.allclose(first['T_robot_base_body'],second['T_robot_base_body']))
        self.assertEqual((self.output/'scan.pcd').read_bytes(),(self.root/'yaw_changed/scan.pcd').read_bytes())
        self.assertEqual((self.output/'map.pgm').read_bytes(),(self.root/'yaw_changed/map.pgm').read_bytes())

    def test_pgm_origin_vertical_flip_free_occupied_unknown_and_overhead(self):
        report = self.export()
        self.assertEqual(report['state'], 'completed')
        meta, image = read_image(self.output)
        self.assertEqual(meta['origin'][2], 0.)
        self.assertLess(meta['origin'][0], 0.)
        self.assertEqual(set(np.unique(image)), {0, 205, 254})
        self.assertEqual(pixel(self.output, .81, .3), 0)
        self.assertEqual(pixel(self.output, -.6, -.6), 254)
        self.assertEqual(pixel(self.output, -2.1, -1.7), 205)
        self.assertEqual(pixel(self.output, -1.175, .825), 0)
        self.assertEqual(pixel(self.output, -1.175, -.825), 254)
        self.assertLess(meta['free_thresh'], 1-205/255)
        self.assertGreater(meta['occupied_thresh'], 1-205/255)
        # YAML uses metres in map, with cell-centre convention. Asymmetric wall
        # observation checks top-vs-bottom indexing rather than a symmetric map.
        grid_y = int(np.floor((.3-meta['origin'][1])/.05))
        grid_x = int(np.floor((.81-meta['origin'][0])/.05))
        self.assertEqual(image[image.shape[0]-1-grid_y, grid_x], 0)
        self.assertIn('prior_pcd_file:=$bundle/scan.pcd', (self.output/'run_navigation.sh').read_text())
        subprocess.run(['bash', '-n', str(self.output/'run_navigation.sh')], check=True)
        fake_bin=self.root/'fake_bin'; fake_bin.mkdir()
        ros=fake_bin/'ros2'
        ros.write_text('#!/usr/bin/env python3\nprint('+repr(str(self.root/'old_nav_share'))+')\n')
        ros.chmod(0o755)
        launched=subprocess.run(['bash',str(self.output/'run_navigation.sh')],
            env={**os.environ,'PATH':str(fake_bin)+':/usr/bin:/bin'},capture_output=True,text=True)
        self.assertEqual(launched.returncode,2)
        self.assertIn('dev_new_urdf',launched.stderr)

    def test_auto_floor_uses_low_horizontal_coverage_peak(self):
        data = room()
        data[:, 2] -= 1.35
        # Repeated scans on the ceiling cannot overwhelm ground coverage merely
        # by having more returns per point.
        ceiling = data[data[:, 2] == -1.35].copy(); ceiling[:, 2] += 3.
        data = np.vstack([data, np.repeat(ceiling, 4, axis=0)])
        self.source.write_bytes(fixture_pcd(data))
        report = self.export(options=replace(self.options, ground_z=None))
        self.assertAlmostEqual(report['ground_z_after_rotation'], -1.35, places=5)
        self.assertTrue(report['ground_was_estimated'])

    def test_small_floor_is_not_replaced_by_a_much_wider_ceiling(self):
        x,y=np.meshgrid(np.arange(-.475,.5,.05),np.arange(-.475,.5,.05))
        floor=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,-1.2),np.ones(x.size)])
        x,y=np.meshgrid(np.arange(-4.975,5.,.05),np.arange(-4.975,5.,.05))
        ceiling=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,1.8),np.ones(x.size)])
        self.source.write_bytes(fixture_pcd(np.vstack([floor,ceiling])))
        report=self.export(options=replace(self.options,ground_z=None))
        self.assertAlmostEqual(report['ground_z_after_rotation'],-1.2,places=5)

    def test_ceiling_and_vertical_walls_without_floor_require_manual_ground(self):
        points=room()
        walls=points[points[:,2]>.1]
        x,y=np.meshgrid(np.arange(-1.8,1.8,.05),np.arange(-1.4,1.4,.05))
        ceiling=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,2.8),np.ones(x.size)])
        self.source.write_bytes(fixture_pcd(np.vstack([walls,ceiling])))
        with self.assertRaisesRegex(ValueError,'拾取地面'):
            self.export(options=replace(self.options,ground_z=None))

    def test_all_points_preserved_beyond_preview_budget_and_intensity_unchanged(self):
        points = np.tile(room(), (16, 1))
        self.assertGreater(len(points), 120000)
        self.source.write_bytes(fixture_pcd(points))
        report = self.export()
        native = np.concatenate(list(iter_pcd_xyzi(self.output/'map_frame.pcd', chunk_size=23456)))
        self.assertEqual(report['output_points'], len(points))
        self.assertEqual(len(native), len(points))
        np.testing.assert_equal(native, points.astype('<f4'))

    def test_ascii_and_pcl_compressed_inputs_are_full_resolution(self):
        for mode in ['ascii', 'binary_compressed']:
            with self.subTest(mode=mode):
                self.source.write_bytes(fixture_pcd(room(), mode))
                output = self.root/mode
                result = export_navigation(self.source, output, self.options)
                self.assertEqual(result['output_points'], len(room()))
                native = np.concatenate(list(iter_pcd_xyzi(output/'map_frame.pcd')))
                np.testing.assert_equal(native, room().astype('<f4'))

    def test_crop_changes_both_pcd_and_pgm_and_filters_nonfinite_rows(self):
        points = np.vstack([room(), [float('nan'), 0, 0, 1]])
        self.source.write_bytes(fixture_pcd(points))
        report = self.export(options=replace(self.options, bounds=(-1., -.8, 1., .8)))
        native = np.concatenate(list(iter_pcd_xyzi(self.output/'map_frame.pcd')))
        self.assertTrue(np.isfinite(native).all())
        self.assertTrue(((native[:, 0] >= -1) & (native[:, 0] < 1.)).all())
        self.assertTrue(((native[:, 1] >= -.8) & (native[:, 1] < .8)).all())
        self.assertEqual(len(native), report['output_points'])
        self.assertLess(report['output_points'], report['input_points'])

    def test_source_and_existing_outputs_never_overwritten(self):
        before = hashlib.sha256(self.source.read_bytes()).hexdigest()
        self.export()
        old_report = (self.output/'navigation_export.json').read_bytes()
        with self.assertRaisesRegex(ValueError, '已存在'):
            self.export()
        self.assertEqual(old_report, (self.output/'navigation_export.json').read_bytes())
        self.assertEqual(before, hashlib.sha256(self.source.read_bytes()).hexdigest())

    def test_rejects_old_main_scan_input_but_accepts_old_map_frame(self):
        legacy=self.root/'legacy'; legacy.mkdir()
        (legacy/'navigation_export.json').write_text(json.dumps({'schema_version':1,'state':'completed'}))
        for name in ['scan.pcd','map_frame.pcd']:
            (legacy/name).write_bytes(fixture_pcd(room()))
        with self.assertRaisesRegex(ValueError,'旧版 main'):
            export_navigation(legacy/'scan.pcd',self.output,self.options)
        self.assertFalse(self.output.exists())
        result=export_navigation(legacy/'map_frame.pcd',self.output,self.options)
        self.assertEqual(result['schema_version'],2)

    def test_cancel_removes_partial_products_and_leaves_failed_report(self):
        cancel = [False]
        def progress(message):
            if '统一三维/二维' in message:
                cancel[0] = True
        with self.assertRaisesRegex(RuntimeError, '取消'):
            self.export(progress=progress, cancelled=lambda: cancel[0])
        report = json.loads((self.output/'navigation_export.json').read_text())
        self.assertEqual(report['state'], 'failed')
        self.assertEqual(list(self.output.glob('*.pcd')), [])
        self.assertEqual(list(self.output.glob('.*.part')), [])

    def test_no_ground_and_excessive_grid_fail_explicitly(self):
        with self.assertRaisesRegex(ValueError, '超过上限'):
            self.export(options=replace(self.options, maximum_cells=100))
        self.assertFalse(self.output.exists())
        points = room(); points[:, 2] += 10.
        self.source.write_bytes(fixture_pcd(points))
        with self.assertRaisesRegex(ValueError, '没有可通行'):
            self.export()
        self.assertEqual(json.loads((self.output/'navigation_export.json').read_text())['state'], 'failed')

    def test_bad_parameters_urdf_or_corrupt_input_fail(self):
        with self.assertRaises(ValueError):
            self.export(options=replace(self.options, resolution=float('nan')))
        with self.assertRaisesRegex(ValueError, 'TF 链'):
            robot_transform(joint_positions={'wrong_joint': .2})
        self.source.write_bytes(self.source.read_bytes()[:-1])
        with self.assertRaisesRegex(ValueError, '长度'):
            self.export()

    def test_observed_wall_blocks_ground_fill_into_unobserved_side(self):
        data = room()
        floor_side = (data[:, 2] == 0.) & (data[:, 0] < .8)
        wall = (data[:, 0] > .799) & (data[:, 0] < .801)
        self.source.write_bytes(fixture_pcd(data[floor_side | wall]))
        self.export(options=replace(self.options, ground_fill_radius=.2))
        self.assertEqual(pixel(self.output, .81, .3), 0)
        self.assertEqual(pixel(self.output, .91, .3), 205)

    def test_long_uphill_and_downhill_follow_local_plane_not_datum_height(self):
        for sign in [1, -1]:
            with self.subTest(sign=sign):
                slope = sign*np.tan(np.deg2rad(28.))
                points = terrain(lambda x, y: slope*np.clip(x-1., 0., 4.))
                self.source.write_bytes(fixture_pcd(points))
                target = self.root/('uphill' if sign == 1 else 'downhill')
                result = export_navigation(self.source, target, replace(self.options, ground_seed_x=.5, ground_seed_y=0.))
                self.assertGreater(result['statistics']['ground_height_max']-result['statistics']['ground_height_min'], 2.)
                for x in [.425, 2.425, 4.425, 6.425]:
                    self.assertEqual(pixel(target, x, .025), 254, f'slope became blocked at {x}')
                # The whole world cloud keeps its actual ramp geometry.
                native = np.concatenate(list(iter_pcd_xyzi(target/'scan.pcd')))
                np.testing.assert_array_equal(native, points.astype('<f4'))

    def test_obstacle_heights_are_relative_to_high_part_of_ramp(self):
        slope = np.tan(np.deg2rad(25.))
        points = terrain(lambda x, y: slope*np.maximum(x-1., 0.))
        obstacle = np.array([[5.425, .025, slope*(5.425-1.)+.22, 111.]])
        self.source.write_bytes(fixture_pcd(np.vstack([points, obstacle])))
        self.export(options=replace(self.options, ground_seed_x=.5, ground_seed_y=0.))
        self.assertEqual(pixel(self.output, 5.425, .025), 0)
        self.assertEqual(pixel(self.output, 5.425, -.425), 254)

    def test_diagonal_thirty_degree_ramp_with_noise_is_not_a_step(self):
        slope = np.tan(np.deg2rad(29.5))/np.sqrt(2.)
        points = terrain(lambda x, y: slope*(x+y))
        points[:, 2] += np.random.default_rng(32).normal(0., .003, len(points))
        self.source.write_bytes(fixture_pcd(points))
        # The picked start is on the ramp, rather than a horizontal landing.
        z0 = slope*.5
        result = self.export(options=replace(self.options, ground_z=z0, ground_seed_x=.5, ground_seed_y=0.))
        self.assertGreater(result['statistics']['ground_height_max'], 2.)
        self.assertEqual(result['statistics']['step_terrain_cells'], 0)
        for x, y in [(2.425, .025), (4.425, -.425), (6.425, .425)]:
            self.assertEqual(pixel(self.output, x, y), 254)

    def test_slope_limit_blocks_steep_surface_and_is_adjustable(self):
        points = terrain(lambda x, y: np.tan(np.deg2rad(38.))*np.clip(x-1., 0., 4.))
        self.source.write_bytes(fixture_pcd(points))
        options = replace(self.options, ground_seed_x=.5, ground_seed_y=0.)
        result = self.export(options=options)
        self.assertGreater(result['statistics']['steep_terrain_cells'], 0)
        self.assertEqual(pixel(self.output, 3.425, .025), 0)
        target = self.root/'forty_degrees'
        export_navigation(self.source, target, replace(options, max_slope_deg=40.))
        self.assertEqual(pixel(target, 3.425, .025), 254)

    def test_disconnected_dense_ceiling_never_becomes_free_ground(self):
        points = terrain(lambda x, y: np.zeros_like(x))
        floor = points[points[:, 0] < 4.]
        ceiling = points.copy(); ceiling[:, 2] = 3.
        self.source.write_bytes(fixture_pcd(np.vstack([floor, np.repeat(ceiling, 6, axis=0)])))
        result = self.export(options=replace(self.options, ground_seed_x=.5, ground_seed_y=0.))
        self.assertEqual(pixel(self.output, 2.425, .025), 254)
        self.assertEqual(pixel(self.output, 6.425, .025), 205)
        self.assertGreater(result['statistics']['disconnected_terrain_cells'], 0)

    def test_step_inside_coarse_cell_does_not_make_a_tabletop_ramp(self):
        # The jump deliberately falls inside, rather than on, a terrain cell.
        points = terrain(lambda x, y: np.where(x >= 3., .18, 0.))
        self.source.write_bytes(fixture_pcd(points))
        result = self.export(options=replace(self.options, ground_seed_x=.5, ground_seed_y=0.))
        self.assertEqual(pixel(self.output, 1.425, .025), 254)
        self.assertNotEqual(pixel(self.output, 3.025, .025), 254)
        self.assertEqual(pixel(self.output, 6.425, .025), 205)
        self.assertGreater(result['statistics']['step_terrain_cells'], 0)

    def test_unknown_gap_does_not_connect_an_isolated_horizontal_surface(self):
        points = terrain(lambda x, y: np.zeros_like(x))
        points = points[(points[:, 0] < 3.) | (points[:, 0] > 4.)]
        self.source.write_bytes(fixture_pcd(points))
        self.export(options=replace(self.options, ground_seed_x=.5, ground_seed_y=0.))
        self.assertEqual(pixel(self.output, 1.425, .025), 254)
        self.assertEqual(pixel(self.output, 3.425, .025), 205)
        self.assertEqual(pixel(self.output, 6.425, .025), 205)

    def test_ceiling_cut_is_in_final_map_z_and_never_deletes_3d_points(self):
        points = room()
        # Artificial return above the robot clearance: default preserves its 2D
        # free floor, and a configured cut also removes the upper-only region.
        points = np.vstack([points, [2.225, .025, 1.8, 99.]])
        points[:, 2] -= 1.35
        self.source.write_bytes(fixture_pcd(points))
        result = self.export(options=replace(self.options, ground_z=-1.35, ceiling_z=1.))
        native = np.concatenate(list(iter_pcd_xyzi(self.output/'scan.pcd')))
        self.assertEqual(len(native), len(points))
        self.assertTrue(np.any(native[:, 2] > 1.))
        self.assertEqual(result['statistics']['ceiling_z_2d'], 1.)
        self.assertEqual(pixel(self.output, -.6, -.6), 254)
        self.assertEqual(pixel(self.output, 2.225, .025), 205)

    def test_pick_coordinates_use_final_map_xy_after_rotation_and_offset(self):
        points = terrain(lambda x, y: np.tan(np.deg2rad(25.))*np.clip(x-1., 0., 4.))
        self.source.write_bytes(fixture_pcd(points))
        result = self.export(options=replace(self.options, yaw_deg=90., offset_x=10., offset_y=-7.,
                                            ground_seed_x=10., ground_seed_y=-6.5))
        self.assertEqual(pixel(self.output, 9.975, -2.575), 254)
        self.assertGreater(result['statistics']['ground_height_max'], 1.5)

    def test_global_ceiling_cut_must_leave_clearance_above_highest_accepted_ramp(self):
        points = terrain(lambda x, y: np.tan(np.deg2rad(25.))*np.clip(x-1., 0., 4.))
        self.source.write_bytes(fixture_pcd(points))
        before = self.source.read_bytes()
        with self.assertRaisesRegex(ValueError, '最高坡面净空'):
            self.export(options=replace(self.options, ground_seed_x=.5, ground_seed_y=0., ceiling_z=1.))
        self.assertEqual(self.source.read_bytes(), before)
        self.assertEqual(list(self.output.glob('*.pcd')), [])
        self.assertEqual(json.loads((self.output/'navigation_export.json').read_text())['state'], 'failed')

    def test_new_terrain_parameters_and_memory_limit_fail_explicitly(self):
        for change in [{'max_slope_deg': 0.}, {'max_slope_deg': 65.}, {'ceiling_z': .2},
                       {'ground_seed_x': 0.}, {'ground_seed_y': 0.}, {'ceiling_z': float('inf')}]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                replace(self.options, **change).validate()
        # A wide, mostly unobserved grid must be refused before terrain arrays
        # are allocated, even when it fits the separate fine-pixel limit.
        points = room(); points[-1, :2] = [60., 60.]
        self.source.write_bytes(fixture_pcd(points))
        with self.assertRaisesRegex(ValueError, '地形单元超过'):
            self.export(options=replace(self.options, terrain_cell=.05))

    def test_cancel_during_normals_and_region_growth_leaves_no_partial_clouds(self):
        for marker in ['拟合局部地面法向', '沿连续坡面扩展']:
            with self.subTest(stage=marker):
                cancel = [False]
                def progress(message):
                    if marker in message:
                        cancel[0] = True
                target = self.root/str(len(list(self.root.iterdir())))
                with self.assertRaisesRegex(RuntimeError, '取消'):
                    export_navigation(self.source, target, self.options, progress=progress, cancelled=lambda: cancel[0])
                self.assertFalse(list(target.glob('*.pcd')))
                self.assertFalse(list(target.glob('.*.part')))

    def test_cli_can_convert_without_ros_and_paths_with_spaces(self):
        script = Path(__file__).resolve().parents[3]/'scripts/export_navigation.py'
        target = self.root/'导航 地图'
        process = subprocess.run([sys.executable, str(script), '--pcd', str(self.source), '--output', str(target),
                                  '--ground-z', '0'], capture_output=True, text=True)
        self.assertEqual(process.returncode, 0, process.stderr)
        self.assertEqual(json.loads((target/'navigation_export.json').read_text())['state'], 'completed')


class NavigationManagerTests(unittest.TestCase):
    def test_export_is_async_indexed_and_blocked_during_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            events = []
            manager = ScannerManager(load_config(project_root=directory), lambda e, d: events.append((e, d)))
            try:
                project = manager.dispatch('project.create', {'name': '导航导出测试'})
                project_path = manager.store.path(project['id'])
                (project_path/'map.pcd').write_bytes(fixture_pcd(room()))
                manager.store.save(project['id'], status='completed')
                manager.active_id = project['id']
                with self.assertRaisesRegex(ValueError, '结束'):
                    manager.dispatch('navigation.export', {'id': project['id'], 'output': str(project_path/'navigation')})
                manager.active_id = None
                result = manager.dispatch('navigation.export', {'id': project['id'], 'output': str(project_path/'navigation'),
                                                               'options': {'ground_z': 0.}})
                self.assertTrue(result['accepted'])
                wait_until(lambda: not manager.operation)
                self.assertEqual(manager.error, '')
                exported = [d for e, d in events if e == 'navigation.exported']
                self.assertEqual(len(exported), 1)
                self.assertEqual(exported[0]['state'], 'completed')
                info = manager.project_info(project['id'])
                self.assertEqual(len(info['navigation_exports']), 1)
                self.assertEqual(info['navigation_exports'][0]['compatibility_profile'],'lcrm-dev_new_urdf-map-v2')
                self.assertTrue(any('导航地图' in item['name'] for item in info['pcd_files']))
            finally:
                manager.close()
