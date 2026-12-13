"""Geometry, preservation, resource and async acceptance for offline cleaning."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from scanner_backend.cloud_processing import ProcessingOptions, ProcessingCancelled, process_cloud
from scanner_backend.config import load_config
from scanner_backend.manager import ScannerManager
from scanner_backend.navigation_export import NavigationOptions, export_navigation, rpy_matrix
from scanner_backend.pcd import iter_pcd_xyzi
from test_core import fixture_pcd, wait_until


def scene():
    x, y = np.meshgrid(np.arange(-1.975, 2., .04), np.arange(-1.475, 1.5, .04))
    floor = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, -1.33), np.full(x.size, 11.)])
    y, z = np.meshgrid(np.arange(-1.475, 1.5, .04), np.arange(-1.31, 1.2, .04))
    wall = np.column_stack([np.full(y.size, 1.413), y.ravel(), z.ravel(), np.full(y.size, 77.)])
    roof = floor.copy(); roof[:, 2] += 2.8; roof[:, 3] = 99.
    return np.vstack([floor, wall, roof])


class CloudProcessingTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.source = self.root/'原始 地图.pcd'
        self.source.write_bytes(fixture_pcd(scene()))
        self.output = self.root/'processed'
        self.options = ProcessingOptions(remove_outliers=False, planar_smoothing=False, level_ground=False)

    def tearDown(self):
        self.temp.cleanup()

    def process(self, options=None, **kwargs):
        return process_cloud(self.source, self.output, options or self.options, **kwargs)

    def points(self, path=None):
        return np.concatenate(list(iter_pcd_xyzi(path or self.output/'processed.pcd')))

    def test_voxel_average_weights_every_point_across_source_chunks(self):
        first = np.tile([.101, .101, .101, 10.], (135000, 1))
        later = np.tile([.119, .119, .119, 90.], (5000, 1))
        markers = np.column_stack([np.arange(1., 11.), np.ones(10), np.ones(10), np.arange(10.)])
        points = np.vstack([first, later, markers, [np.nan, 0, 0, 1]])
        self.source.write_bytes(fixture_pcd(points))
        report = self.process(options=replace(self.options, voxel_size=.1))
        expected = (first[0]*135000+later[0]*5000)/140000
        result = self.points(); chosen = result[np.argmin(result[:, 0])]
        np.testing.assert_allclose(chosen, expected, rtol=0, atol=1e-6)
        self.assertEqual(report['statistics']['invalid_points_removed'], 1)
        self.assertEqual(len(result), 11)

    def test_negative_voxel_coordinates_do_not_merge_across_zero(self):
        points = np.column_stack([np.arange(-.095, .105, .01), np.ones(20), np.zeros(20), np.ones(20)])
        self.source.write_bytes(fixture_pcd(points))
        self.process(options=replace(self.options, voxel_size=.01))
        result = self.points()
        self.assertEqual(len(result), 20)
        self.assertEqual(int((result[:, 0] < 0).sum()), 10)

    def test_processing_is_not_limited_to_viewer_preview_budget(self):
        count = 140001
        points = np.column_stack([np.arange(count)*.04+.005, np.ones(count), np.zeros(count), np.arange(count)])
        self.source.write_bytes(fixture_pcd(points))
        report = self.process()
        self.assertEqual(report['statistics']['output_points'], count)
        np.testing.assert_array_equal(self.points(), points.astype('<f4'))

    def test_sor_removes_isolated_noise_and_retains_observed_structure(self):
        clean = scene()
        random = np.random.default_rng(45)
        noise = np.column_stack([random.uniform(20, 50, (35, 3)), np.full(35, 333.)])
        self.source.write_bytes(fixture_pcd(np.vstack([clean, noise])))
        report = self.process(options=replace(self.options, remove_outliers=True))
        result = self.points()
        self.assertFalse(np.any(result[:, 3] == 333.))
        self.assertGreater(len(result), .97*len(clean))
        self.assertGreaterEqual(report['statistics']['outlier_points_removed'], 35)

    def test_local_planar_smoothing_reduces_wall_thickness_with_bounded_motion(self):
        y, z = np.meshgrid(np.arange(-.985, 1., .03), np.arange(.015, 2., .03))
        random = np.random.default_rng(29)
        points = np.column_stack([random.normal(1., .009, y.size), y.ravel(), z.ravel(), np.arange(y.size)])
        self.source.write_bytes(fixture_pcd(points))
        report = self.process(options=replace(self.options, voxel_size=.005, planar_smoothing=True))
        result = self.points(); result = result[np.argsort(result[:, 3])]
        self.assertEqual(len(result), len(points))
        self.assertLess(np.std(result[:, 0]), .8*np.std(points[:, 0]))
        self.assertLess(abs(np.mean(result[:, 0])-1.), .002)
        self.assertLessEqual(np.linalg.norm(result[:, :3]-points[:, :3], axis=1).max(), .020001)
        self.assertGreater(report['statistics']['smoothed_points'], len(points)//2)

    def test_thin_line_is_not_projected_to_an_arbitrary_surface(self):
        x = np.arange(100)*.03
        points = np.column_stack([x, 2*x, .1*x, np.arange(100)])
        self.source.write_bytes(fixture_pcd(points))
        report = self.process(options=replace(self.options, planar_smoothing=True))
        self.assertEqual(report['statistics']['smoothed_points'], 0)
        np.testing.assert_allclose(self.points(), points.astype('<f4'), atol=1e-7)

    def test_picked_tilted_negative_floor_is_levelled_by_one_rigid_transform(self):
        rotation = rpy_matrix(.14, -.19, .31)
        points = scene(); points[:, :3] = points[:, :3]@rotation.T
        seed = rotation@np.array([0., 0., -1.33])
        self.source.write_bytes(fixture_pcd(points))
        report = self.process(options=replace(self.options, level_ground=True, seed=tuple(seed)))
        transform = np.asarray(report['T_processed_input'])
        np.testing.assert_allclose(transform[:3, :3].T@transform[:3, :3], np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(transform[:3, :3]), 1., places=12)
        np.testing.assert_allclose(transform[:3, :3]@rotation[:, 2], [0, 0, 1], atol=1e-6)
        np.testing.assert_allclose(transform@np.asarray(report['T_input_processed']), np.eye(4), atol=1e-12)
        result = self.points()
        self.assertLess(np.max(np.abs(result[result[:, 3] == 11., 2])), 1e-5)
        self.assertGreater(np.ptp(result[result[:, 3] == 77., 2]), 2.4)
        np.testing.assert_allclose(result[result[:, 3] == 99., 2], 2.8, atol=1e-5)
        patch_points = self.points(self.output/'ground_patch.pcd')
        self.assertLess(np.quantile(np.abs(patch_points[:, 2]), .95), 1e-5)
        self.assertLessEqual(np.max(np.abs(patch_points[:, 2])), .030001)
        self.assertGreater(report['ground_plane']['tilt_deg'], 10.)

    def test_single_plane_shift_moves_negative_floor_to_zero(self):
        report = self.process(options=replace(self.options, level_ground=True, seed=(0., 0., -1.33)))
        self.assertAlmostEqual(report['T_processed_input'][2][3], 1.33, places=6)
        self.assertLess(np.abs(self.points()[self.points()[:, 3] == 11., 2]).max(), 1e-6)

    def test_pick_selects_upper_plane_instead_of_lowest_plane(self):
        floor = scene(); floor = floor[floor[:, 3] == 11.]
        upper = floor.copy(); upper[:, 2] += .8; upper[:, 3] = 22.
        self.source.write_bytes(fixture_pcd(np.vstack([floor, upper])))
        self.process(options=replace(self.options, level_ground=True, seed=(0., 0., -.53)))
        result = self.points()
        np.testing.assert_allclose(result[result[:, 3] == 22., 2], 0., atol=1e-6)
        np.testing.assert_allclose(result[result[:, 3] == 11., 2], -.8, atol=1e-6)

    def test_wall_pick_is_rejected_instead_of_being_used_as_floor(self):
        with self.assertRaisesRegex(ValueError, '地面'):
            self.process(options=replace(self.options, level_ground=True, seed=(1.413, 0., .8)))
        self.assertFalse(list(self.output.glob('*.pcd')))

    def test_roof_density_cannot_override_explicit_floor_pick(self):
        points = scene()
        roof = points[points[:, 3] == 99.].copy(); roof[:, 2] = -.4
        self.source.write_bytes(fixture_pcd(np.vstack([points, np.repeat(roof, 8, axis=0)])))
        report = self.process(options=replace(self.options, level_ground=True, seed=(0., 0., -1.33)))
        self.assertAlmostEqual(report['ground_plane']['offset_input'], 1.33, places=5)

    def test_all_pcd_formats_have_the_same_voxel_centroids(self):
        result = None
        for mode in ['binary', 'ascii', 'binary_compressed']:
            with self.subTest(mode=mode):
                self.source.write_bytes(fixture_pcd(scene(), mode))
                output = self.root/mode
                process_cloud(self.source, output, self.options)
                contents = (output/'processed.pcd').read_bytes()
                if result is not None:
                    self.assertEqual(contents, result)
                result = contents

    def test_source_and_existing_outputs_never_overwritten(self):
        before = hashlib.sha256(self.source.read_bytes()).hexdigest()
        self.process()
        original_report = (self.output/'processing.json').read_bytes()
        with self.assertRaisesRegex(ValueError, '已存在'):
            self.process()
        self.assertEqual(original_report, (self.output/'processing.json').read_bytes())
        self.assertEqual(before, hashlib.sha256(self.source.read_bytes()).hexdigest())

    def test_cancellation_at_every_expensive_stage_cleans_partial_results(self):
        for stage in ['体素平均', '构建邻域索引', '构建局部平面', '拟合拾取地面', '写入新的完整']:
            with self.subTest(stage=stage):
                cancelled = [False]
                def progress(message):
                    if stage in message:
                        cancelled[0] = True
                output = self.root/str(len(list(self.root.iterdir())))
                options = ProcessingOptions(seed=(0., 0., -1.33))
                with self.assertRaises(ProcessingCancelled):
                    process_cloud(self.source, output, options, progress, lambda: cancelled[0])
                self.assertEqual(json.loads((output/'processing.json').read_text())['state'], 'cancelled')
                self.assertEqual(list(output.glob('*.pcd')), [])
                self.assertEqual(list(output.glob('.*.part')), [])

    def test_missing_seed_bad_options_tiny_cloud_and_voxel_limit_fail_explicitly(self):
        for change in [{'voxel_size': 0.}, {'std_ratio': float('nan')}, {'seed': (0, 0)},
                       {'level_ground': True}, {'mean_k': True}, {'maximum_voxels': 10_000_000}]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                replace(self.options, **change).validate()
        with self.assertRaisesRegex(ValueError, '体素'):
            self.process(options=replace(self.options, maximum_voxels=100))
        self.assertFalse(list(self.output.glob('*.pcd')))

    def test_corrupt_input_leaves_failed_manifest_without_partial_cloud(self):
        self.source.write_bytes(self.source.read_bytes()[:-1])
        with self.assertRaises(ValueError):
            self.process()
        self.assertEqual(json.loads((self.output/'processing.json').read_text())['state'], 'failed')
        self.assertFalse(list(self.output.glob('.*.part')))

    def test_changed_source_during_processing_is_detected(self):
        changed = [False]
        def progress(message):
            if '写入新的完整' in message and not changed[0]:
                self.source.write_bytes(self.source.read_bytes()+b'\n')
                changed[0] = True
        with self.assertRaisesRegex(ValueError, '发生变化'):
            self.process(progress=progress)
        self.assertFalse(list(self.output.glob('*.pcd')))

    def test_processed_map_can_generate_coordinate_matched_navigation_bundle(self):
        report = self.process(options=ProcessingOptions(seed=(0., 0., -1.33)))
        navigation = self.root/'navigation'
        bundle = export_navigation(report['pcd'], navigation, NavigationOptions(ground_z=0.))
        self.assertEqual(bundle['output_points'], report['statistics']['output_points'])
        self.assertEqual((navigation/'scan.pcd').read_bytes(), (navigation/'map_frame.pcd').read_bytes())
        self.assertGreater(bundle['statistics']['free_cells'], 100)
        self.assertEqual(bundle['T_map_input'], np.eye(4).tolist())

    def test_cli_accepts_paths_with_spaces_and_explicit_negative_floor_pick(self):
        script = Path(__file__).resolve().parents[3]/'scripts/process_pcd.py'
        output = self.root/'校正 地图'
        command = [sys.executable, str(script), '--pcd', str(self.source), '--output', str(output),
                   '--seed', '0', '0', '-1.33', '--no-planar-smoothing']
        result = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads((output/'processing.json').read_text())['state'], 'completed')


class ProcessingManagerTests(unittest.TestCase):
    def test_async_result_is_indexed_opened_and_raw_project_stays_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            events = []
            manager = ScannerManager(load_config(project_root=directory), lambda e, d: events.append((e, d)))
            try:
                item = manager.dispatch('project.create', {'name': '处理验收'})
                source = manager.store.path(item['id'])/'map.pcd'; source.write_bytes(fixture_pcd(scene()))
                raw = source.read_bytes()
                manager.store.save(item['id'], status='completed')
                manager.active_id = item['id']
                with self.assertRaisesRegex(ValueError, '结束'):
                    manager.dispatch('pcd.process', {})
                manager.active_id = None
                output = source.parent/'processing/result'
                accepted = manager.dispatch('pcd.process', {'id': item['id'], 'output': str(output),
                                            'options': {'seed': [0., 0., -1.33]}})
                self.assertTrue(accepted['accepted'])
                wait_until(lambda: not manager.operation, 20.)
                self.assertEqual(manager.error, '')
                self.assertEqual(manager.pcd_path, str(output/'processed.pcd'))
                info = manager.project_info(item['id'])
                self.assertEqual(len(info['processing_results']), 1)
                self.assertTrue(any('处理结果' in p['name'] for p in info['pcd_files']))
                self.assertEqual(source.read_bytes(), raw)
                self.assertEqual(len([1 for e, _ in events if e == 'pcd.processed']), 1)
            finally:
                manager.close()

    def test_manual_cancel_is_not_reported_as_an_application_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            events, started = [], threading.Event()
            manager = ScannerManager(load_config(project_root=directory), lambda e, d: events.append((e, d)))
            def work(source, output, options, progress, cancelled):
                started.set()
                end = time.monotonic()+5.
                while not cancelled() and time.monotonic() < end:
                    time.sleep(.01)
                self.assertTrue(cancelled())
                raise ProcessingCancelled('已取消')
            try:
                with patch('scanner_backend.cloud_processing.process_cloud', work):
                    manager.dispatch('pcd.process', {'pcd': '/unused.pcd', 'output': '/unused', 'options': {'level_ground': False}})
                    self.assertTrue(started.wait(3.))
                    manager.dispatch('pcd.process.cancel')
                    wait_until(lambda: not manager.operation)
                self.assertEqual(manager.error, '')
                self.assertTrue(any(e == 'pcd.processing_cancelled' for e, _ in events))
                self.assertFalse(any(e == 'pcd.processed' for e, _ in events))
            finally:
                manager.close()
