import struct
import tempfile
import threading
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

from scanner_backend.config import load_config
from scanner_backend.manager import ScannerManager
from scanner_backend.pcd import VoxelPreview, read_pcd
from scanner_backend.preview_worker import PreviewWorker
from scanner_backend.usb_protocol import Outbox
from test_core import wait_until


class PreviewPipelineTests(unittest.TestCase):
    def test_slow_preview_does_not_block_sensors_or_drop_archive(self):
        with tempfile.TemporaryDirectory() as root:
            config = load_config(project_root=root); config['minimum_free_bytes'] = 0
            manager = ScannerManager(config, demo=True)
            manager.attach_bridge(SimpleNamespace(driver_running=True, mapping_enabled=False, close=lambda: None))
            release, entered = threading.Event(), threading.Event()
            try:
                manager.sensor('lidar'); manager.sensor('imu')
                project = manager.dispatch('project.create', {'name': 'slow preview'})
                manager.dispatch('scan.start')
                wait_until(lambda: manager.state == 'initializing')
                manager.cloud(struct.pack('<4f', 0, 0, 0, 1), 1, 'camera_init')
                manager.odometry([0, 0, 0, 0, 0, 0, 1], 1, 'camera_init')
                wait_until(lambda: manager.state == 'scanning' and not manager.operation)
                original = manager.preview.add
                def slow(binary, generation=None):
                    entered.set(); release.wait(3); original(binary, generation)
                with patch.object(manager.preview, 'add', side_effect=slow):
                    manager.cloud(struct.pack('<4f', 1, 0, 0, 1), 2, 'camera_init')
                    self.assertTrue(entered.wait(1))
                    def ingress():
                        for i in range(200):
                            manager.sensor('imu')
                            manager.cloud(struct.pack('<4f', i + 2, 0, 0, 1), i + 3, 'camera_init')
                            manager.odometry([i, 0, 0, 0, 0, 0, 1], i + 3, 'camera_init')
                        manager.tick()
                    producer = threading.Thread(target=ingress, daemon=True)
                    producer.start(); producer.join(timeout=1)
                    self.assertFalse(producer.is_alive(), 'ROS ingress waited on preview processing')
                    self.assertEqual(manager.pose[0], 199)
                    self.assertGreaterEqual(manager.imu_count, 201)
                    self.assertGreater(manager.live_preview.status()['dropped_frames'], 0)
                    release.set()
                    wait_until(lambda: manager.live_preview.status()['completed_frames'] >= 2)
                manager.dispatch('scan.stop'); wait_until(lambda: not manager.operation)
                self.assertEqual(read_pcd(manager.store.path(project['id']) / 'map.pcd')[1], 202)
            finally:
                release.set(); manager.close()

    def test_reset_invalidates_an_inflight_preview_and_pending_old_frames(self):
        preview = VoxelPreview(.1, 10, 20); worker = PreviewWorker()
        entered, release = threading.Event(), threading.Event()
        original = preview.add
        def blocked(binary, generation=None):
            entered.set(); release.wait(2); original(binary, generation)
        try:
            with patch.object(preview, 'add', side_effect=blocked):
                worker.submit(preview, struct.pack('<4f', 1, 0, 0, 1))
                self.assertTrue(entered.wait(1))
                preview.clear()
                self.assertEqual(worker.snapshot(preview), b'')
                worker.submit(preview, struct.pack('<4f', 99, 0, 0, 1)); release.set()
                wait_until(lambda: bool(worker.snapshot(preview)))
                values = np.frombuffer(worker.snapshot(preview), dtype='<f4').reshape(-1, 4)
                self.assertEqual(values[:, 0].tolist(), [99])
        finally:
            release.set(); worker.close()
        self.assertFalse(worker.thread.is_alive())

    def test_dense_voxels_update_and_evict_without_stale_slot_contents(self):
        preview = VoxelPreview(1, maximum=4, cache=4)
        preview.add(np.array([[i, 0, 0, i] for i in range(20)], dtype='<f4').tobytes())
        self.assertEqual(len(preview.points), 4)
        before = np.frombuffer(preview.snapshot(), dtype='<f4').reshape(-1, 4).copy()
        before[:, 3] = 255
        preview.add(before.tobytes())
        self.assertTrue((np.frombuffer(preview.snapshot(), dtype='<f4').reshape(-1, 4)[:, 3] == 255).all())
        generation = preview.generation; preview.clear()
        preview.add(before.tobytes(), generation)
        self.assertEqual(preview.snapshot(), b'')

    def test_slow_usb_keeps_latest_telemetry_and_preserves_rpc_responses(self):
        out = Outbox()
        out.control({'id': 10, 'ok': True}, 7)
        for i in range(10000):
            out.control({'event': 'pose', 'data': {'pose': [i]}}, 7)
            out.control({'event': 'status', 'data': {'sequence': i}}, 7)
        out.control({'id': 11, 'ok': False}, 7)
        self.assertEqual(len(out.controls), 2)
        self.assertEqual(len(out.telemetry), 2)
        self.assertEqual(out.take_envelope(), (7, {'id': 10, 'ok': True}))
        self.assertEqual(out.take_control()['id'], 11)
        self.assertEqual(out.take_control()['data']['pose'], [9999])
        self.assertEqual(out.take_control()['data']['sequence'], 9999)
        self.assertIsNone(out.take_control())
        out.control({'event': 'pose', 'data': {'pose': [1]}}, 7)
        out.reset_preview()
        self.assertIsNone(out.take_control())
