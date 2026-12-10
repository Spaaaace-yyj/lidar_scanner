import asyncio
import base64
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

import numpy as np

from scanner_backend.config import load_config
from scanner_backend.ipc import IpcServer
from scanner_backend.manager import ScannerManager
from scanner_backend.pcd import VoxelPreview, lzf_decompress, read_pcd
from scanner_backend.processes import ManagedProcess
from scanner_backend.replay import ReplayPlayer, read_index
from scanner_backend.ros_bridge import cloud_xyzi
from scanner_backend.storage import CaptureSink, ProjectStore, write_pcd_from_binary


def wait_until(predicate, timeout=5):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.02)
    raise AssertionError('Timed out waiting for condition')


def fixture_pcd(points, mode='binary'):
    count = len(points)
    header = (f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
              f'COUNT 1 1 1 1\nWIDTH {count}\nHEIGHT 1\nPOINTS {count}\nDATA {mode}\n').encode()
    matrix = np.asarray(points, dtype='<f4')
    if mode == 'binary':
        return header + matrix.tobytes()
    if mode == 'ascii':
        return header + ('\n'.join(' '.join(map(str, row)) for row in points) + '\n').encode()
    payload = matrix.T.copy().tobytes()
    compressed = b''.join(bytes([len(payload[i:i+32])-1]) + payload[i:i+32]
                          for i in range(0, len(payload), 32))
    return header + struct.pack('<II', len(compressed), len(payload)) + compressed


class StorageTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.config = load_config(project_root=self.temp.name)
        self.store = ProjectStore(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def test_unicode_name_and_path_traversal_rejected(self):
        item = self.store.create('室内扫描 / 北楼', self.config)
        self.assertEqual(self.store.load(item['id'])['name'], '室内扫描 / 北楼')
        for value in ['..', '../secret', '/tmp/secret', 'x/y']:
            with self.assertRaises((ValueError, OSError)):
                self.store.load(value)

    def test_name_change_does_not_move_data_and_trash_is_recoverable(self):
        item = self.store.create('first', self.config)
        marker = self.store.path(item['id']) / 'marker'
        marker.write_text('preserved')
        self.store.rename(item['id'], 'second')
        self.assertEqual(marker.read_text(), 'preserved')
        destination = Path(self.store.trash(item['id']))
        self.assertEqual((destination/'marker').read_text(), 'preserved')
        self.assertEqual(self.store.list(), [])

    def test_atomic_manifest_is_valid_after_updates(self):
        item = self.store.create('one', self.config)
        for i in range(10):
            self.store.save(item['id'], point_count=i)
        self.assertEqual(self.store.load(item['id'])['point_count'], 9)
        self.assertEqual(list(self.store.path(item['id']).glob('*.tmp')), [])

    def test_capture_preserves_full_points_and_timestamps(self):
        item = self.store.create('capture', self.config)
        errors = []
        sink = CaptureSink(self.store.path(item['id']), 1024*1024, errors.append)
        values = np.asarray([[1,2,3,4], [5,6,7,8]], dtype='<f4')
        sink.cloud(values.tobytes(), 1796900000123456789)
        sink.odometry([1,2,3,0,0,0,1], 1796900000123456789)
        summary = sink.close()
        self.assertEqual(summary['point_count'], 2)
        data, count = read_pcd(self.store.path(item['id'])/'map.pcd')
        np.testing.assert_equal(np.frombuffer(data,dtype='<f4').reshape(-1,4),values)
        self.assertEqual(count,2)
        self.assertIn('1796900000.123456789', (self.store.path(item['id'])/'trajectory.tum').read_text())
        self.assertEqual(errors,[])

    def test_queue_overflow_stops_with_explicit_error(self):
        item = self.store.create('overflow',self.config)
        event = threading.Event()
        sink = CaptureSink(self.store.path(item['id']),16,lambda _:event.set())
        self.assertFalse(sink.cloud(b'\0'*32,0))
        self.assertTrue(event.wait(2))
        self.assertTrue(sink.close()['capture_error'])

    def test_crash_recovery_exports_only_complete_points(self):
        item = self.store.create('crash',self.config)
        self.store.save(item['id'],status='recording')
        (self.store.path(item['id'])/'capture/clouds.bin').write_bytes(struct.pack('<4f',1,2,3,4)+b'bad')
        self.assertEqual(self.store.recover(),[item['id']])
        self.assertEqual(self.store.load(item['id'])['status'],'interrupted')
        self.assertEqual(read_pcd(self.store.path(item['id'])/'map.pcd')[1],1)


class CloudTests(unittest.TestCase):
    def test_pcd_ascii_binary_and_compressed(self):
        values=[[1,2,3,4],[-4,5,6,7],[8,9,10,11]]
        with tempfile.TemporaryDirectory() as root:
            for mode in ['ascii','binary','binary_compressed']:
                path=Path(root)/'test.pcd';path.write_bytes(fixture_pcd(values,mode))
                binary,total=read_pcd(path)
                self.assertEqual(total,3)
                np.testing.assert_allclose(np.frombuffer(binary,dtype='<f4').reshape(-1,4),values)

    def test_lzf_overlap_and_malformed_input(self):
        self.assertEqual(lzf_decompress(b'\x02abc\x80\x02',9),b'abcabcabc')
        for data,length in [(b'\x05abc',6),(b'\x80\x02',6),(b'\x00a',2)]:
            with self.assertRaises(ValueError):lzf_decompress(data,length)

    def test_pcd_preview_budget_and_truncated_payload(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'test.pcd';path.write_bytes(fixture_pcd([[i,0,0,1] for i in range(100)]))
            data,total=read_pcd(path,maximum=7)
            self.assertEqual(total,100);self.assertLessEqual(len(data)//16,7)
            path.write_bytes(path.read_bytes()[:-5])
            with self.assertRaises(ValueError):read_pcd(path)

    def test_compressed_pcd_decompression_limit(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'test.pcd';path.write_bytes(fixture_pcd([[1,2,3,4]],'binary_compressed'))
            with self.assertRaises(ValueError):read_pcd(path,decompression_limit=8)

    def test_voxel_budget_does_not_change_archive(self):
        preview=VoxelPreview(.1,maximum=5,cache=10)
        values=np.asarray([[i,0,0,2] for i in range(30)],dtype='<f4').tobytes()
        preview.add(values)
        self.assertLessEqual(len(preview.points),10)
        self.assertLessEqual(len(preview.snapshot())//16,5)
        self.assertEqual(len(values)//16,30)

    def test_ros_cloud_big_endian_organized_rows_with_padding(self):
        fields=[SimpleNamespace(name=name,offset=offset,datatype=7,count=1)
                for name,offset in [('intensity',0),('z',4),('x',8),('y',12)]]
        row=lambda i:struct.pack('>4f',i,3,1,2)+b'pad!'
        message=SimpleNamespace(fields=fields,width=1,height=2,point_step=16,row_step=20,
                                is_bigendian=True,data=row(4)+row(8))
        result=np.frombuffer(cloud_xyzi(message),dtype='<f4').reshape(-1,4)
        np.testing.assert_equal(result,[[1,2,3,4],[1,2,3,8]])
        message.data=b'bad'
        with self.assertRaises(ValueError):cloud_xyzi(message)


class FakeBridge:
    driver_running=True
    mapping_enabled=False
    def close(self):pass


class ManagerTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        config=load_config(project_root=self.temp.name);config['minimum_free_bytes']=0
        self.events=[]
        self.manager=ScannerManager(config,lambda e,d:self.events.append((e,d)),demo=True)
        self.manager.attach_bridge(FakeBridge())
        self.manager.sensor('lidar');self.manager.sensor('imu')

    def tearDown(self):
        self.manager.close();self.temp.cleanup()

    def start(self):
        project=self.manager.dispatch('project.create',{'name':'扫描项目'})
        self.manager.dispatch('scan.start')
        wait_until(lambda:self.manager.state=='initializing')
        self.manager.cloud(struct.pack('<4f',1,2,3,4),100,'camera_init')
        self.manager.odometry([1,2,3,0,0,0,1],100,'camera_init')
        wait_until(lambda:self.manager.state=='scanning' and not self.manager.operation)
        return project

    def test_normal_stop_creates_map_native_pcd_and_pose_archive(self):
        project=self.start();self.manager.dispatch('scan.stop')
        wait_until(lambda:not self.manager.operation)
        self.assertEqual(self.manager.store.load(project['id'])['status'],'completed')
        self.assertTrue((self.manager.store.path(project['id'])/'map.pcd').exists())
        self.assertTrue(self.manager.project_info(project['id'])['pcd_files'])

    def test_disconnect_saves_existing_map_and_rejects_resume(self):
        project=self.start();self.manager.bridge.driver_running=False
        self.manager.tick();wait_until(lambda:not self.manager.operation and not self.manager.active_id)
        item=self.manager.store.load(project['id'])
        self.assertEqual(item['status'],'interrupted');self.assertGreater(item['point_count'],0)
        self.manager.bridge.driver_running=True;self.manager.sensor('lidar');self.manager.sensor('imu')
        self.manager.dispatch('scan.start');wait_until(lambda:not self.manager.operation)
        self.assertEqual(self.manager.store.load(project['id'])['status'],'interrupted')
        self.assertIn('新建项目',self.manager.error)

    def test_restart_finishes_project_and_requires_a_new_project(self):
        project=self.start();self.manager.dispatch('driver.restart')
        wait_until(lambda:not self.manager.operation)
        self.assertEqual(self.manager.store.load(project['id'])['status'],'interrupted')
        self.assertIsNone(self.manager.active_id)
        self.assertTrue(self.manager.bridge.driver_running)

    def test_mismatched_frame_is_a_fault_not_a_misplaced_map(self):
        project=self.start()
        self.manager.cloud(struct.pack('<4f',1,2,3,4),200,'body')
        wait_until(lambda:not self.manager.active_id)
        self.assertEqual(self.manager.store.load(project['id'])['status'],'interrupted')

    def test_no_recording_without_sensor_or_storage(self):
        self.manager.dispatch('project.create',{'name':'draft'})
        self.manager.bridge.driver_running=False
        self.manager.dispatch('scan.start');wait_until(lambda:not self.manager.operation)
        self.assertIsNone(self.manager.active_id)
        self.assertIn('未连接',self.manager.error)

    def test_no_replay_or_delete_during_scanning(self):
        project=self.start()
        for method,params in [('replay.open',{'id':project['id']}),('project.trash',{'id':project['id']})]:
            with self.assertRaises(ValueError):self.manager.dispatch(method,params)

    def test_export_rejects_recursive_destination(self):
        project=self.manager.dispatch('project.create',{'name':'export'})
        self.manager.dispatch('project.export',{'id':project['id'],'destination':str(self.manager.store.path(project['id'])/'export')})
        wait_until(lambda:not self.manager.operation)
        self.assertIn('内部',self.manager.error)

    def test_shutdown_during_initialization_saves_and_exits(self):
        project=self.manager.dispatch('project.create',{'name':'退出测试'})
        done=threading.Event();self.manager.shutdown_callback=done.set
        self.manager.dispatch('scan.start')
        wait_until(lambda:self.manager.state=='initializing')
        self.manager.dispatch('shutdown')
        self.assertTrue(done.wait(3))
        wait_until(lambda:not self.manager.operation)
        self.assertIsNone(self.manager.active_id)
        self.assertEqual(self.manager.store.load(project['id'])['status'],'completed')

    def test_metadata_write_failure_still_closes_capture(self):
        project=self.start()
        original=self.manager.store.save
        def fail(*args,**kwargs):raise OSError('disk quota exceeded')
        self.manager.store.save=fail
        try:
            self.manager.dispatch('scan.stop');wait_until(lambda:not self.manager.operation)
            self.assertIsNone(self.manager.active_id)
            self.assertIsNone(self.manager.capture)
            self.assertEqual(self.manager.state,'error')
            self.assertTrue((self.manager.store.path(project['id'])/'map.pcd').exists())
        finally:self.manager.store.save=original

    def test_root_lock_prevents_recovering_another_live_session(self):
        project=self.start()
        with self.assertRaises(RuntimeError):ScannerManager(self.manager.config)
        self.assertEqual(self.manager.store.load(project['id'])['status'],'recording')

    def test_topic_changes_require_application_restart(self):
        self.manager.bridge.driver_running=False
        with self.assertRaises(ValueError):self.manager.dispatch('settings.update',{'cloud_topic':'/other'})
        self.assertEqual(self.manager.config['cloud_topic'],'/cloud_registered')

    def test_writer_fault_at_initialization_boundary_is_not_lost(self):
        original=self.manager.store.save
        def save(identity,**changes):
            result=original(identity,**changes)
            if changes.get('status')=='recording':
                self.manager.fault('模拟写盘队列错误')
            return result
        self.manager.store.save=save
        project=self.start()
        self.manager.tick()
        wait_until(lambda:not self.manager.operation and not self.manager.active_id)
        self.assertEqual(self.manager.store.load(project['id'])['status'],'interrupted')
        self.assertIn('写盘队列',self.manager.error)

    def test_recorder_cli_failure_shows_stderr_and_does_not_start_mapper(self):
        self.manager.demo=False
        self.manager.driver=SimpleNamespace(alive=lambda:True,stop=lambda:None)
        self.manager.bridge.ensure_exclusive_mapping=lambda:None
        config=Path(self.temp.name)/'fixture.yaml';config.write_text('laserMapping: {ros__parameters: {}}')
        self.manager.config['pointlio_config']=str(config)
        created=[]
        def factory(name,argv,logfile,on_log):
            created.append(name)
            self.assertNotIn('--node-name',argv)
            return ManagedProcess(name,[sys.executable,'-c',
                "import sys; print(\"ros2 bag record: error: invalid choice: 'mcap' (choose from 'sqlite3')\",file=sys.stderr); sys.exit(2)"],logfile,on_log)
        self.manager.process_factory=factory
        project=self.manager.dispatch('project.create',{'name':'录包失败诊断'})
        self.manager.dispatch('scan.start')
        wait_until(lambda:not self.manager.operation and not self.manager.active_id)
        item=self.manager.store.load(project['id'])
        self.assertEqual(item['status'],'interrupted')
        self.assertEqual(created,['recorder'])
        self.assertIn("invalid choice: 'mcap'",item['error'])
        self.assertIn('ros-humble-rosbag2-storage-mcap',item['error'])
        self.assertIn(str(self.manager.store.path(project['id'])/'logs/recorder.log'),item['error'])


class ReplayTests(unittest.TestCase):
    def test_seek_rebuild_and_pause_without_ros(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root);(path/'capture').mkdir()
            (path/'capture/clouds.bin').write_bytes(struct.pack('<8f',1,2,3,4,5,6,7,8))
            (path/'capture/frames.jsonl').write_text(
                json.dumps({'t_ns':0,'offset':0,'count':1})+'\n'+
                json.dumps({'t_ns':1_000_000_000,'offset':16,'count':1})+'\n')
            (path/'capture/poses.jsonl').write_text(json.dumps({'t_ns':1_000_000_000,'pose':[1,2,3,0,0,0,1]})+'\n')
            clouds=[];poses=[];states=[];errors=[]
            player=ReplayPlayer(path,clouds.append,poses.append,clouds.clear,states.append,errors.append)
            player.seek(1)
            wait_until(lambda:states and states[-1]['position']==1 and not states[-1]['rebuilding'])
            self.assertEqual(len(clouds),2);self.assertEqual(poses[-1][:3],[1,2,3])
            player.set_speed(2);player.seek(.5)
            wait_until(lambda:states[-1]['position']==.5 and not states[-1]['rebuilding'])
            self.assertEqual(len(clouds),1)
            with self.assertRaises(ValueError):player.set_speed(100)
            player.close();self.assertFalse(errors)

    def test_crash_tail_in_index_is_ignored(self):
        with tempfile.TemporaryDirectory() as root:
            path=Path(root)/'frames.jsonl'
            path.write_text('{"t_ns":0,"offset":0,"count":1}\n{"bad"')
            self.assertEqual(len(read_index(path,16)),1)


class ProcessTests(unittest.TestCase):
    def test_launching_thread_exit_does_not_stop_the_owned_process(self):
        with tempfile.TemporaryDirectory() as root:
            release=threading.Event();ready=threading.Event();result=[]
            def launch():
                result.append(ManagedProcess('worker',[sys.executable,'-c',
                    "import time; print('READY',flush=True); time.sleep(60)"],
                    Path(root)/'worker.log',lambda _s,line:ready.set() if line=='READY' else None).start())
                release.wait(5)
            worker=threading.Thread(target=launch);worker.start()
            try:
                self.assertTrue(ready.wait(3))
                release.set();worker.join(2)
                time.sleep(.3)
                self.assertTrue(result[0].alive(),'mapper must survive its initialization task thread')
            finally:
                release.set();worker.join(2)
                if result:result[0].stop(interrupt_timeout=2)

    def test_backend_death_interrupts_and_saves_owned_child(self):
        with tempfile.TemporaryDirectory() as root:
            marker=Path(root)/'saved';log=Path(root)/'child.log'
            child="import signal,time,pathlib; signal.signal(signal.SIGINT,lambda *a:(pathlib.Path(%r).write_text('saved'),exit(0))); print('READY',flush=True); time.sleep(60)" % str(marker)
            parent_code=("from scanner_backend.processes import ManagedProcess; import time; "
                "p=ManagedProcess('orphan',%r,%r).start(); time.sleep(60)" %
                ([sys.executable,'-c',child],str(log)))
            parent=subprocess.Popen([sys.executable,'-c',parent_code])
            try:
                wait_until(lambda:log.exists() and 'READY' in log.read_text().splitlines())
                parent.terminate();parent.wait(3)
                wait_until(marker.exists)
                self.assertEqual(marker.read_text(),'saved')
            finally:
                if parent.poll() is None:parent.terminate();parent.wait(3)

    def test_graceful_stop_only_targets_owned_process_group(self):
        with tempfile.TemporaryDirectory() as root:
            marker=Path(root)/'stopped'
            code="import signal,time,pathlib; signal.signal(signal.SIGINT,lambda *a:(pathlib.Path(%r).write_text('saved'),exit(0))); print('READY',flush=True); time.sleep(60)" % str(marker)
            outside=subprocess.Popen([sys.executable,'-c','import time;time.sleep(60)'])
            process=ManagedProcess('test',[sys.executable,'-c',code],Path(root)/'process.log').start()
            try:
                wait_until(lambda:'READY' in (Path(root)/'process.log').read_text().splitlines())
                process.stop(interrupt_timeout=3)
                self.assertEqual(marker.read_text(),'saved')
                self.assertFalse(process.forced)
                self.assertIsNone(outside.poll())
            finally:
                process.stop(interrupt_timeout=.1);outside.terminate();outside.wait()


class IpcTests(unittest.IsolatedAsyncioTestCase):
    async def test_protocol_and_single_owner_lock(self):
        with tempfile.TemporaryDirectory() as root:
            config=load_config(project_root=str(Path(root)/'projects'))
            manager=ScannerManager(config)
            server=IpcServer(manager,Path(root)/'control.sock')
            try:
                await server.start()
            except PermissionError:
                manager.close()
                self.skipTest('当前执行环境禁止 Unix socket；在 Ubuntu CI 中执行本用例')
            with self.assertRaises(RuntimeError):IpcServer.acquire_lock(server.path)
            reader,writer=await asyncio.open_unix_connection(str(server.path))
            try:
                writer.write(b'{"id":1,"method":"project.create","params":{"name":"test"}}\n')
                await writer.drain()
                while True:
                    response=json.loads(await asyncio.wait_for(reader.readline(),2))
                    if response.get('id')==1:break
                self.assertTrue(response['ok'])
                writer.write(b'{"id":2,"method":"unknown"}\n');await writer.drain()
                while True:
                    response=json.loads(await asyncio.wait_for(reader.readline(),2))
                    if response.get('id')==2:break
                self.assertFalse(response['ok'])
            finally:
                writer.close();await writer.wait_closed();await server.close();manager.close()


if __name__=='__main__':
    unittest.main()
