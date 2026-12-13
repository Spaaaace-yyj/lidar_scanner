"""Application state machine. Completed/interrupted projects can never resume a scan."""
from __future__ import annotations

import base64
import fcntl
from collections import deque
import json
import os
from pathlib import Path
import shutil
import threading
import time

from .config import validate
from .pcd import VoxelPreview, read_pcd
from .processes import ManagedProcess, process_failure
from .preview_worker import PreviewWorker
from .replay import ReplayPlayer
from .storage import CaptureSink, ProjectStore, atomic_json, utc_now


class ScannerManager:
    ACTIVE = {'starting', 'initializing', 'scanning', 'finalizing'}

    def __init__(self, config, emit=None, demo=False, config_path=None, process_factory=ManagedProcess):
        self.config = dict(config)
        self.store = ProjectStore(config['project_root'])
        self.store_lock = self._lock_store(self.store)
        try:
            self.store.recover()
        except Exception:
            self.store_lock.close()
            raise
        self.config_path = config_path
        self.emit = emit or (lambda event, value: None)
        self.control_mode = 'qt'
        self.binary_emit = None
        self.mobile_status = lambda: {'state': 'disabled', 'connected': False}
        self.last_view_binary = b''
        self.pcd_path = ''
        self.navigation_progress = ''
        self.processing_progress = ''
        self.processing_cancel = threading.Event()
        self.demo = demo
        self.process_factory = process_factory
        self.lock = threading.RLock()
        self.state = 'idle'
        self.operation = ''
        self.error = ''
        self.selected_id = self.active_id = None
        self.capture = self.driver = self.mapper = self.recorder = self.player = None
        self.preview = self._new_preview()
        self.live_preview = PreviewWorker()
        self.bridge = None
        self.ros_error = ''
        self.abort = threading.Event()
        self.pending_fault = ''
        self.last_lidar = self.last_imu = self.last_cloud = self.last_odom = 0.0
        self.lidar_count = self.imu_count = 0
        self.rate_reference = (time.monotonic(), 0, 0)
        self.rates = {'lidar_hz': 0.0, 'imu_hz': 0.0}
        self.pose = None
        self.trajectory = deque(maxlen=12000)
        self.last_preview = self.last_status = self.last_disk_check = 0.0
        self.last_pose_emit = 0.0
        self.pose_changed = False
        self.closed = False
        self.shutdown_requested = False
        self.shutdown_callback = lambda: None
        self.log_directory = Path(os.environ.get('XDG_DATA_HOME', str(Path.home() / '.local/share'))) / 'lidar_scanner/logs'

    def _new_preview(self):
        return VoxelPreview(float(self.config['preview_voxel']), int(self.config['preview_max_points']),
                            int(self.config['preview_cache_points']))

    @staticmethod
    def _lock_store(store):
        stream = (store.root / '.scanner.lock').open('a')
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            stream.close()
            raise RuntimeError('该项目目录正在被另一扫描服务使用，请关闭另一实例或选择不同目录')
        return stream

    def _free_bytes(self):
        try:
            return shutil.disk_usage(self.store.root).free
        except OSError:
            return 0

    def attach_bridge(self, bridge):
        self.bridge = bridge

    def connected(self):
        now = time.monotonic()
        timeout = float(self.config['disconnect_timeout'])
        return self.driver_alive() and now - self.last_lidar < timeout and now - self.last_imu < timeout

    def driver_alive(self):
        return bool(self.bridge.driver_running) if self.demo and self.bridge else bool(self.driver and self.driver.alive())

    def status(self):
        with self.lock:
            capture = self.capture
            return {
                'state': self.state, 'operation': self.operation, 'error': self.error,
                'control_mode': self.control_mode, 'mobile': self.mobile_status(), 'pcd_path': self.pcd_path,
                'demo': self.demo, 'ros_available': self.demo or (self.bridge is not None),
                'ros_error': self.ros_error, 'driver_running': self.driver_alive(),
                'connected': self.connected(), 'selected_project': self.selected_id,
                'active_project': self.active_id, 'project_root': str(self.store.root),
                'rates': dict(self.rates), 'pose': self.pose,
                'preview': self.live_preview.status(),
                'navigation_progress': self.navigation_progress,
                'processing_progress': self.processing_progress,
                'point_count': capture.point_count if capture else 0,
                'frame_count': capture.frame_count if capture else 0,
                'duration': (time.monotonic_ns() - capture.started_ns) / 1e9 if capture else 0.0,
                'free_bytes': self._free_bytes(),
            }

    def log(self, source, text):
        self.emit('log', {'source': source, 'text': str(text)[-2000:], 'time': utc_now()})

    def _submit(self, operation, function):
        with self.lock:
            if self.operation:
                raise ValueError('正在执行“' + self.operation + '”，请稍候')
            self.operation = operation

        def run():
            try:
                function()
            except Exception as error:
                self.error = str(error)
                self.log('application', self.error)
                self.emit('error', {'message': self.error})
            finally:
                with self.lock:
                    self.operation = ''
                self.emit('status', self.status())
                self.emit('projects', self.store.list())
                if self.shutdown_requested and operation != 'shutdown':
                    self._submit('shutdown', self._shutdown)
        threading.Thread(target=run, daemon=True, name='task-' + operation).start()
        self.emit('status', self.status())
        return {'accepted': True, 'operation': operation}

    def _require_idle(self):
        if self.active_id or self.operation:
            raise ValueError('请先结束当前采集或等待操作完成')

    def dispatch(self, method, params=None):
        params = params or {}
        if self.shutdown_requested and method not in {'shutdown', 'status', 'settings.get', 'projects.list', 'project.info'}:
            raise ValueError('正在保存并退出，请稍候')
        if method == 'status':
            return self.status()
        if method == 'settings.get':
            return dict(self.config)
        if method == 'projects.list':
            return self.store.list()
        if method == 'project.info':
            return self.project_info(params['id'])
        if method == 'files.list':
            return self._list_files(params.get('path'))
        if method == 'settings.update':
            self._require_idle()
            if self.driver_alive() or self.player:
                raise ValueError('修改设置前请停止驱动和回放')
            editable = {'lidar_ip', 'host_ip', 'configure_dest', 'project_root', 'pointlio_config',
                        'preview_max_points', 'preview_cache_points', 'preview_voxel'}
            if set(params) - editable:
                raise ValueError('该高级设置须在退出软件后修改配置文件，再重新启动')
            updated = validate({**self.config, **params})
            new_store = ProjectStore(updated['project_root'])
            new_lock = self._lock_store(new_store) if new_store.root != self.store.root else None
            try:
                if new_lock:
                    new_store.recover()
                if self.config_path:
                    atomic_json(self.config_path, updated)
            except Exception:
                if new_lock: new_lock.close()
                raise
            if new_lock:
                self.store_lock.close()
                self.store_lock = new_lock
            self.config, self.store = updated, new_store
            self.preview = self._new_preview()
            self.selected_id = None
            self.state = 'idle'
            self._reset_view()
            self.emit('status', self.status())
            return dict(self.config)
        if method == 'project.create':
            self._require_idle()
            self._close_player()
            item = self.store.create(params.get('name', ''), self.config, self.demo)
            self.selected_id, self.state, self.error = item['id'], 'ready', ''
            self._reset_view()
            self.emit('projects', self.store.list())
            self.emit('project', self.project_info(item['id']))
            self.emit('status', self.status())
            return item
        if method == 'project.open':
            self._require_idle()
            self._close_player()
            item = self.store.load(params['id'])
            self.selected_id = item['id']
            self.state = 'ready' if item['status'] == 'draft' else 'viewing'
            self._reset_view()
            result = self.project_info(item['id'])
            self.emit('project', result)
            self.emit('status', self.status())
            return result
        if method == 'project.rename':
            self._require_idle()
            return self.store.rename(params['id'], params['name'])
        if method == 'project.trash':
            self._require_idle()
            self._close_player()
            result = self.store.trash(params['id'])
            if self.selected_id == params['id']:
                self.selected_id, self.state = None, 'idle'
                self._reset_view()
            return {'trash_path': result}
        if method == 'project.export':
            self._require_idle()
            destination = params.get('destination') or str(Path.home() / 'LidarScannerExports')
            return self._submit('export', lambda: self._export(params['id'], destination))
        if method == 'navigation.export':
            self._require_idle()
            self._close_player()
            self.error = ''
            return self._submit('navigation_export', lambda: self._export_navigation(dict(params)))
        if method == 'pcd.process':
            self._require_idle()
            self._close_player()
            self.error = ''
            self.processing_cancel.clear()
            return self._submit('pcd_process', lambda: self._process_pcd(dict(params)))
        if method == 'pcd.process.cancel':
            if self.operation != 'pcd_process':
                raise ValueError('当前没有离线点云处理任务')
            self.processing_cancel.set()
            return {'accepted': True}
        if method == 'driver.start':
            return self._submit('driver_start', self._start_driver)
        if method == 'driver.stop':
            if self.active_id:
                raise ValueError('请先停止建图并保存，再停止雷达')
            return self._submit('driver_stop', self._stop_driver)
        if method == 'driver.restart':
            def restart():
                if self.active_id:
                    self._finalize_scan('用户重启雷达，当前项目已结束；请新建项目扫描')
                self._stop_driver()
                self._start_driver()
            if self.active_id and self.operation:
                raise ValueError('请等待当前初始化/保存完成后再重启雷达')
            return self._submit('driver_restart', restart)
        if method == 'scan.start':
            return self._submit('scan_start', self._start_scan)
        if method == 'scan.stop':
            if not self.active_id:
                raise ValueError('当前没有正在进行的采集')
            if self.operation:
                self.abort.set()
                return {'accepted': True, 'operation': 'stop_requested'}
            return self._submit('scan_stop', lambda: self._finalize_scan(''))
        if method == 'pcd.open':
            self._require_idle()
            self._close_player()
            return self._submit('load_pcd', lambda: self._open_pcd(params['path']))
        if method == 'replay.open':
            self._require_idle()
            return self._submit('open_replay', lambda: self._open_replay(params['id']))
        if method.startswith('replay.'):
            if not self.player:
                raise ValueError('请先打开一个项目回放')
            action = method.split('.')[1]
            if action == 'play': self.player.play()
            elif action == 'pause': self.player.pause()
            elif action == 'seek': self.player.seek(params['position'])
            elif action == 'speed': self.player.set_speed(params['speed'])
            elif action == 'close': self._close_player()
            else: raise ValueError('未知的回放操作')
            return {'accepted': True}
        if method == 'demo.disconnect' and self.demo:
            self.bridge.driver_running = False
            self.fault('演示：雷达连接中断，已保存故障前数据；请重启雷达并新建项目')
            return {'accepted': True}
        if method == 'shutdown':
            self.shutdown_requested = True
            self.abort.set()
            if self.operation:
                return {'accepted': True, 'operation': 'shutdown_requested'}
            return self._submit('shutdown', self._shutdown)
        raise ValueError('未知操作：' + method)

    def _shutdown(self):
        try:
            if self.active_id:
                self._finalize_scan('')
            self._close_player()
            self._stop_driver()
        finally:
            self.shutdown_callback()

    def project_info(self, identity):
        item = self.store.load(identity)
        path = self.store.path(identity)
        pc_files = []
        if (path / 'map.pcd').is_file():
            pc_files.append({'name': '完整地图 map.pcd', 'path': str(path / 'map.pcd')})
        for pcd in sorted((path / 'pointlio').glob('*.pcd')):
            pc_files.append({'name': 'Point-LIO / ' + pcd.name, 'path': str(pcd)})
        for entry in item.get('navigation_exports', []):
            pcd = Path(entry['path']) / 'map_frame.pcd'
            if pcd.is_file():
                label = '导航地图 / ' if entry.get('compatibility_profile') == 'lcrm-dev_new_urdf-map-v2' else '旧版导航图（请重新导出） / '
                pc_files.append({'name': label+pcd.parent.name, 'path': str(pcd)})
        for entry in item.get('processing_results', []):
            pcd = Path(entry['path'])/'processed.pcd'
            if pcd.is_file():
                pc_files.append({'name': '处理结果 / '+pcd.parent.name, 'path': str(pcd)})
            patch = pcd.parent/'ground_patch.pcd'
            if patch.is_file():
                pc_files.append({'name': '拟合地面片段（仅核查） / '+pcd.parent.name, 'path': str(patch)})
        return {**item, 'path': str(path), 'pcd_files': pc_files,
                'has_replay': (path / 'capture/frames.jsonl').is_file()}

    def _export_navigation(self, params):
        from .navigation_export import NavigationOptions, export_navigation
        identity = params.get('id')
        if identity and self.store.load(identity)['status'] not in {'completed', 'interrupted'}:
            raise ValueError('请先结束并保存扫描项目，或直接选择外部 PCD 导出')
        source = params.get('pcd') or (str(self.store.path(identity)/'map.pcd') if identity else '')
        if not source or not params.get('output'):
            raise ValueError('请指定完整 PCD 和新的导出目录')
        def progress(message):
            self.navigation_progress = message
            self.log('navigation', message)
            self.emit('status', self.status())
        try:
            result = export_navigation(source, params['output'], NavigationOptions(**params.get('options', {})),
                                       params.get('robot_urdf') or None, params.get('joint_positions'),
                                       params.get('base_frame', 'base_footprint'), params.get('lidar_frame', 'mid360_imu'),
                                       progress=progress, cancelled=lambda: self.shutdown_requested or self.closed)
            if identity:
                item = self.store.load(identity)
                exports = item.get('navigation_exports', []) + [{'path': result['output'],
                    'created_at': result['created_at'], 'source': result['input'], 'statistics': result['statistics'],
                    'compatibility_profile': result['compatibility_profile'], 'navigation_branch': result['navigation_branch']}]
                self.store.save(identity, navigation_exports=exports)
                self.emit('project', self.project_info(identity))
            self.emit('navigation.exported', result)
        finally:
            self.navigation_progress = ''

    def _process_pcd(self, params):
        from .cloud_processing import ProcessingOptions, ProcessingCancelled, process_cloud
        identity = params.get('id')
        if identity and self.store.load(identity)['status'] not in {'completed', 'interrupted'}:
            raise ValueError('请先结束并保存扫描项目，或直接处理外部 PCD')
        source = params.get('pcd') or (str(self.store.path(identity)/'map.pcd') if identity else '')
        if not source or not params.get('output'):
            raise ValueError('请指定完整 PCD 和新的处理结果目录')
        def progress(message):
            self.processing_progress = message
            self.log('processing', message)
            self.emit('status', self.status())
        try:
            result = process_cloud(source, params['output'], ProcessingOptions(**params.get('options', {})),
                                   progress, lambda: self.processing_cancel.is_set() or self.shutdown_requested or self.closed)
            if identity:
                item = self.store.load(identity)
                entries = item.get('processing_results', [])+[{'path': result['output'],
                          'created_at': result['created_at'], 'source': result['input'],
                          'statistics': result['statistics'], 'ground_aligned': bool(result['ground_plane'])}]
                self.store.save(identity, processing_results=entries)
                self.emit('project', self.project_info(identity))
            self._open_pcd(result['pcd'])
            self.emit('pcd.processed', result)
        except ProcessingCancelled as error:
            self.log('processing', str(error))
            self.emit('pcd.processing_cancelled', {'message': str(error)})
        finally:
            self.processing_progress = ''

    def _start_driver(self):
        if not self.bridge:
            raise RuntimeError(self.ros_error or 'ROS 2 接口未就绪')
        if self.driver_alive():
            return
        self.last_lidar = self.last_imu = 0.0
        if self.demo:
            self.bridge.driver_running = True
        else:
            command = ['ros2', 'launch', 'mid360_agras_driver', 'msg_MID360_launch.py',
                       'lidar_ip:=' + self.config['lidar_ip'], 'host_ip:=' + self.config['host_ip'],
                       'configure_dest:=' + str(self.config['configure_dest']).lower(),
                       'lidar_topic:=' + self.config['lidar_topic'], 'imu_topic:=' + self.config['imu_topic']]
            self.driver = self.process_factory('radar', command, self.log_directory / 'radar.log', self.log).start()
        self.error = ''
        if self.state == 'error':
            self.state = 'viewing' if self.selected_id else 'idle'
        self.log('radar', '驱动已启动，等待点云和 IMU 数据')

    def _stop_driver(self):
        if self.demo and self.bridge:
            self.bridge.driver_running = False
        if self.driver:
            self.driver.stop()
            self.driver = None
        self.last_lidar = self.last_imu = 0.0

    def _start_scan(self):
        if not self.selected_id:
            raise ValueError('请先新建项目')
        item = self.store.load(self.selected_id)
        if item['status'] != 'draft':
            raise ValueError('该项目已经结束，请新建项目后重新开始扫描')
        if not self.connected():
            raise ValueError('雷达点云或 IMU 未连接，请检查设备或重启驱动')
        if self._free_bytes() < int(self.config['minimum_free_bytes']):
            raise ValueError('剩余磁盘空间不足，无法开始采集')
        self._close_player()
        self.abort.clear()
        self.pending_fault = ''
        self.active_id = self.selected_id
        self.last_cloud = self.last_odom = 0.0
        self._reset_view()
        self.state, self.error = 'starting', ''
        path = self.store.path(self.active_id)
        try:
            self.store.save(self.active_id, status='starting', started_at=utc_now())
            atomic_json(path / 'config/scanner.json', self.config)
            self.capture = CaptureSink(path, int(self.config['capture_queue_bytes']), self.fault)
            if self.demo:
                (path / 'raw_demo.txt').write_text('DEMO: synthetic data, not a ROS bag.\n', encoding='utf-8')
                self.bridge.mapping_enabled = True
            else:
                self.bridge.ensure_exclusive_mapping()
                base = Path(self.config['pointlio_config']) if self.config['pointlio_config'] else self.bridge.default_pointlio_config()
                if not base.is_file():
                    raise ValueError('找不到 Point-LIO 配置文件：' + str(base))
                shutil.copyfile(base, path / 'config/pointlio.yaml')
                override = {'laserMapping': {'ros__parameters': {
                    'common/lid_topic': self.config['lidar_topic'],
                    'common/imu_topic': self.config['imu_topic'],
                    'publish/scan_publish_en': True, 'publish/path_en': True,
                    'pcd_save/pcd_save_en': True, 'pcd_save/interval': int(self.config['pcd_interval']),
                    'pcd_save/directory': str(path / 'pointlio'),
                    'runtime_log_directory': str(path / 'logs/pointlio'), 'use_sim_time': False,
                }}}
                atomic_json(path / 'config/pointlio.override.yaml', override)
                topics = [self.config[key] for key in ['lidar_topic', 'imu_topic', 'cloud_topic', 'odom_topic']]
                topics += ['/tf', '/tf_static', '/path']
                command = ['ros2', 'bag', 'record', '--storage', self.config['bag_storage'],
                           '--output', str(path / 'raw')] + list(dict.fromkeys(topics))
                self.recorder = self.process_factory('recorder', command, path / 'logs/recorder.log', self.log).start()
                extension = '.mcap' if self.config['bag_storage'] == 'mcap' else '.db3'
                deadline = time.monotonic() + float(self.config['recorder_start_timeout'])
                while not list((path / 'raw').glob('*' + extension)):
                    if self.abort.wait(0.1):
                        self._finalize_scan(self.pending_fault)
                        return
                    if not self.recorder.alive() or time.monotonic() > deadline:
                        raise RuntimeError(process_failure(self.recorder, '录包未能启动'))
                command = ['ros2', 'run', 'point_lio', 'pointlio_mapping', '--ros-args',
                           '--params-file', str(path / 'config/pointlio.yaml'),
                           '--params-file', str(path / 'config/pointlio.override.yaml'),
                           '-r', '/cloud_registered:=' + self.config['cloud_topic'],
                           '-r', '/aft_mapped_to_init:=' + self.config['odom_topic']]
                self.mapper = self.process_factory('pointlio', command, path / 'logs/pointlio.log', self.log).start()
            self.state = 'initializing'
            deadline = time.monotonic() + float(self.config['initialization_timeout'])
            self.emit('status', self.status())
            while not (self.last_cloud and self.last_odom):
                if self.abort.wait(0.1):
                    self._finalize_scan(self.pending_fault)
                    return
                if not self.connected():
                    raise RuntimeError('初始化期间雷达或 IMU 连接中断')
                if not self.demo and not self.mapper.alive():
                    raise RuntimeError(process_failure(self.mapper, 'Point-LIO 提前退出'))
                if not self.demo and not self.recorder.alive():
                    raise RuntimeError(process_failure(self.recorder, '录包进程提前退出'))
                if time.monotonic() > deadline:
                    raise TimeoutError('Point-LIO 初始化超时，已保存原始数据；检查配置并新建项目重试')
            self.state = 'scanning'
            self.store.save(self.active_id, status='recording')
            self.emit('project', self.project_info(self.active_id))
            self.log('application', '建图已开始')
        except Exception as error:
            self._finalize_scan(str(error))

    def _finalize_scan(self, reason):
        if not self.active_id:
            return
        identity = self.active_id
        path = self.store.path(identity)
        self.state = 'finalizing'
        errors = [reason] if reason else []
        try:
            self.store.save(identity, status='finalizing')
        except OSError as error:
            errors.append('更新项目状态失败：' + str(error))
        self.emit('status', self.status())
        if self.demo and self.bridge:
            self.bridge.mapping_enabled = False
        if not self.demo and self.mapper and self.mapper.alive():
            try:
                self.bridge.save_native_map(timeout=10.0)
            except Exception as error:
                self.log('pointlio', '保存服务未完成，将等待退出保存：' + str(error))
        for process in [self.mapper, self.recorder]:
            if process:
                try:
                    process.stop()
                    if process.forced:
                        errors.append(process.name + ' 未正常退出，原始录包可能需要 reindex')
                    elif getattr(process, 'exit_code', None) not in (None, 0, 130):
                        errors.append(process.name + ' 异常退出，退出码 ' + str(process.exit_code))
                except Exception as error:
                    errors.append(str(error))
        self.mapper = self.recorder = None
        capture, self.capture = self.capture, None
        summary = {}
        if capture:
            try:
                summary = capture.close()
                if summary.get('capture_error'):
                    errors.append(summary['capture_error'])
            except Exception as error:
                errors.append('保存点云归档失败：' + str(error))
                summary = {'duration': capture.duration, 'point_count': capture.point_count,
                           'frame_count': capture.frame_count, 'odometry_count': capture.odom_count}
        if self.demo and (path / 'map.pcd').exists():
            try:
                shutil.copyfile(path / 'map.pcd', path / 'pointlio/scans.pcd')
            except OSError as error:
                errors.append('演示 PCD 保存失败：' + str(error))
        native = [str(p.relative_to(path)) for p in sorted((path / 'pointlio').glob('*.pcd'))]
        if not self.demo and not native and summary.get('point_count', 0):
            errors.append('Point-LIO 原生 PCD 未生成；已保留输出点云生成的 map.pcd 和录包')
        if not self.demo and (path / 'raw').exists() and not (path / 'raw/metadata.yaml').exists():
            errors.append('录包缺少 metadata.yaml，请先恢复后使用 ros2 bag 工具')
        error_text = '；'.join(dict.fromkeys(errors))
        try:
            self.store.save(identity, status='interrupted' if errors else 'completed',
                            error=error_text, ended_at=utc_now(), **summary,
                            artifacts={'map': 'map.pcd', 'bag': None if self.demo else 'raw',
                                       'native_pcd': native, 'trajectory': 'trajectory.tum',
                                       'odometry': 'odometry.csv', 'capture': 'capture'})
        except OSError as error:
            errors.append('项目清单未能写入，请保留目录并在恢复存储后重新打开软件：' + str(error))
            error_text = '；'.join(dict.fromkeys(errors))
        self.active_id = None
        self.state = 'error' if errors else 'viewing'
        self.error = error_text
        self.abort.clear()
        self.pending_fault = ''
        self.emit('project', self.project_info(identity))
        if errors:
            self.emit('error', {'message': error_text + '\n当前项目已结束，请处理故障后新建项目扫描。'})
        self.log('application', '项目已保存：' + str(path))

    def fault(self, message):
        with self.lock:
            if not self.active_id or self.state == 'finalizing':
                return
            self.pending_fault = str(message)
            self.abort.set()
            if self.operation:
                return
            self._submit('fault_save', lambda: self._finalize_scan(str(message)))

    def sensor(self, kind):
        now = time.monotonic()
        if kind == 'lidar':
            self.last_lidar, self.lidar_count = now, self.lidar_count + 1
        else:
            self.last_imu, self.imu_count = now, self.imu_count + 1

    def cloud(self, binary, stamp_ns, frame):
        if not self.active_id or self.state not in {'initializing', 'scanning', 'finalizing'}:
            return
        if frame != self.config['map_frame']:
            self.fault('点云坐标系不匹配：期望 ' + self.config['map_frame'] + '，实际 ' + frame)
            return
        self.last_cloud = time.monotonic()
        capture = self.capture
        if capture:
            capture.cloud(binary, stamp_ns)
        self.live_preview.submit(self.preview, binary)

    def odometry(self, pose, stamp_ns, frame):
        if not self.active_id or self.state not in {'initializing', 'scanning', 'finalizing'}:
            return
        if frame != self.config['map_frame']:
            self.fault('里程计坐标系与地图坐标系不匹配')
            return
        self.last_odom = time.monotonic()
        capture = self.capture
        if capture:
            capture.odometry(pose, stamp_ns)
        self._pose(pose)

    def _pose(self, pose):
        with self.lock:
            if self.pose == list(pose):
                return
            self.pose = list(pose)
            self.trajectory.append(list(pose[:3]))
            self.pose_changed = True

    def _reset_view(self):
        self.preview.clear()
        self.last_view_binary = b''
        self.pcd_path = ''
        self.pose = None
        self.pose_changed = False
        self.trajectory.clear()
        self.emit('view.reset', {})

    def _cloud_event(self, binary=None):
        if binary is None:
            binary = self.live_preview.snapshot(self.preview) if self.active_id else self.preview.snapshot()
        if self.active_id and binary is self.last_view_binary:
            return  # Do not report retransmission of an unchanged worker result as a new map.
        self.last_view_binary = binary
        if self.control_mode == 'mobile' and self.binary_emit:
            self.binary_emit(binary, self.config['map_frame'])
        else:
            self.emit('cloud', {'count': len(binary) // 16, 'xyzi': base64.b64encode(binary).decode('ascii'),
                                'frame_id': self.config['map_frame']})

    def view_snapshot(self):
        if self.active_id:
            return self.live_preview.snapshot(self.preview)
        if self.player:
            return self.preview.snapshot()
        return self.last_view_binary

    def _list_files(self, filename=None):
        path = Path(filename or self.store.root).expanduser().resolve()
        roots = [Path.home().resolve(), self.store.root]
        def permitted(value):
            return any(value == root or root in value.parents for root in roots)
        if not permitted(path) or not path.is_dir():
            raise ValueError('请选择用户主目录或项目目录中的文件夹')
        items = []
        for item in sorted(path.iterdir(), key=lambda p: (not p.is_dir(), p.name.lower())):
            if item.name.startswith('.') or not permitted(item.resolve()): continue
            if item.is_dir() or (item.is_file() and item.suffix.lower() == '.pcd'):
                items.append({'name': item.name, 'path': str(item.resolve()),
                              'directory': item.is_dir()})
            if len(items) >= 300: break
        return {'path': str(path), 'parent': str(path.parent) if permitted(path.parent) else None,
                'entries': items, 'limit': 300}

    def _open_pcd(self, filename):
        path = Path(filename).expanduser().resolve()
        if path.suffix.lower() != '.pcd':
            raise ValueError('请选择 PCD 文件')
        binary, count = read_pcd(path, int(self.config['preview_max_points']))
        self._reset_view()
        self.state = 'viewing'
        self.pcd_path = str(path)
        self._cloud_event(binary)
        self.emit('pcd.loaded', {'path': str(path), 'total_points': count, 'preview_points': len(binary) // 16})

    def _open_replay(self, identity):
        self._close_player()
        item = self.store.load(identity)
        if item['status'] in ProjectStore.ACTIVE or item['status'] == 'draft':
            raise ValueError('该项目尚未完成保存')
        self.selected_id, self.state = identity, 'replaying'
        self.player = ReplayPlayer(self.store.path(identity), self.preview.add, self._pose,
                                   self._reset_view, lambda value: self.emit('replay', value),
                                   lambda error: self.emit('error', {'message': error}))
        self.emit('project', self.project_info(identity))
        self.emit('replay', self.player.state())

    def _close_player(self):
        player, self.player = self.player, None
        if player:
            player.close()
            self.state = 'viewing'

    def _export(self, identity, destination):
        item = self.store.load(identity)
        if item['status'] in ProjectStore.ACTIVE:
            raise ValueError('请先保存项目')
        source = self.store.path(identity)
        destination = Path(destination).expanduser().resolve()
        if destination == source or source in destination.parents:
            raise ValueError('导出位置不能位于当前项目内部')
        destination.mkdir(parents=True, exist_ok=True)
        target = destination / identity
        if target.exists():
            raise ValueError('导出目标已存在，请选择其他目录')
        shutil.copytree(source, target)
        self.emit('exported', {'path': str(target)})

    def tick(self):
        now = time.monotonic()
        # A writer fault can arrive just as initialization finishes. A busy
        # task records it; the next tick must still perform the final save.
        if self.active_id and self.pending_fault and not self.operation:
            self.fault(self.pending_fault)
        elapsed, lidar, imu = self.rate_reference
        if now - elapsed >= 1:
            self.rates = {'lidar_hz': (self.lidar_count - lidar) / (now - elapsed),
                          'imu_hz': (self.imu_count - imu) / (now - elapsed)}
            self.rate_reference = (now, self.lidar_count, self.imu_count)
        if self.state == 'scanning':
            failed = next((process for process in [self.mapper, self.recorder]
                           if process and not process.alive() and not process.requested_stop), None)
            if not self.connected():
                self.fault('雷达点云或 IMU 数据中断')
            elif not self.demo and failed:
                label = '录包进程' if failed is self.recorder else 'Point-LIO 建图进程'
                self.fault(process_failure(failed, label + '异常退出'))
            elif now - min(self.last_cloud, self.last_odom) > float(self.config['disconnect_timeout']) * 2:
                self.fault('Point-LIO 输出中断')
        if self.active_id and now - self.last_disk_check >= 2:
            self.last_disk_check = now
            if self._free_bytes() < int(self.config['minimum_free_bytes']):
                self.fault('磁盘剩余空间不足，已停止采集以保存已有数据')
        if (self.state in self.ACTIVE or self.player) and now - self.last_preview >= 0.25:
            self.last_preview = now
            self._cloud_event()
        if self.pose_changed and self.pose is not None and now - self.last_pose_emit >= 0.05:
            with self.lock:
                pose = list(self.pose)
                self.pose_changed = False
            self.last_pose_emit = now
            self.emit('pose', {'pose': pose})
        if now - self.last_status >= 0.5:
            self.last_status = now
            self.emit('status', self.status())

    def close(self):
        self.closed = True
        self.abort.set()
        deadline = time.monotonic() + 65
        while self.operation and time.monotonic() < deadline:
            time.sleep(0.1)
        if self.active_id:
            self._finalize_scan('应用正在退出，已保存现有数据')
        self._close_player()
        self._stop_driver()
        if self.bridge:
            self.bridge.close()
        self.live_preview.close()
        self.store_lock.close()
