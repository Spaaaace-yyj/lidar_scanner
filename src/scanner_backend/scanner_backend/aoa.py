"""AOA host + shared scanner RPC session. USB disconnect never stops mapping."""
from collections import OrderedDict
import importlib
import json
import secrets
import sys
import threading
import time

from . import usb_protocol as wire

MANUFACTURER = 'Spaaaace'
MODEL = 'LidarScanner'
PRODUCT_IDS = (0x2D00, 0x2D01)
METHODS = {
    'status', 'settings.get', 'settings.update', 'projects.list', 'project.info',
    'project.create', 'project.open', 'project.rename', 'project.trash', 'project.export',
    'driver.start', 'driver.stop', 'driver.restart', 'scan.start', 'scan.stop',
    'replay.open', 'replay.play', 'replay.pause', 'replay.seek', 'replay.speed', 'replay.close',
    'pcd.open', 'files.list', 'shutdown', 'demo.disconnect',
}


def check_usb_dependencies():
    """Validate the phone transport before opening projects or starting ROS."""
    install = 'sudo apt install -y python3-usb libusb-1.0-0'
    try:
        importlib.import_module('usb.core')
        backend = importlib.import_module('usb.backend.libusb1')
    except ImportError as error:
        raise RuntimeError('手机模式缺少系统 Python USB 依赖（' + sys.executable + '）：' +
                           str(error) + '。请执行：' + install) from error
    if backend.get_backend() is None:
        raise RuntimeError('手机模式无法加载 libusb-1.0 后端。请执行：' + install)


class MobileSession:
    def __init__(self, manager, emit_disconnect=None):
        self.manager = manager
        self.session = secrets.randbelow(0xFFFFFFFE) + 1
        self.outbox = wire.Outbox()
        self.ready = False
        self.closed = False
        self.last_received = time.monotonic()
        self.maximum = 80000
        self.responses = OrderedDict()
        self.emit_disconnect = emit_disconnect or (lambda: None)
        self.send_event('hello', {'protocol': wire.VERSION, 'session': self.session,
                                'mode': 'mobile', 'host_version': '0.2.0',
                                'max_points': wire.MAX_POINTS, 'device_target': 'Xiaomi 14'})

    def send(self, value):
        if self.closed: return
        try:
            self.outbox.control(value, self.session)
        except OverflowError:
            self.close()

    def send_event(self, event, data):
        if event == 'view.reset': self.outbox.reset_preview()
        self.send({'event': event, 'data': data})

    def receive(self, kind, session, payload):
        if self.closed or kind != wire.JSON:
            return
        if session == 0:
            try:
                request = json.loads(payload)
                if request.get('method') != 'session.hello': return
            except (ValueError, AttributeError): return
            self.session = secrets.randbelow(0xFFFFFFFE) + 1
            self.ready = False
            self.responses.clear()
            self.outbox.clear()
            self.last_received = time.monotonic()
            self.send_event('hello', {'protocol': wire.VERSION, 'session': self.session,
                                     'mode': 'mobile', 'max_points': wire.MAX_POINTS})
            return
        if session != self.session: return
        self.last_received = time.monotonic()
        identity = None
        try:
            request = json.loads(payload, parse_constant=lambda _: (_ for _ in ()).throw(ValueError('非有限数值')))
            if not isinstance(request, dict): raise ValueError('请求必须是对象')
            identity = request.get('id')
            if type(identity) is not int or not 0 < identity < 2 ** 31:
                raise ValueError('请求 ID 无效')
            method, params = request.get('method'), request.get('params', {})
            if not isinstance(method, str) or not isinstance(params, dict):
                raise ValueError('请求格式无效')
            fingerprint = json.dumps([method, params], sort_keys=True, ensure_ascii=False)
            cached = self.responses.get(identity)
            if cached:
                if cached[0] != fingerprint: raise ValueError('重复请求 ID 的内容不一致')
                self.send(cached[1]); return
            if method == 'session.open':
                if params.get('protocol') != wire.VERSION: raise ValueError('手机与电脑协议版本不兼容')
                self.maximum = min(wire.MAX_POINTS, max(5000, int(params.get('max_points', 80000))))
                self.ready = True
                result = {'protocol': wire.VERSION, 'session': self.session}
            elif not self.ready:
                raise ValueError('请先建立手机会话')
            elif method == 'ping':
                result = {'time_ns': time.time_ns()}
            elif method == 'view.sync':
                result = self.manager.status()
            elif method in METHODS:
                result = self.manager.dispatch(method, params)
            else:
                raise ValueError('不支持的手机指令：' + method)
            response = {'id': identity, 'ok': True, 'result': result}
            self.responses[identity] = (fingerprint, response)
            while len(self.responses) > 256: self.responses.popitem(last=False)
            self.send(response)
            if method == 'session.open':
                self.send_event('session.ready', {'session': self.session})
                self.synchronize()
            elif method == 'view.sync':
                self.synchronize()
            elif method in {'project.create', 'project.open', 'project.rename', 'project.trash', 'settings.update'}:
                self.send_state()
        except Exception as error:
            self.send({'id': identity, 'ok': False, 'error': {'code': 'operation_failed', 'message': str(error)}})

    def send_state(self):
        self.send_event('status', self.manager.status())
        self.send_event('projects', self.manager.store.list())
        if self.manager.selected_id:
            self.send_event('project', self.manager.project_info(self.manager.selected_id))
        self.send_event('settings', dict(self.manager.config))
        if self.manager.player:
            self.send_event('replay', self.manager.player.state())

    def synchronize(self):
        self.send_event('view.reset', {})
        self.send_state()
        if self.manager.pose: self.send_event('pose', {'pose': self.manager.pose})
        trajectory = list(self.manager.trajectory)
        if trajectory:
            step = max(1, (len(trajectory) + 1999) // 2000)
            self.send_event('trajectory', {'points': trajectory[::step]})
        self.preview(self.manager.view_snapshot(), self.manager.config['map_frame'])

    def event(self, event, data):
        if self.ready: self.send_event(event, data)

    def preview(self, binary, frame_id):
        if self.ready and not self.closed:
            self.outbox.preview(binary, frame_id)

    def close(self):
        if self.closed: return
        self.closed = True
        self.ready = False
        self.emit_disconnect()


class PyUsbHost:
    """Only probes Xiaomi VID before AOA; never claims the optional ADB interface."""
    def __init__(self, vendors=(0x2717,)):
        import usb.core
        import usb.util
        self.usb, self.util = usb.core, usb.util
        self.vendors = set(vendors)
        self.device = self.interface = self.input = self.output = None
        self.packet = 512

    def connect(self):
        for device in self.usb.find(find_all=True):
            if device.idVendor == 0x18D1 and device.idProduct in PRODUCT_IDS:
                try:
                    configuration = device.get_active_configuration()
                except self.usb.USBError:
                    device.set_configuration()
                    configuration = device.get_active_configuration()
                for interface in configuration:
                    if interface.bInterfaceNumber != 0: continue
                    endpoints = [ep for ep in interface if self.util.endpoint_type(ep.bmAttributes) == self.util.ENDPOINT_TYPE_BULK]
                    incoming = next((ep for ep in endpoints if self.util.endpoint_direction(ep.bEndpointAddress) == self.util.ENDPOINT_IN), None)
                    outgoing = next((ep for ep in endpoints if self.util.endpoint_direction(ep.bEndpointAddress) == self.util.ENDPOINT_OUT), None)
                    if incoming is None or outgoing is None: continue
                    self.device = device
                    self.interface = interface.bInterfaceNumber
                    try: device.set_auto_detach_kernel_driver(True)
                    except (NotImplementedError, self.usb.USBError): pass
                    self.util.claim_interface(device, self.interface)
                    self.input, self.output = incoming.bEndpointAddress, outgoing.bEndpointAddress
                    self.packet = outgoing.wMaxPacketSize
                    return True
            if device.idVendor in self.vendors:
                try:
                    version = bytes(device.ctrl_transfer(0xC0, 51, 0, 0, 2, timeout=500))
                    if len(version) != 2 or int.from_bytes(version, 'little') == 0: continue
                    values = [MANUFACTURER, MODEL, 'Handheld LiDAR scanner', '1.0',
                              'https://github.com/Spaaaace-yyj/lidar_scanner_mobile', 'LidarScanner-USB']
                    for index, value in enumerate(values):
                        device.ctrl_transfer(0x40, 52, 0, index, value.encode() + b'\0', timeout=500)
                    device.ctrl_transfer(0x40, 53, 0, 0, None, timeout=500)
                finally:
                    self.util.dispose_resources(device)
                return False  # Device re-enumerates as Google VID, poll again.
        return False

    def read(self):
        try:
            return bytes(self.device.read(self.input, 16384, timeout=200))
        except self.usb.USBTimeoutError:
            return b''

    def write(self, data):
        offset = 0
        while offset < len(data):
            sent = self.device.write(self.output, data[offset:], timeout=1000)
            if sent <= 0: raise OSError('USB 写入未完成')
            offset += sent
        if len(data) % self.packet == 0:
            self.device.write(self.output, b'', timeout=1000)

    def close(self):
        if self.device is not None:
            try:
                if self.interface is not None: self.util.release_interface(self.device, self.interface)
            except self.usb.USBError: pass
            self.util.dispose_resources(self.device)
        self.device = self.interface = None


class AoaServer:
    def __init__(self, manager, loop, host_factory=PyUsbHost):
        self.manager, self.loop = manager, loop
        self.host_factory = host_factory
        self.stopped = threading.Event()
        self.request_slots = threading.BoundedSemaphore(64)
        self.current = None
        self.state = {'state': 'waiting', 'connected': False, 'message': '等待小米 14 USB AOA 连接'}
        self.thread = threading.Thread(target=self._run, name='aoa-usb-host', daemon=True)

    def start(self):
        self.thread.start()

    def event(self, event, data):
        session = self.current
        if session: session.event(event, data)

    def preview(self, binary, frame_id):
        session = self.current
        if session: session.preview(binary, frame_id)

    def _run(self):
        previous_error = ''
        while not self.stopped.is_set():
            host = None
            try:
                host = self.host_factory()
                if not host.connect():
                    host.close(); self.stopped.wait(0.8); continue
                session = MobileSession(self.manager)
                self.current = session
                self.state = {'state': 'handshaking', 'connected': False, 'message': 'USB 已连接，等待手机授权及 App 会话'}
                decoder = wire.Decoder()
                writer = threading.Thread(target=self._write, args=(host, session), name='aoa-writer', daemon=True)
                writer.start()
                while not self.stopped.is_set() and not session.closed:
                    data = host.read()
                    for kind, sid, seq, payload in decoder.feed(data):
                        if not self.request_slots.acquire(blocking=False):
                            raise OverflowError('手机请求积压，请重连后查看电脑状态')
                        def receive(s=session, k=kind, identity=sid, data=payload):
                            try: s.receive(k, identity, data)
                            finally: self.request_slots.release()
                        self.loop.call_soon_threadsafe(receive)
                    if session.ready:
                        self.state = {'state': 'connected', 'connected': True, 'message': '小米 14 已连接',
                                      'preview_max_points': session.maximum, 'dropped_previews': session.outbox.dropped}
                    if time.monotonic() - session.last_received > 8:
                        break
                session.close(); writer.join(timeout=2)
            except Exception as error:
                message = str(error)
                self.state = {'state': 'error', 'connected': False, 'message': message}
                if message != previous_error:
                    print('[USB AOA] ' + message + '；请检查 udev 权限、数据线和手机授权。', file=sys.stderr, flush=True)
                    self.loop.call_soon_threadsafe(self.manager.log, 'USB AOA', message + '；请检查 udev 权限、数据线和手机授权。')
                    previous_error = message
                self.stopped.wait(1)
            finally:
                if self.current: self.current.close()
                self.current = None
                if host: host.close()
                if self.state['state'] != 'error':
                    self.state = {'state': 'waiting', 'connected': False, 'message': '等待手机连接，电脑采集继续运行'}

    def _write(self, host, session):
        chunks = None
        sequence = 0
        heartbeat = 0.0
        try:
            while not self.stopped.is_set() and not session.closed:
                envelope = session.outbox.take_envelope()
                if envelope is not None:
                    sid, control = envelope
                    if control.get('event') in {'view.reset', 'hello'}: chunks = None
                    host.write(wire.json_frame(control, sid)); continue
                if time.monotonic() - heartbeat > 1:
                    host.write(wire.json_frame({'event': 'heartbeat', 'data': {}}, session.session))
                    heartbeat = time.monotonic(); continue
                if chunks is None:
                    cloud = session.outbox.take_cloud()
                    if cloud:
                        sequence = (sequence + 1) & 0xFFFFFFFF
                        chunks = iter(wire.cloud_frames(*cloud, session.session, sequence, session.maximum))
                if chunks is not None:
                    try: host.write(next(chunks))
                    except StopIteration: chunks = None
                else:
                    self.stopped.wait(0.01)
        except Exception as error:
            print('[USB AOA] USB 写入中断：' + str(error), file=sys.stderr, flush=True)
            self.loop.call_soon_threadsafe(self.manager.log, 'USB AOA', 'USB 写入中断：' + str(error))
            session.close()

    def close(self):
        self.stopped.set()
        if self.current: self.current.close()
        self.thread.join(timeout=4)
