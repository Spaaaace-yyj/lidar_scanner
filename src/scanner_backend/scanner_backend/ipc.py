"""Private Unix-socket JSON-RPC-like transport; each line is one complete UTF-8 message."""
import asyncio
import fcntl
import json
import os
from pathlib import Path


def default_socket(demo=False):
    runtime = Path(os.environ.get('XDG_RUNTIME_DIR', f'/tmp/lidar-scanner-{os.getuid()}'))
    runtime.mkdir(mode=0o700, parents=True, exist_ok=True)
    return runtime / ('lidar-scanner-demo.sock' if demo else 'lidar-scanner.sock')


class IpcServer:
    def __init__(self, manager, path):
        self.manager = manager
        self.path = Path(path)
        self.loop = None
        self.server = None
        self.clients = {}
        self.lockfile = None
        self.listeners = []

    @staticmethod
    def acquire_lock(path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        lockfile = path.with_suffix('.lock').open('a')
        try:
            fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            lockfile.close()
            raise RuntimeError('扫描管理服务已在运行，请连接已有服务')
        return lockfile

    async def start(self):
        self.loop = asyncio.get_running_loop()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.lockfile is None:
            self.lockfile = self.acquire_lock(self.path)
        self.path.unlink(missing_ok=True)
        try:
            self.server = await asyncio.start_unix_server(self._client, str(self.path), limit=1024 * 1024)
        except Exception:
            self.lockfile.close()
            raise
        os.chmod(self.path, 0o600)
        self.manager.emit = self.emit

    def emit(self, event, data):
        if self.loop and not self.loop.is_closed():
            self.loop.call_soon_threadsafe(self._broadcast, {'event': event, 'data': data})

    def _broadcast(self, message):
        for listener in self.listeners:
            listener(message['event'], message['data'])
        for writer, queue in list(self.clients.items()):
            try:
                queue.put_nowait(message)
            except asyncio.QueueFull:
                # A slow UI cannot block ROS callbacks or a recording operation.
                writer.close()

    async def _writer(self, writer, queue):
        try:
            while True:
                message = await queue.get()
                writer.write((json.dumps(message, ensure_ascii=False, allow_nan=False,
                                         separators=(',', ':')) + '\n').encode('utf-8'))
                await asyncio.wait_for(writer.drain(), timeout=3)
        except (OSError, asyncio.TimeoutError, asyncio.CancelledError, ConnectionError):
            writer.close()

    async def _client(self, reader, writer):
        if len(self.clients) >= 4:
            writer.close()
            return
        queue = asyncio.Queue(maxsize=16)
        self.clients[writer] = queue
        task = asyncio.create_task(self._writer(writer, queue))
        await queue.put({'event': 'status', 'data': self.manager.status()})
        try:
            while line := await reader.readline():
                identity = None
                try:
                    request = json.loads(line, parse_constant=lambda _: (_ for _ in ()).throw(ValueError('非有限 JSON 数值')))
                    identity = request.get('id')
                    if not isinstance(identity, (int, str)) or len(str(identity)) > 100:
                        raise ValueError('请求 ID 无效')
                    method, params = request.get('method'), request.get('params', {})
                    if not isinstance(method, str) or len(method) > 64 or not isinstance(params, dict):
                        raise ValueError('请求格式无效')
                    if self.manager.control_mode == 'mobile' and method != 'status':
                        raise ValueError('当前是手机控制模式，请先停止手机服务再启动 Qt 模式')
                    result = self.manager.dispatch(method, params)
                    response = {'id': identity, 'ok': True, 'result': result}
                except Exception as error:
                    response = {'id': identity, 'ok': False,
                                'error': {'code': 'operation_failed', 'message': str(error)}}
                await queue.put(response)
        except (OSError, ValueError, ConnectionError):
            pass
        finally:
            self.clients.pop(writer, None)
            task.cancel()
            writer.close()
            try:
                await writer.wait_closed()
            except (OSError, ConnectionError):
                pass

    async def close(self):
        if self.server:
            self.server.close()
            await self.server.wait_closed()
        for writer in list(self.clients):
            writer.close()
        if self.lockfile and not self.lockfile.closed:
            self.path.unlink(missing_ok=True)
            self.lockfile.close()
