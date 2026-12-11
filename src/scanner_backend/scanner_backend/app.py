import argparse
import asyncio
from pathlib import Path
import signal
import sys
import traceback

from .config import load_config
from .ipc import IpcServer, default_socket
from .manager import ScannerManager
from .control_mode import ModeLease


async def serve(args):
    if args.aoa:
        from .aoa import check_usb_dependencies
        check_usb_dependencies()
    config_path = Path(args.config).expanduser() if args.config else Path.home() / '.config/lidar_scanner/settings.json'
    config = load_config(config_path, args.project_root)
    socket_path = args.socket or default_socket(args.demo)
    mode = 'mobile' if args.aoa else 'qt'
    lease = ModeLease(str(default_socket(args.demo)) + '.mode.lock', mode)
    # Lock before project recovery: a second UI must never recover a live session.
    try:
        ownership = IpcServer.acquire_lock(socket_path)
    except RuntimeError as error:
        print(str(error), flush=True)
        lease.close()
        return
    manager = ScannerManager(config, demo=args.demo, config_path=config_path)
    manager.control_mode = mode
    server = IpcServer(manager, socket_path)
    server.lockfile = ownership
    await server.start()
    done = asyncio.Event()
    loop = asyncio.get_running_loop()
    mobile = None
    if args.aoa:
        from .aoa import AoaServer, PyUsbHost
        mobile = AoaServer(manager, loop, lambda: PyUsbHost(args.usb_vendor))
        manager.mobile_status = lambda: dict(mobile.state)
        manager.binary_emit = lambda data, frame: loop.call_soon_threadsafe(mobile.preview, data, frame)
        server.listeners.append(mobile.event)
        mobile.start()
    manager.shutdown_callback = lambda: loop.call_soon_threadsafe(done.set)
    for sig in [signal.SIGINT, signal.SIGTERM]:
        loop.add_signal_handler(sig, done.set)
    try:
        if args.demo:
            from .demo import DemoBridge
            manager.attach_bridge(DemoBridge(manager))
        else:
            try:
                from .ros_bridge import RosBridge
                manager.attach_bridge(RosBridge(manager))
            except Exception as error:
                detail = str(error)
                context = error.__cause__ or error.__context__
                if context:
                    detail += '；底层原因：' + str(context)
                traceback.print_exc()
                manager.ros_error = ('ROS 2 接口不可用（后台 Python ' + sys.version.split()[0] + '）：' +
                                     detail + '。离线工程和 PCD 查看仍可使用。')
                manager.log('application', manager.ros_error)
        print('Lidar Scanner backend ready: ' + str(server.path), flush=True)
        while not done.is_set():
            manager.tick()
            try:
                await asyncio.wait_for(done.wait(), timeout=0.05)
            except asyncio.TimeoutError:
                pass
    finally:
        if mobile: await asyncio.to_thread(mobile.close)
        await asyncio.to_thread(manager.close)
        await server.close()
        lease.close()


def main():
    parser = argparse.ArgumentParser(description='Lidar Scanner local control service')
    parser.add_argument('--demo', action='store_true', help='Explicit synthetic mode; no hardware or ROS bag')
    parser.add_argument('--socket', default='')
    parser.add_argument('--config', default='')
    parser.add_argument('--project-root', default='')
    parser.add_argument('--aoa', action='store_true', help='Exclusive phone control mode over USB AOA')
    parser.add_argument('--usb-vendor', action='append', type=lambda v: int(v, 0),
                        help='Override pre-AOA phone vendor IDs; defaults: Xiaomi 0x2717 and exact 18d1:4e11')
    args = parser.parse_args()
    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError) as error:
        print('扫描服务无法启动：' + str(error), file=sys.stderr, flush=True)
        raise SystemExit(2)


if __name__ == '__main__':
    main()
