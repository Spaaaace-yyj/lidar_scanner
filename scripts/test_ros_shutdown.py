#!/usr/bin/env python3
"""Humble integration: external context shutdown and backend SIGINT stay clean."""
import argparse
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time


def check_external_context():
    from scanner_backend.config import load_config
    from scanner_backend.manager import ScannerManager
    from scanner_backend.ros_bridge import RosBridge

    with tempfile.TemporaryDirectory(prefix='scanner-context-shutdown-') as directory:
        manager = ScannerManager(load_config(project_root=directory))
        errors = []
        original_hook = threading.excepthook
        def record(args):
            errors.append(args.exc_value)
            original_hook(args)
        threading.excepthook = record
        try:
            bridge = RosBridge(manager)
            manager.attach_bridge(bridge)
            bridge.rclpy.shutdown()
            bridge.thread.join(timeout=5)
            assert not bridge.thread.is_alive(), 'ROS observer did not exit'
            assert not errors, repr(errors)
        finally:
            manager.close()
            threading.excepthook = original_hook
    print('External ROS context shutdown: observer exited cleanly', flush=True)


def check_backend_sigint():
    with tempfile.TemporaryDirectory(prefix='scanner-sigint-') as directory:
        root = Path(directory)
        logfile = root / 'backend.log'
        with logfile.open('w') as stream:
            process = subprocess.Popen([
                sys.executable, '-u', __file__, '--backend-worker',
                '--config', str(root / 'settings.json'),
                '--socket', str(root / 'control.sock'),
                '--project-root', str(root / 'projects'),
            ], stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                deadline = time.monotonic() + 20
                while 'Lidar Scanner backend ready:' not in logfile.read_text():
                    if process.poll() is not None or time.monotonic() > deadline:
                        raise AssertionError('Backend did not become ready:\n' + logfile.read_text())
                    time.sleep(.05)
                assert 'ROS 2 接口不可用' not in logfile.read_text(), logfile.read_text()
                process.send_signal(signal.SIGINT)
                assert process.wait(timeout=15) == 0, logfile.read_text()
            finally:
                if process.poll() is None:
                    process.terminate()
                    try: process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill(); process.wait(timeout=5)
        output = logfile.read_text()
        assert 'Traceback' not in output, output
        assert 'Exception in thread' not in output, output
        assert 'ExternalShutdownException' not in output, output
        assert 'ROS context active before project cleanup' in output, output
    print('Backend SIGINT: exit code 0 and no observer traceback', flush=True)


def run_backend_worker():
    from scanner_backend.app import main
    from scanner_backend.manager import ScannerManager
    original_close = ScannerManager.close
    def checked_close(manager):
        try:
            assert manager.bridge is not None and manager.bridge.rclpy.ok(), 'ROS shut down before project cleanup'
            print('ROS context active before project cleanup', flush=True)
        finally:
            original_close(manager)
    ScannerManager.close = checked_close
    main()


if __name__ == '__main__':
    if '--backend-worker' in sys.argv:
        sys.argv.remove('--backend-worker')
        run_backend_worker()
        raise SystemExit(0)
    parser = argparse.ArgumentParser()
    parser.add_argument('--external-context', action='store_true')
    args = parser.parse_args()
    if args.external_context:
        check_external_context()
    else:
        result = subprocess.run([sys.executable, __file__, '--external-context'],
                                text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=25)
        print(result.stdout, end='')
        assert result.returncode == 0, 'External context shutdown test failed'
        assert 'Traceback' not in result.stdout, result.stdout
        check_backend_sigint()
