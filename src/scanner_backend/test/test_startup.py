"""Phone dependency failures and expected ROS observer termination."""
import asyncio
import sys
import types
import unittest
from unittest.mock import Mock, patch

from scanner_backend.aoa import check_usb_dependencies
from scanner_backend.app import serve
from scanner_backend.ros_bridge import RosBridge


class UsbDependencyTests(unittest.TestCase):
    def test_missing_pyusb_names_system_python_and_install_command(self):
        with patch('scanner_backend.aoa.importlib.import_module',
                   side_effect=ModuleNotFoundError("No module named 'usb'")):
            with self.assertRaises(RuntimeError) as caught:
                check_usb_dependencies()
        message = str(caught.exception)
        self.assertIn(sys.executable, message)
        self.assertIn('sudo apt install -y python3-usb libusb-1.0-0', message)
        self.assertIn("No module named 'usb'", message)
        self.assertNotIn('udev', message)

    def test_missing_native_backend_has_separate_diagnostic(self):
        backend = Mock()
        backend.get_backend.return_value = None
        with patch('scanner_backend.aoa.importlib.import_module', return_value=backend):
            with self.assertRaisesRegex(RuntimeError, 'libusb-1.0 后端'):
                check_usb_dependencies()

    def test_success_checks_library_without_enumerating_devices(self):
        core, backend = Mock(), Mock()
        with patch('scanner_backend.aoa.importlib.import_module', side_effect=[core, backend]):
            check_usb_dependencies()
        backend.get_backend.assert_called_once_with()
        core.find.assert_not_called()

    def test_failed_preflight_does_not_open_projects_or_ros(self):
        args = types.SimpleNamespace(aoa=True)
        with patch('scanner_backend.aoa.check_usb_dependencies', side_effect=RuntimeError('missing USB')):
            with patch('scanner_backend.app.ScannerManager') as manager:
                with patch('scanner_backend.app.ModeLease') as lease:
                    with self.assertRaisesRegex(RuntimeError, 'missing USB'):
                        asyncio.run(serve(args))
                    manager.assert_not_called()
                    lease.assert_not_called()


class ObserverShutdownTests(unittest.TestCase):
    def setUp(self):
        self.external = type('ExternalShutdownException', (Exception,), {})
        self.shutdown = type('ShutdownException', (Exception,), {})
        self.executors = types.ModuleType('rclpy.executors')
        self.executors.ExternalShutdownException = self.external
        self.executors.ShutdownException = self.shutdown
        self.modules = patch.dict(sys.modules, {'rclpy': types.ModuleType('rclpy'),
                                               'rclpy.executors': self.executors})
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.bridge = RosBridge.__new__(RosBridge)
        self.bridge.executor = Mock()

    def test_context_shutdown_and_executor_shutdown_are_clean_exits(self):
        for exception in [self.external, self.shutdown]:
            with self.subTest(exception=exception.__name__):
                self.bridge.executor.spin.side_effect = exception()
                self.bridge._spin()

    def test_unexpected_observer_failure_is_not_hidden(self):
        self.bridge.executor.spin.side_effect = RuntimeError('unexpected callback error')
        with self.assertRaisesRegex(RuntimeError, 'unexpected callback error'):
            self.bridge._spin()


if __name__ == '__main__':
    unittest.main()
