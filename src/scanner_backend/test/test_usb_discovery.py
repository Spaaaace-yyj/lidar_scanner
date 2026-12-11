"""Regression for the Xiaomi 14 identity reported on the user's actual USB bus."""
import contextlib
import io
import sys
import types
import unittest
from unittest.mock import Mock, patch

from scanner_backend.aoa import AoaServer, PyUsbHost
import test_mobile


class UsbDiscoveryTests(unittest.TestCase):
    def host(self, devices, vendors=None):
        template = test_mobile.UsbHostTests().host(devices)
        package = types.ModuleType('usb')
        package.core, package.util = template.usb, template.util
        with patch.dict(sys.modules, {'usb': package, 'usb.core': package.core, 'usb.util': package.util}):
            return PyUsbHost(vendors)

    def phone(self, vendor=0x18d1, product=0x4e11):
        device = Mock(spec_set=['idVendor', 'idProduct', 'ctrl_transfer'])
        device.idVendor, device.idProduct = vendor, product
        device.ctrl_transfer.return_value = b'\x02\x00'
        return device

    def accessory(self, active=False):
        class Interface(list):
            bInterfaceNumber = 0
        endpoints = Interface([types.SimpleNamespace(bmAttributes=2, bEndpointAddress=0x81, wMaxPacketSize=512),
                               types.SimpleNamespace(bmAttributes=2, bEndpointAddress=2, wMaxPacketSize=512)])
        device = Mock(spec_set=['idVendor', 'idProduct', 'get_active_configuration', 'set_configuration',
                                'is_kernel_driver_active', 'detach_kernel_driver', 'attach_kernel_driver'])
        device.idVendor, device.idProduct = 0x18d1, 0x2d01
        device.get_active_configuration.return_value = [endpoints]
        device.is_kernel_driver_active.return_value = active
        return device

    def test_reported_google_identity_is_switched_by_default(self):
        phone = self.phone()
        host = self.host([phone]); host.report = Mock()
        self.assertFalse(host.connect())
        calls = phone.ctrl_transfer.call_args_list
        self.assertEqual(calls[0].args, (0xc0, 51, 0, 0, 2))
        self.assertEqual(calls[-1].args, (0x40, 53, 0, 0, None))
        self.assertEqual(len(calls), 8)
        host.util.claim_interface.assert_not_called()
        host.util.dispose_resources.assert_called_once_with(phone)
        self.assertEqual([call.args[0] for call in host.report.call_args_list],
                         ['probing', 'switching', 'reenumerating'])

    def test_unrelated_google_device_is_not_probed_and_inventory_is_visible(self):
        other = self.phone(product=0x5026)
        host = self.host([other]); host.report = Mock()
        self.assertFalse(host.connect()); other.ctrl_transfer.assert_not_called()
        self.assertIn('18d1:5026', host.report.call_args.args[1])

    def test_explicit_vendor_override_is_respected(self):
        ignored, selected = self.phone(), self.phone(0x1234, 0x5678)
        host = self.host([ignored, selected], [0x1234])
        self.assertFalse(host.connect()); ignored.ctrl_transfer.assert_not_called()
        self.assertEqual(selected.ctrl_transfer.call_count, 8)

    def test_only_kernel_driver_on_accessory_interface_is_detached_and_restored(self):
        device = self.accessory(active=True); host = self.host([device])
        self.assertTrue(host.connect())
        device.is_kernel_driver_active.assert_called_once_with(0)
        device.detach_kernel_driver.assert_called_once_with(0)
        host.close(); host.close()
        host.util.release_interface.assert_called_once_with(device, 0)
        device.attach_kernel_driver.assert_called_once_with(0)
        host.util.dispose_resources.assert_called_once_with(device)

    def test_failed_claim_restores_driver_without_releasing_unclaimed_interface(self):
        device = self.accessory(active=True); host = self.host([device])
        host.util.claim_interface.side_effect = OSError('access denied')
        with self.assertRaisesRegex(OSError, 'access denied'): host.connect()
        host.close()
        host.util.release_interface.assert_not_called()
        device.attach_kernel_driver.assert_called_once_with(0)

    def test_missing_bulk_interface_has_actionable_error(self):
        device = self.accessory(); device.get_active_configuration.return_value = []
        host = self.host([device])
        with self.assertRaisesRegex(RuntimeError, '18d1:2d01.*接口 0'): host.connect()

    def test_waiting_inventory_is_logged_once_and_preserved_after_unsuccessful_poll(self):
        manager, loop = Mock(), Mock()
        service = AoaServer(manager, loop)
        host = self.host([self.phone(product=0x5026)])
        def connect():
            for _ in range(3):
                PyUsbHost.connect(host)
            service.stopped.set()
            return False
        host.connect = connect
        service.host_factory = lambda: host
        with contextlib.redirect_stdout(io.StringIO()) as output:
            service._run()
        self.assertEqual(output.getvalue().count('[USB AOA]'), 1)
        self.assertIn('18d1:5026', service.state['message'])
        self.assertFalse(service.state['connected'])
        loop.call_soon_threadsafe.assert_called_once()
