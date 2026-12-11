import json
from pathlib import Path
import struct
import tempfile
import time
import unittest
import zlib
import numpy as np
from scanner_backend import usb_protocol as wire
from scanner_backend.aoa import MobileSession
from scanner_backend.config import load_config
from scanner_backend.control_mode import ModeLease
from scanner_backend.demo import DemoBridge
from scanner_backend.manager import ScannerManager
from scanner_backend.pcd import read_pcd
from test_core import wait_until, fixture_pcd

class WireTests(unittest.TestCase):
    def test_fragmented_coalesced_and_resynchronization(self):
        frames=[wire.json_frame({'id':7,'method':'status'},123),wire.encode(4,123,4,b'1234')]
        decoder=wire.Decoder(); output=[]
        bad=wire.HEADER.pack(wire.MAGIC,9,1,0,0,0,0)
        for value in b'stale'+bad+b''.join(frames): output+=decoder.feed(bytes([value]))
        self.assertEqual([r[0] for r in output],[1,4]); self.assertEqual(json.loads(output[0][3])['id'],7)
        self.assertGreater(decoder.discarded,5); self.assertFalse(decoder.buffer)
    def test_bounds_and_invalid_length(self):
        decoder=wire.Decoder(); bad=wire.HEADER.pack(wire.MAGIC,1,3,0,1,1,0xffffffff)
        self.assertEqual(len(decoder.feed(bad+wire.json_frame({},1))),1)
        with self.assertRaises(ValueError): wire.encode(8,0,0,b'')
        with self.assertRaises(ValueError): decoder.feed(b'x'*(wire.MAX_JSON+21))
    def test_cloud_binary_crc_and_bounded_preview(self):
        original=np.arange(200000*4,dtype='<f4').reshape(-1,4).tobytes()
        records=wire.Decoder().feed(b''.join(wire.cloud_frames(original,'camera_init',44,7,80000)))
        meta=json.loads(records[0][3]); binary=bytearray()
        for kind,sid,seq,payload in records[1:-1]:
            self.assertEqual((kind,sid,seq),(3,44,7)); self.assertEqual(struct.unpack('<I',payload[:4])[0],len(binary)); binary.extend(payload[4:])
        self.assertEqual(len(binary)//16,meta['count']); self.assertLessEqual(meta['count'],80000)
        self.assertEqual(struct.unpack('<I',records[-1][3])[0],zlib.crc32(binary)); self.assertEqual(len(original),200000*16)
        np.testing.assert_equal(np.frombuffer(binary,'<f4').reshape(-1,4),np.frombuffer(original,'<f4').reshape(-1,4)[::3])
    def test_backpressure_keeps_latest_and_control_is_bounded(self):
        out=wire.Outbox()
        for i in range(100): out.preview(bytes([i]),'map')
        self.assertEqual(out.dropped,99); self.assertEqual(out.take_cloud()[0],bytes([99])); self.assertIsNone(out.take_cloud())
        for i in range(64): out.control(i)
        with self.assertRaises(OverflowError): out.control(64)
        self.assertEqual(out.take_control(),0)
    def test_cross_language_golden(self):
        f=json.loads((Path(__file__).parents[3]/'docs/usb_golden.json').read_text())
        self.assertEqual(wire.json_frame(f['request'],f['session']).hex(),f['request_hex'])
        self.assertEqual([v.hex() for v in wire.cloud_frames(bytes.fromhex(f['xyzi_hex']),'camera_init',f['session'],9)],f['cloud_frames_hex'])

class SessionTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(); self.manager=ScannerManager(load_config(project_root=self.temp.name),demo=True)
        self.manager.control_mode='mobile'; self.session=MobileSession(self.manager)
    def tearDown(self):
        self.session.close(); self.manager.close(); self.temp.cleanup()
    def send(self,method,params=None,identity=1,session=None):
        self.session.receive(wire.JSON,session or self.session.session,json.dumps({'id':identity,'method':method,'params':params or {}}).encode())
    def drain(self):
        values=[]
        while (v:=self.session.outbox.take_control()) is not None: values.append(v)
        return values
    def open(self):
        self.send('session.open',{'protocol':1,'max_points':80000},2147483645); self.drain()
    def test_handshake_session_and_deduplication(self):
        self.send('project.create',{'name':'no handshake'}); self.assertFalse(self.drain()[-1]['ok']); self.open()
        self.send('project.create',{'name':'room'},5); first=[v for v in self.drain() if v.get('id')==5][0]
        self.send('project.create',{'name':'room'},5); self.assertEqual(self.drain(),[first]); self.assertEqual(len(self.manager.store.list()),1)
        self.send('project.create',{'name':'duplicate'},5); self.assertFalse(self.drain()[0]['ok'])
        self.send('project.create',{'name':'stale'},6,self.session.session^1); self.assertFalse(self.drain()); self.assertEqual(len(self.manager.store.list()),1)
    def test_disconnect_while_scanning_reconnect_and_save_full_data(self):
        self.manager.attach_bridge(DemoBridge(self.manager)); self.manager.dispatch('driver.start'); wait_until(lambda:not self.manager.operation); wait_until(self.manager.connected)
        p=self.manager.dispatch('project.create',{'name':'USB reconnect'}); self.manager.dispatch('scan.start'); wait_until(lambda:self.manager.state=='scanning' and not self.manager.operation)
        wait_until(lambda:self.manager.capture.point_count>0); self.open(); self.session.close(); before=self.manager.capture.point_count
        time.sleep(.25); self.manager.tick(); self.assertEqual(self.manager.active_id,p['id']); self.assertGreater(self.manager.capture.point_count,before)
        self.session=MobileSession(self.manager); self.open(); self.assertEqual(self.manager.active_id,p['id']); self.assertIsNotNone(self.session.outbox.take_cloud())
        self.send('scan.stop',identity=10); wait_until(lambda:not self.manager.operation and not self.manager.active_id)
        self.assertEqual(self.manager.store.load(p['id'])['status'],'completed'); self.assertGreater(read_pcd(self.manager.store.path(p['id'])/'map.pcd')[1],before)
    def test_pcd_view_is_restored_on_reconnect(self):
        binary=struct.pack('<4f',1,2,3,4); path=Path(self.temp.name)/'loaded.pcd'; path.write_bytes(fixture_pcd([[1,2,3,4]])); self.manager._open_pcd(path); self.open(); self.assertEqual(self.session.outbox.take_cloud()[0],binary); self.assertEqual(self.manager.status()['pcd_path'],str(path))
    def test_file_listing_does_not_follow_outside_symlink(self):
        (Path(self.temp.name)/'outside').symlink_to('/etc',target_is_directory=True); (Path(self.temp.name)/'test.pcd').touch()
        listing=self.manager.dispatch('files.list',{'path':self.temp.name}); names=[v['name'] for v in listing['entries']]
        self.assertIn('test.pcd',names); self.assertNotIn('outside',names)
        with self.assertRaises(ValueError): self.manager.dispatch('files.list',{'path':'/etc'})
    def test_mode_conflict_and_release(self):
        path=Path(self.temp.name)/'global-mode.lock'; lease=ModeLease(path,'mobile')
        try:
            with self.assertRaisesRegex(RuntimeError,'mobile'): ModeLease(path,'qt')
        finally: lease.close()
        ModeLease(path,'qt').close()
if __name__=='__main__': unittest.main()

class UsbHostTests(unittest.TestCase):
    def host(self, devices):
        from scanner_backend.aoa import PyUsbHost
        from types import SimpleNamespace
        from unittest.mock import Mock
        host=PyUsbHost.__new__(PyUsbHost)
        host.usb=SimpleNamespace(find=lambda **_:devices,USBError=OSError,USBTimeoutError=TimeoutError)
        host.util=SimpleNamespace(endpoint_type=lambda v:v&3,endpoint_direction=lambda v:v&128,
            ENDPOINT_TYPE_BULK=2,ENDPOINT_IN=128,ENDPOINT_OUT=0,claim_interface=Mock(),release_interface=Mock(),dispose_resources=Mock())
        from scanner_backend.aoa import PRE_AOA_DEVICES
        host.vendors={0x2717};host.products=PRE_AOA_DEVICES
        host.device=host.interface=host.input=host.output=None;host.packet=512
        host.claimed=host.kernel_detached=False;host.report=Mock()
        return host
    def test_switch_uses_official_requests_and_null_terminated_identity(self):
        from unittest.mock import Mock
        d=Mock(idVendor=0x2717,idProduct=0x1234);d.ctrl_transfer.return_value=b'\x02\x00'
        host=self.host([d]);self.assertFalse(host.connect());calls=d.ctrl_transfer.call_args_list
        self.assertEqual(calls[0].args,(0xc0,51,0,0,2));self.assertEqual(len(calls),8)
        self.assertEqual(calls[1].args,(0x40,52,0,0,b'Spaaaace\0'));self.assertEqual(calls[2].args[4],b'LidarScanner\0')
        self.assertEqual(calls[-1].args,(0x40,53,0,0,None));host.util.claim_interface.assert_not_called()
    def test_claims_accessory_only_and_leaves_adb_interface_untouched(self):
        from unittest.mock import Mock
        from types import SimpleNamespace
        class Interface(list):
            def __init__(self,number,endpoints): super().__init__(endpoints);self.bInterfaceNumber=number
        eps=[SimpleNamespace(bmAttributes=2,bEndpointAddress=0x81,wMaxPacketSize=512),SimpleNamespace(bmAttributes=2,bEndpointAddress=2,wMaxPacketSize=512)]
        d=Mock(spec_set=['idVendor','idProduct','get_active_configuration','set_configuration',
                        'is_kernel_driver_active','detach_kernel_driver','attach_kernel_driver'])
        d.idVendor=0x18d1;d.idProduct=0x2d01
        d.is_kernel_driver_active.return_value=False
        d.get_active_configuration.return_value=[Interface(1,eps),Interface(0,eps)]
        host=self.host([d]);self.assertTrue(host.connect());host.util.claim_interface.assert_called_once_with(d,0)
        self.assertEqual((host.input,host.output),(0x81,2));host.close();host.util.release_interface.assert_called_once_with(d,0)
        d.is_kernel_driver_active.assert_called_once_with(0)
        d.detach_kernel_driver.assert_not_called();d.attach_kernel_driver.assert_not_called()
    def test_write_handles_partial_and_exact_packet_zlp(self):
        from unittest.mock import Mock
        host=self.host([]);host.device=Mock();host.output=2;host.device.write.side_effect=[200,312,0]
        host.write(b'a'*512);self.assertEqual([len(c.args[1]) for c in host.device.write.call_args_list],[512,312,0])
        host.device.write.side_effect=TimeoutError('uncertain transfer')
        with self.assertRaises(TimeoutError): host.write(b'command')

class HelloTests(unittest.TestCase):
    def test_reopening_fd_rotates_session_without_reusing_mutation_ids(self):
        from unittest.mock import Mock
        m=Mock();m.dispatch.return_value={'accepted':True};s=MobileSession(m)
        old=s.session;s.ready=True
        s.receive(1,old,b'{"id":1,"method":"scan.start"}')
        s.receive(1,0,b'{"id":2147483643,"method":"session.hello"}')
        self.assertNotEqual(s.session,old);self.assertFalse(s.ready);self.assertFalse(s.responses)
        s.receive(1,old,b'{"id":2,"method":"scan.stop"}');m.dispatch.assert_called_once_with('scan.start',{})

class EnvelopeTests(unittest.TestCase):
    def test_response_retains_original_session_during_concurrent_hello(self):
        from unittest.mock import Mock
        s=MobileSession(Mock());sid=s.session
        envelope=s.outbox.take_envelope()
        s.receive(1,0,b'{"method":"session.hello"}')
        self.assertEqual(envelope[0],sid)
        self.assertNotEqual(s.session,envelope[0])

import asyncio
import queue
import threading
from scanner_backend.aoa import AoaServer
from scanner_backend.ipc import IpcServer

class TransportTests(unittest.IsolatedAsyncioTestCase):
    async def test_threaded_host_roundtrip_and_detach_does_not_touch_manager(self):
        from unittest.mock import Mock
        incoming=queue.Queue();outgoing=queue.Queue();available=threading.Event();available.set()
        class Host:
            def connect(self):
                if available.is_set(): available.clear();return True
                return False
            def read(self):
                try: value=incoming.get(timeout=.03)
                except queue.Empty:return b''
                if isinstance(value,Exception):raise value
                return value
            def write(self,data):outgoing.put(data)
            def close(self):pass
        with tempfile.TemporaryDirectory() as root:
            manager=ScannerManager(load_config(project_root=root),demo=True);manager.control_mode='mobile'
            service=AoaServer(manager,asyncio.get_running_loop(),Host)
            original_close=manager.close;manager.close=Mock(wraps=manager.close)
            service.start()
            async def receive(predicate):
                deadline=time.monotonic()+3;decoder=wire.Decoder()
                while time.monotonic()<deadline:
                    while not outgoing.empty():
                        for kind,sid,seq,payload in decoder.feed(outgoing.get_nowait()):
                            if kind==1:
                                value=json.loads(payload)
                                if predicate(value):return sid,value
                    await asyncio.sleep(.01)
                self.fail('USB host roundtrip timed out')
            try:
                sid,_=await receive(lambda v:v.get('event')=='hello')
                incoming.put(wire.json_frame({'id':10,'method':'session.open','params':{'protocol':1}},sid))
                _,ready=await receive(lambda v:v.get('event')=='session.ready');self.assertEqual(ready['data']['session'],sid)
                incoming.put(wire.json_frame({'id':11,'method':'project.create','params':{'name':'AOA roundtrip'}},sid))
                _,response=await receive(lambda v:v.get('id')==11);self.assertTrue(response['ok'])
                project=manager.selected_id
                incoming.put(OSError('simulated USB detach'));await asyncio.sleep(.15)
                self.assertEqual(manager.selected_id,project);manager.close.assert_not_called()
            finally:
                await asyncio.to_thread(service.close);original_close()

    async def test_mobile_ipc_rejects_mutation_but_allows_qt_mode_probe(self):
        with tempfile.TemporaryDirectory() as root:
            manager=ScannerManager(load_config(project_root=root),demo=True);manager.control_mode='mobile'
            server=IpcServer(manager,Path(root)/'control.sock');server.loop=asyncio.get_running_loop()
            class Writer:
                def __init__(self):self.output=[]
                def write(self,data):self.output.append(json.loads(data))
                async def drain(self):pass
                def close(self):pass
                async def wait_closed(self):pass
            reader=asyncio.StreamReader();writer=Writer()
            task=asyncio.create_task(server._client(reader,writer))
            try:
                reader.feed_data(b'{"id":1,"method":"project.create","params":{"name":"forbidden"}}\n{"id":2,"method":"status"}\n')
                await asyncio.sleep(.03)
                responses={v.get('id'):v for v in writer.output if 'id' in v}
                self.assertFalse(responses[1]['ok']);self.assertTrue(responses[2]['ok'])
                self.assertEqual(responses[2]['result']['control_mode'],'mobile');self.assertFalse(manager.store.list())
            finally:
                reader.feed_eof();await task;manager.close()
