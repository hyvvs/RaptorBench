import os, select, time, unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch
if __package__:
    from . import firmware_check as fc
else:
    import firmware_check as fc
try:
    from pymavlink.dialects.v20 import common as c
except ImportError:c=None


@unittest.skipUnless(c and hasattr(os,'openpty'),'Needs POSIX and pymavlink')
class FirmwareTests(unittest.TestCase):
    def exercise(self,armed=False,deny=False,wrong=False):
        master,slave=os.openpty()
        self.addCleanup(os.close,master)
        self.addCleanup(os.close,slave)
        device=os.ttyname(slave)
        enc=c.MAVLink(None,srcSystem=4,srcComponent=1)
        hb=c.MAVLink_heartbeat_message(1,12,128 if armed else 0,0,3,3).pack(enc)
        with patch.object(fc,'ports',return_value=[device]),ThreadPoolExecutor(1) as pool:
            result=pool.submit(fc.check,device,1.3)
            time.sleep(.1)
            os.write(master,hb)
            if armed:
                with self.assertRaisesRegex(ValueError,'armed'):result.result()
                self.assertFalse(select.select([master],[],[],.05)[0])
                return
            time.sleep(.35)
            os.write(master,hb)
            self.assertTrue(select.select([master],[],[],.6)[0])
            request,=c.MAVLink(None).parse_buffer(os.read(master,512))
            self.assertEqual((request.command,request.param1,request.target_system,request.target_component),(512,148,4,1))
            msg=c.MAVLink_autopilot_version_message(0,0x011002FF,0,0,0,[0]*8,[0]*8,[0]*8,0,0,0)
            if wrong:enc.srcSystem=8
            os.write(master,msg.pack(enc)+c.MAVLink_command_ack_message(512,2 if deny else 0).pack(enc))
            if wrong:
                with self.assertRaises(TimeoutError):result.result()
            elif deny:
                with self.assertRaisesRegex(ValueError,'not accepted'):result.result()
            else:self.assertIn("1.16.2",result.result())
            self.assertFalse(select.select([master],[],[],.05)[0])

    def test_roundtrip(self):self.exercise()
    def test_armed(self):self.exercise(armed=True)
    def test_denied(self):self.exercise(deny=True)
    def test_wrong_sender(self):self.exercise(wrong=True)
