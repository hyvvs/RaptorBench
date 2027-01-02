"""6.2 launch evidence and SIH scheduler checks. No simulator required."""
import os
import socket
import struct
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import mission as m


class Handoff(unittest.TestCase):
    def test_idle_priming_and_ground_have_same_budget_as_climb(self):
        for state in ('WAIT','GROUND','MISSION'):
            with self.subTest(state=state), m.clock() as timer:
                channel=NS(state='PRIMING',vehicle=state)
                timer.paced=True
                os.pwrite(timer.fd,struct.pack('=Q',1_000_000_000),0)
                timer.handoff(channel)
                self.assertEqual(timer.monotonic_ns(),1_000_000_000)
                self.assertEqual(timer.ack,970_000_000)
                self.assertEqual(struct.unpack('=Q',os.pread(timer.fd,8,8))[0],timer.ack)
                channel.state='READY'
                timer.handoff(channel)
                self.assertEqual(timer.ack,1_000_000_000)
                channel.state='PRIMING'
                timer.handoff(channel)
                self.assertEqual(timer.ack,1_000_000_000)

    def test_unattached_and_active_use_native_clock(self):
        with m.clock() as timer:
            timer.paced=True
            for i,channel in enumerate((None,NS(state='ACTIVE',vehicle='SURVEY')),1):
                os.pwrite(timer.fd,struct.pack('=Q',i*1_000_000_000),0)
                timer.handoff(channel)
                self.assertEqual(timer.ack,i*1_000_000_000)


class Scheduling(unittest.TestCase):
    def test_optional_switch_defaults_off(self):
        with patch.dict(os.environ,{},clear=True), patch.object(os,'sched_setaffinity') as setmask:
            with m.child_cpu(3) as cpu:
                self.assertIsNone(cpu)
            setmask.assert_not_called()
            os.environ['RAPTOR_SIM_AFFINITY']='yes'
            with self.assertRaises(ValueError), m.child_cpu(3):
                self.fail('accepted invalid switch')

    def test_sparse_mask_and_restoration_on_failure(self):
        allowed={2,4,10}
        with patch.dict(os.environ,{'RAPTOR_SIM_AFFINITY':'1'}), \
                patch.object(os,'sched_getaffinity',return_value=allowed), \
                patch.object(os,'sched_setaffinity') as setmask:
            for i,expected in enumerate([2,4,10,2,4,10]):
                with self.assertRaises(OSError), m.child_cpu(i) as cpu:
                    self.assertEqual(cpu,expected)
                    setmask.assert_called_with(0,{expected})
                    raise OSError('child failed')
                setmask.assert_called_with(0,allowed)

    @unittest.skipUnless(hasattr(os,'sched_setaffinity'),'Linux scheduling only')
    def test_child_inherits_mask_without_changing_parent(self):
        import subprocess
        import sys
        initial=os.sched_getaffinity(0)
        code='import os;print(sorted(os.sched_getaffinity(0)))'
        with patch.dict(os.environ,{'RAPTOR_SIM_AFFINITY':'1'}), m.child_cpu(3) as cpu:
            child=subprocess.Popen([sys.executable,'-c',code],stdout=subprocess.PIPE,text=True)
        self.assertEqual(os.sched_getaffinity(0),initial)
        output,_=child.communicate(timeout=10)
        self.assertEqual(child.returncode,0)
        self.assertEqual(output.strip(),str([cpu]))


class Launch(unittest.TestCase):
    def setUp(self):
        a,b=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        self.addCleanup(a.close)
        self.addCleanup(b.close)
        self.bridge=b
        self.channel=m.px4_bridge.Channel(a,runway=True)
        self.pilot=NS(phase='TAKEOFF',hand=NS(air_transition=False),
                      armed=True,channel=self.channel)
        self.heartbeat=NS(custom_mode=0,base_mode=m.c.MAV_MODE_FLAG_SAFETY_ARMED |
                          m.c.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,system_status=m.c.MAV_STATE_CRITICAL)

    def reject(self,reason):
        with self.assertRaisesRegex(ValueError,reason):
            m.runway_link.AutomaticPilot._heartbeat(self.pilot,self.heartbeat)
        self.assertEqual(self.channel.seq,0)

    def test_native_failsafe_provided_before_heartbeat(self):
        self.bridge.send(b'STOP px4_unhealthy')
        self.reject('PX4 bridge stopped. px4_unhealthy')
        self.assertIsNotNone(self.channel.failure)

    def test_other_stop_reason_is_preserved(self):
        self.bridge.send(b'STOP rc_lost')
        self.reject('PX4 bridge stopped. rc_lost')

    def test_healthy_silent_or_unexpected_mode_cannot_cancel_critical(self):
        self.reject('Unexpected PX4 state')
        self.bridge.send(b'PRIMING 23 1 MISSION')
        self.reject('Unexpected PX4 state')
        self.assertEqual(self.channel.vehicle,'MISSION')
        self.pilot.hand.air_transition=True
        self.bridge.send(b'STOP px4_unhealthy')
        self.reject('Unexpected PX4 state')
        self.assertIsNone(self.channel.failure)


if __name__=='__main__':
    unittest.main()
