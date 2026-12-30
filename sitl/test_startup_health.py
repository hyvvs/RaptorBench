"""SIH boot logging, prelaunch gate and independent per-stream checks."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

import startup_health as startup


class Standby(unittest.TestCase):
    def setUp(self):
        self.t=6.
        self.link=SimpleNamespace(vehicle='GROUND',poll=Mock())
        self.state=SimpleNamespace(system_status=0,base_mode=1,custom_mode=3<<16,
                                   get_msgbuf=lambda:bytes([0xfd]))
        self.seen={'HEARTBEAT':(5.9,42,self.state)}
        self.pilot=SimpleNamespace(link=SimpleNamespace(seen=self.seen,fresh=lambda *_:self.state),
                                   pump=self.pump)

    def pump(self):
        self.t+=.5
        self.state.system_status=3
        self.seen['HEARTBEAT']=(self.t,43,self.state)

    def wait(self,deadline=35.):
        return startup.await_standby(self.pilot,self.link,lambda:self.t,deadline)

    def test_waits_for_standby_only_when_pending(self):
        self.assertEqual(self.wait(),.5)
        self.assertEqual(self.wait(),0.)
        self.link.poll.assert_called_once()

    def test_wait_cannot_extend_existing_deadline(self):
        with self.assertRaisesRegex(ValueError,'still initializing'):
            self.wait(6.4)

    def test_heartbeat_timeout_or_reused_sequence(self):
        self.pilot.pump=lambda:setattr(self.state,'system_status',3)
        with self.assertRaisesRegex(ValueError,'fresh'):
            self.wait()
        self.state.system_status=0
        def stuck():
            self.t+=.5
            self.seen['HEARTBEAT']=(self.t,43,self.state)
        self.pilot.pump=stuck
        with self.assertRaisesRegex(ValueError,'still initializing'):
            self.wait()

    def test_rejects_arming_unexpected_state_or_lost_ground(self):
        for attr,value in (('system_status',5),('base_mode',129),('custom_mode',4<<16)):
            with self.subTest(attr=attr),patch.object(self.state,attr,value),self.assertRaises(ValueError):
                self.wait()
        self.link.vehicle='MISSION'
        with self.assertRaises(ValueError):
            self.wait()
        self.link.poll.assert_not_called()


class Prepare(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.work=Path(temp.name)
        self.path=self.work/'log'/'session'/'fixture.ulg'
        self.path.parent.mkdir(parents=True)
        self.path.write_bytes(b'header')
        self.t=0
        self.growing=True
        self.refresh=True
        self.pilot=SimpleNamespace(link=SimpleNamespace(seen={'SYS_STATUS':(0.,0,None)}),
                                   pump=self.pump,_ground=Mock())
        self.link=SimpleNamespace(poll=Mock())

    def pump(self):
        self.t+=1
        if self.refresh and self.t%3==0:
            self.pilot.link.seen['SYS_STATUS']=(self.t/10,self.t,None)
        if self.growing:
            with self.path.open('ab') as log:
                log.write(b'l')

    def run_check(self):
        return startup.prepare(self.work,self.pilot,self.link,lambda:self.t/10)

    def test_requires_fresh_health_and_active_log(self):
        self.assertEqual(self.run_check(),dict(health_samples=3,window_s=1.,ready_s=1.,logged_bytes=10))
        self.assertEqual(self.pilot._ground.call_count,10)
        self.assertEqual(self.link.poll.call_count,10)

    def test_missing_or_stalled_log_never_passes(self):
        self.growing=False
        with self.assertRaisesRegex(ValueError,'stabilize'):
            self.run_check()
        self.path.unlink()
        with self.assertRaisesRegex(ValueError,'boot log'):
            self.run_check()

    def test_stale_health_never_passes(self):
        self.refresh=False
        with self.assertRaisesRegex(ValueError,'Stale PX4'):
            self.run_check()

    def test_propagates_first_ground_fault(self):
        self.pilot._ground.side_effect=ValueError('bad sensor')
        with self.assertRaisesRegex(ValueError,'bad sensor'):
            self.run_check()
        self.assertEqual(self.t,1)


class Verify(unittest.TestCase):
    def setUp(self):
        self.evidence=dict(health_samples=3,window_s=1.,ready_s=5.,logged_bytes=12000)
        self.data={'vehicle_status':dict(timestamp=[1,10_000_000,20_000_000],
                                        arming_state=[1,2,1])}
        self.log=SimpleNamespace(dropouts=[],get_dataset=lambda name:SimpleNamespace(data=self.data[name]))
        t=np.arange(0,20_000_000,100_000)
        for name,fields in startup.STREAMS.items():
            self.data[name]=dict(timestamp=t.copy(),timestamp_sample=t.copy(),
                                 **{k:np.ones_like(t,float) for k in fields})
        self.data['vehicle_gps_position']['fix_type']=np.full_like(t,3)
        self.data['airspeed_validated']['airspeed_source']=np.ones_like(t)
        self.data['manual_control_setpoint'].update(valid=np.ones_like(t),data_source=np.ones_like(t))

    def run_check(self):
        result=startup.verify(self.log,self.evidence)
        json.dumps(result,allow_nan=False)
        return result

    def test_audit_covers_prearm_through_launch(self):
        result=self.run_check()
        self.assertEqual(result['from_arm_s'],[-2,5])
        for r in result['streams'].values():
            self.assertEqual(r,dict(samples=71,max_gap_ms=100.))

    def test_stopped_or_gapped_sensor_fails_even_with_normal_rc(self):
        for name in startup.STREAMS:
            original=self.data[name]
            for gap in (slice(0,87),slice(100,110),slice(100,None)):
                self.data[name]={k:np.delete(v,gap) for k,v in original.items()}
                with self.assertRaisesRegex(ValueError,name):
                    self.run_check()
            self.data[name]=original

    def test_invalid_sample_stale_data_and_wrong_source(self):
        for topic,field,value in [
                ('vehicle_air_data','baro_pressure_pa',float('nan')),
                ('vehicle_magnetometer','timestamp_sample',0),
                ('vehicle_gps_position','fix_type',2),
                ('airspeed_validated','airspeed_source',0),
                ('manual_control_setpoint','valid',0)]:
            values=self.data[topic][field]
            old=values[110]
            values[110]=value
            with self.assertRaises(ValueError):
                self.run_check()
            values[110]=old

    def test_requires_logged_arming_and_preflight(self):
        self.evidence['ready_s']=9.
        with self.assertRaisesRegex(ValueError,'recording'):
            self.run_check()
        self.evidence['ready_s']=5.
        self.data['vehicle_status']['arming_state']=[2,2,1]
        with self.assertRaisesRegex(ValueError,'transition'):
            self.run_check()
