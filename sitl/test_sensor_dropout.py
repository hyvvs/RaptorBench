"""Sensor dropout tests use synthetic log topics. No PX4 process is started."""
from types import SimpleNamespace
import unittest

import numpy as np

from sensor_dropout import FAULTS, STREAMS, verify


class Dropout(unittest.TestCase):
    def setUp(self):
        self.record=dict(sensor='gps',instance=82,injected_s=12.5,disarmed_heartbeat_s=25.3)
        data={}
        self.mark=SimpleNamespace(timestamp=15_010_000,message='[simulator_sih] RB_SIH_RELEASE WITHHELD')
        self.log=SimpleNamespace(initial_parameters={'COM_DISARM_PRFLT':12},dropouts=[],
                                 get_dataset=lambda k:SimpleNamespace(data=data[k]),
                                 logged_messages=[self.mark])
        data['vehicle_status']=dict(timestamp=[1,12_000_000,17_000_000,25_000_000],
                                    arming_state=[1,2,2,1],takeoff_time=[0]*4,
                                    failsafe=[0,0,1,0],
                                    latest_arming_reason=[0,5,5,5],latest_disarming_reason=[0,0,0,7])
        data['vehicle_land_detected']=dict(timestamp=np.arange(1,26)*1_000_000,landed=[1]*25)
        t=np.arange(0,26_000_000,20_000)
        data['vehicle_local_position_groundtruth']=dict(timestamp=t,
            **{name:np.zeros_like(t,float) for name in ['vx','vy','vz','z']})
        for name,fields in STREAMS.items():
            stamps=t[::5]
            data[name]=dict(timestamp=stamps,**{field:np.ones_like(stamps,float) for field in fields})
        data['vehicle_gps_position']['fix_type']=np.full_like(stamps,3)
        data['airspeed_validated']['airspeed_source']=np.ones_like(stamps)
        data['manual_control_setpoint'].update(valid=np.ones_like(stamps),data_source=np.ones_like(stamps))
        self.data=data

    def stop(self,sensor='gps'):
        name=FAULTS[sensor][1]
        entry=self.data[name]
        self.data[name]={k:v[entry['timestamp']<=12_500_000] for k,v in entry.items()}

    def test_withheld_autodisarm(self):
        self.stop()
        result=verify(self.log,self.record)
        self.assertEqual(result['validation'],'PASS')
        self.assertEqual(result['first_failsafe_s'],17.)
        self.assertEqual(result['stale_at_release_s'],2.51)
        self.assertEqual(result['armed_duration_s'],13.)

    def test_baro_withheld(self):
        self.stop('baro')
        self.record.update(sensor='baro',instance=81)
        self.data['vehicle_status']['failsafe']=[0]*4
        self.assertIsNone(verify(self.log,self.record)['first_failsafe_s'])

    def test_marker_alone_does_not_prove_a_stale_sensor(self):
        with self.assertRaisesRegex(ValueError,'injected stream'):
            verify(self.log,self.record)
        self.stop()
        self.stop('baro')
        with self.assertRaisesRegex(ValueError,'vehicle_air_data'):
            verify(self.log,self.record)

    def test_ready_duplicate_or_missing_marker(self):
        self.stop()
        ready=SimpleNamespace(timestamp=15_000_000,message='[simulator_sih] RB_SIH_RELEASE READY')
        for messages in [[],[ready],[self.mark,self.mark]]:
            self.log.logged_messages=messages
            with self.assertRaisesRegex(ValueError,'withheld'):
                verify(self.log,self.record)

    def test_wrong_disarm_reason_or_missing_heartbeat(self):
        self.stop()
        self.data['vehicle_status']['latest_disarming_reason'][-1]=6
        with self.assertRaisesRegex(ValueError,'preflight'):
            verify(self.log,self.record)
        self.data['vehicle_status']['latest_disarming_reason'][-1]=7
        self.record['disarmed_heartbeat_s']=None
        with self.assertRaisesRegex(ValueError,'heartbeat'):
            verify(self.log,self.record)

    def test_no_launch_requires_both_status_and_motion(self):
        self.stop()
        self.data['vehicle_land_detected']['landed'][15]=0
        with self.assertRaisesRegex(ValueError,'ground evidence'):
            verify(self.log,self.record)
        self.data['vehicle_land_detected']['landed'][15]=1
        self.data['vehicle_local_position_groundtruth']['vx'][753]=1
        with self.assertRaisesRegex(ValueError,'moved'):
            verify(self.log,self.record)

    def test_earlier_failsafe_or_data_dropout_invalidates_test(self):
        self.stop()
        self.data['vehicle_status']['failsafe'][1]=1
        with self.assertRaisesRegex(ValueError,'Failsafe'):
            verify(self.log,self.record)
        self.log.dropouts=[1]
        with self.assertRaisesRegex(ValueError,'incomplete'):
            verify(self.log,self.record)
