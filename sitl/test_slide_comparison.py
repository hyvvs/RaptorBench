"""Small synthetic slide traces. No PX4 process, ULog package or hardware."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

import slide_comparison as slide


class LocalPath(unittest.TestCase):
    def setUp(self):
        us=np.arange(0,2_000_001,20_000)
        t=us/1.e6
        # The crossing is 10 ms into a 20 ms interval. The rate falls
        # from 1 to 0 over the last moving interval at 1.40 to 1.42 s.
        vx=np.where(us<=1_400_000,1.,0.)
        x=np.minimum(t,1.41)
        self.data=dict(timestamp=us,ref_alt=t*0+488.,x=x,y=t*0,vx=vx,vy=t*0,
                       z=np.minimum(t-1.01,.01))

    def measure(self,first=1_100_000):
        return slide.local_slide(self.data,0,first,1_990_000)

    def test_interpolated_crossing_and_independent_last_fix(self):
        result=self.measure()
        self.assertEqual(result['local_slide_m'],.4)
        self.assertEqual(result['local_bracket_m'],[.39,.41])
        self.assertEqual(result['global_minus_local_ms'],90.)
        self.assertEqual(result['global_minus_local_end_ms'],-10.)
        self.assertEqual(self.measure(1_000_000)['local_slide_m'],.4)
        json.dumps(result,allow_nan=False)

    def test_path_follows_turn_instead_of_joining_endpoints(self):
        # A reversal after contact must contribute positively to distance.
        mask=self.data['timestamp']>1_200_000
        self.data['x'][mask]=2.4-self.data['x'][mask]
        self.data['vx'][mask]*=-1
        self.assertEqual(self.measure()['local_slide_m'],.4)

    def test_missing_high_rate_evidence_or_invalid_reference(self):
        with self.assertRaisesRegex(ValueError,'timing'):
            self.measure(1_300_000)
        for key,index,value in [('z',51,float('nan')),('vx',-1,2.),('ref_alt',40,490.),
                                ('x',53,1000.),('timestamp',50,1_020_000)]:
            previous=self.data[key][index]
            with self.subTest(key=key),self.assertRaises(ValueError):
                self.data[key][index]=value
                self.measure()
            self.data[key][index]=previous
        self.data={k:np.delete(v,[50,51]) for k,v in self.data.items()}
        with self.assertRaisesRegex(ValueError,'high-rate'):
            self.measure()

    def test_no_physical_crossing(self):
        self.data['z']=np.minimum(self.data['z'],-.001)
        with self.assertRaisesRegex(ValueError,'ground crossing'):
            self.measure()


class Coverage(unittest.TestCase):
    def test_match_by_digest_including_failed_mission_with_landing(self):
        blob=b'fixture'
        digest=hashlib.sha256(blob).hexdigest()
        report=dict(attempts=2,measured_landings=dict(count=1),attempt_records=[
            dict(outcome='INCOMPLETE'),
            dict(outcome='AUDIT_FAILED',ulog_sha256=digest,last_phase='LANDED AND DISARMED',
                 landing_only=dict(contact_error_m=2.))])
        with TemporaryDirectory() as tmp,patch.object(slide,'_measure',return_value='measured') as audit:
            root=Path(tmp)
            (root/'campaign.json').write_text('[]')
            log=root/'case-02/trial1/log/sess/unit.ulg'
            log.parent.mkdir(parents=True)
            with self.assertRaisesRegex(ValueError,'Missing ULog'):
                slide.collect(report,[root])
            log.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'Unrecognized'):
                slide.collect(report,[root])
            audit.assert_not_called()
            log.write_bytes(blob)
            self.assertEqual(slide.collect(report,[root]),['measured'])
            audit.assert_called_once_with(log.parents[2],log,digest,report['attempt_records'][1])
            with self.assertRaisesRegex(ValueError,'Duplicate supplied'):
                slide.collect(report,[root,log.parents[2]])

    def test_each_common_wind_and_mode_has_equal_weight(self):
        def row(index,wind,distance,mode='vertical'):
            return dict(mode=mode,wind=wind,ulog_sha256=str(index),
                        slide_m=distance,local_slide_m=distance+.3)
        before=[row(1,'calm',9),row(2,'head',8),row(3,'head',7,'weak_track')]
        after=[row(4,'calm',7),row(5,'calm',8),row(6,'head',7),row(7,'tail',4)]
        result=slide.compare(before,after)
        self.assertEqual(result['matched_means_m']['slide_m'],
                         dict(baseline=8.5,candidate=7.25,change=-1.25))
        self.assertEqual(result['matched_means_m']['local_slide_m']['change'],-1.25)
        self.assertEqual(result['candidate']['count'],4)
        self.assertEqual(result['only_baseline'],[('weak_track','head')])
        self.assertEqual(result['only_candidate'],[('vertical','tail')])
        json.dumps(result,allow_nan=False)
        with self.assertRaisesRegex(ValueError,'Duplicate'):
            slide.compare(before,after+before)
        with self.assertRaisesRegex(ValueError,'No matching'):
            slide.compare(before,after[-1:])
