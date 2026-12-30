"""Campaign indexing, simulated camera and evidence checks without PX4."""
import json
import math
from collections import Counter
import tempfile
from pathlib import Path
from unittest import TestCase
from unittest.mock import patch
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
for d in (HERE,HERE.parent/'app'):
    if str(d) not in sys.path:
        sys.path.insert(0,str(d))
import bird_stream, camera_loop55, sweep55, range_report, wind_report, physics55, replay55


class Cases(TestCase):
    def test_schedule(self):
        rows=sweep55.manifest()
        self.assertEqual(len(rows),900)
        self.assertEqual([r['id'] for r in rows],list(range(1,901)))
        self.assertEqual(len(set(r['seed'] for r in rows)),900)
        self.assertEqual(Counter(r['group'] for r in rows),sweep55.GROUPS)
        self.assertEqual(rows,sweep55.manifest())
        self.assertEqual(set(physics55.SURFACES),set(sweep55.SURFACES))
        self.assertEqual(sum(r.get('camera',False) for r in rows),350)
        self.assertEqual(len(set(r['seed']%7 for r in rows if r['group']=='weather')),7)
        self.assertEqual(sum(r.get('survey_s',0)==180 for r in rows),30)
        self.assertEqual(len(set((r['wind'],r['mode'],r['repetition']) for r in rows[:45])),45)

    def test_preserve_failures(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d)
            (base/'bin').mkdir()
            (base/'bin/px4').write_bytes(b'test')
            sub=(base/'case-346')
            case=sweep55.manifest()[345]
            with patch('faults55.run',side_effect=ValueError('example failure')):
                row=sweep55.attempt(base,base,case,12,True)
            self.assertEqual(json.loads((sub/'record.json').read_text()),row)
            self.assertEqual(row['outcome'],'FAIL')
            with self.assertRaises(FileExistsError):
                sweep55.attempt(base,base,case,12,False)

    def test_wind_field(self):
        ts=np.arange(0.,18.,.05)
        for seed in range(7):
            profile=f'field-{seed}'
            for component in wind_report.field(profile,ts,ts*0):
                self.assertTrue(np.all(component==0.))
            n,e,d=wind_report.field(profile,ts,ts*0+25.)
            self.assertTrue(np.all(np.hypot(n,e)>0))
            if seed==3:
                self.assertLess(float(d.min()),-.5)
            if seed==4:
                self.assertGreater(float(d.max()),.5)
            self.assertTrue(np.isfinite(d).all())

    def test_camera_measurement(self):
        sample=bird_stream.Sample(5,99.,'tracking',2,'a'*64,2,'bird',(1,2),(1,0,0),
                                  (55.,0.,0.),55.,54.,56.,.9,encounter=2)
        a=camera_loop55.measured(sample,123,14.4)
        self.assertEqual(a,camera_loop55.measured(sample,123,14.4))
        self.assertEqual(a.capture_s,sample.capture_s)
        self.assertNotEqual(a.range_m,sample.range_m)
        self.assertTrue(a.near_m<a.range_m<a.far_m)
        self.assertAlmostEqual(math.hypot(*a.xyz_frd),a.range_m)
        lost=bird_stream.Sample(6,99.1,'ambiguous',3,'a'*64,2,'bird')
        self.assertIs(lost,camera_loop55.measured(lost,123,14.5))

    def test_reference_path(self):
        cfg=dict(weak_track=True,survey_seconds=60.)
        target=dict(activated_s=100.,epoch_s=1.,origin_en_m=[5.,9.],alt_m=10.,velocity_en_mps=[0.,12.])
        clean=range_report._trajectory(target,cfg)
        noisy=range_report._trajectory(target,dict(cfg,experiment=dict(camera=True,seed=24)))
        self.assertEqual(clean(104.),noisy(104.))
        along,side,up=camera_loop55.movement(13.,24)
        np.testing.assert_allclose(np.subtract(noisy(113.),clean(113.)),[side,along,up])

    def test_no_result_is_not_success(self):
        with self.assertRaises(ValueError):
            replay55.combine([])
