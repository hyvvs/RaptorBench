"""Interval weighting, trace integrity and model consistency for lift59."""
from pathlib import Path
import tempfile
import unittest

import numpy as np

if __package__:
    from . import lift59 as s
else:
    import lift59 as s


def attitude(angles):
    half=np.radians(angles)/2
    z=np.zeros_like(half)
    return dict(timestamp_sample=np.arange(len(angles))*5000,quat_reset_counter=z.copy(),
                **{'q[0]':np.cos(half),'q[1]':np.sin(half),'q[2]':z,'q[3]':z})


class Replay(unittest.TestCase):
    def test_roll_peaks_include_both_edges_and_intervening_samples(self):
        a=attitude([0,-20,1,6,0])
        peak,at=s.peak_roll(a,np.array([0,10500,20200]))
        np.testing.assert_allclose(np.degrees(peak),[20,6])
        np.testing.assert_allclose(np.degrees(at),[0,1,0])

    def test_gap_reset_or_bad_quaternion(self):
        for k,v in [('timestamp_sample',100),('quat_reset_counter',1),('q[0]',0)]:
            a=attitude([0,0,0,0,0])
            a[k][2]=v
            with self.assertRaises(ValueError):
                s.peak_roll(a,np.array([0,10000,20000]))
        a=attitude([0,0,0,0,0])
        with self.assertRaises(ValueError):
            s.peak_roll(a,np.array([0,10000,50000]))

    def test_overlapping_clips_and_irregular_intervals(self):
        t=np.array([0,85000,205000,305000])
        overlap=s.overlap(t,[(60000,300000)])
        np.testing.assert_array_equal(overlap,[25000,120000,95000])
        trial=dict(dt=np.diff(t),clips=overlap,roll=np.radians([45,0,0]),
                   speeds=np.array([11,11,11,9]),at_sample=np.zeros(4))
        x=s.measure(trial,10.)
        self.assertEqual(x['level_s'],.205)
        self.assertEqual(x['bank_s'],.120)
        self.assertEqual(x['clip_bank_s'],.120)
        self.assertEqual(x['mixed_s'],.185)
        self.assertEqual(x['samples_meeting'],3)
        with self.assertRaisesRegex(ValueError,'Overlapping'):
            s.overlap(t,[(0,205000),(85000,305000)])

    def test_load_factor_matches_profile_model(self):
        cfg=s.read(s.frame.PROFILE)
        catalog=s.read(s.frame.parts55.CATALOG)
        for entry in cfg['airframes']:
            model=s.frame.aircraft(catalog,entry,cfg['tail_chord_m'])
            for polar in cfg['polar']:
                level=s.frame.lift_floor(model,polar,0)
                for angle in (0,10,35):
                    floor=s.frame.lift_floor(model,polar,angle)
                    for step in (1.e-5,-1.e-5):
                        trace=dict(dt=np.array([100000]),clips=np.zeros(1,dtype=int),
                                   at_sample=np.radians([angle,angle]),roll=np.radians([angle]),
                                   speeds=np.array([floor+step]*2))
                        self.assertEqual(s.measure(trace,level)['bank_s'],.1 if step>0 else 0.)

    def test_changed_log_prevents_replay(self):
        with tempfile.TemporaryDirectory() as name:
            folder=Path(name)
            trial=folder/'trial1'
            path=trial/'log/1/flight.ulg'
            path.parent.mkdir(parents=True)
            path.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'reference log'):
                s.trace(folder,s.read(s.wind.REFERENCE)['attempts'][0])

    def test_archive_pins_flights_and_time(self):
        archive=s.read(s.ARCHIVE)
        self.assertEqual(archive['profile_sha256'],s.digest(s.frame.PROFILE))
        self.assertEqual(archive['catalog_sha256'],s.digest(s.frame.parts55.CATALOG))
        self.assertEqual(archive['reference_sha256'],s.digest(s.wind.REFERENCE))
        source=s.read(s.wind.REFERENCE)
        s.wind.check_reference(source)
        rows=archive['flights']
        self.assertEqual(len(rows),15)
        self.assertEqual(sum(r['samples'] for r in rows),14217)
        for r,v in zip(rows,source['attempts']):
            self.assertEqual(s.wind.key(r),s.wind.key(v))
            self.assertEqual(r['samples'],v['air_samples'])
            self.assertLessEqual(r['clip_s'],v.get('qualified_s',0))
        self.assertEqual(len(archive['scenarios']),8)
        for scenario in archive['scenarios']:
            for name in ('tracking','return_only'):
                d=scenario[name]
                indices=[i for i,r in enumerate(rows) if
                         (r['mode']=='blocked_return')==(name=='return_only')]
                self.assertAlmostEqual(d['bank_s'],sum(scenario['bank_s_by_flight'][i] for i in indices))
                self.assertAlmostEqual(d['evaluated_s'],sum(rows[i]['evaluated_s'] for i in indices))
                self.assertLessEqual(d['bank_s'],d['level_s'])
                self.assertLessEqual(d['bank_s']+d['mixed_s'],d['evaluated_s'])
        self.assertEqual(archive['scenarios'][0]['tracking']['bank_s'],103.175)
        self.assertEqual(archive['scenarios'][0]['tracking']['clip_bank_s'],14.935)
        self.assertEqual(archive['scenarios'][1]['tracking']['bank_s'],0.)


if __name__=='__main__':
    unittest.main()
