"""Campaign integrity, direct-crossing grading and replay geometry."""
from copy import deepcopy
import sys
import unittest
from pathlib import Path

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import brief60 as brief
import paths60 as paths
import trials60 as trials

class Replay(unittest.TestCase):
    def test_reverse_direction_keeps_elapsed_time_and_left_right(self):
        for side in (-1,1):
            # Eastbound, so south is to the aircraft's right.
            point=dict(t=10.,straight_s=3.,origin=[43.,12.*side],velocity=[0.,-4.*side])
            raw=[(10.+t,14.*t,-t) for t in (k*.1 for k in range(-1,83))]
            projected=paths.project(point,side,raw)
            self.assertEqual(projected[0],[0.,0.,0.])
            self.assertEqual(projected[-1],[8.,112.,8.])
            self.assertEqual(projected[30],[3.,42.,3.])

    def test_early_stop_never_draws_the_remaining_path(self):
        point=dict(t=1.,straight_s=3.,origin=[-12.,43.],velocity=[4.,0.])
        data=[(.9,0.,0.),(1.1,0.,2.),(1.2,0.,3.)]
        pts=paths.project(point,1,data)
        self.assertAlmostEqual(pts[0][2],0.)
        self.assertAlmostEqual(pts[0][1],1.)
        self.assertEqual(pts[-1][0],.2)
        with self.assertRaises(ValueError):
            paths.project(point,1,data+[(2.,.4,11.)])

    def test_closest_is_between_fixes(self):
        for direction in (-1,1):
            point=[[2.9,42.,0.],[3.1,44.,0.]]
            d,t=paths.closest(point,direction,3.)
            self.assertAlmostEqual(d,0.)
            self.assertAlmostEqual(t,3.)

    def test_grade_requires_more_than_the_mission_flag(self):
        rows=trials.read(trials.DEVELOPMENT)['crossings']['h']
        row=next(r for r in rows if trials.verified(r))
        self.assertFalse(trials.verified(dict(row,mission='FAIL')))
        self.assertFalse(trials.verified(dict(row,review=None)))
        for key,bad in [('minimum_m',4.),('follow_after_s',None),('matched_requests',0),
                        ('motion_veto_scans',0),('observed',0)]:
            with self.subTest(key=key):
                self.assertFalse(trials.verified(dict(row,review=dict(row['review'],**{key:bad}))))

    def test_no_reused_logs(self):
        dev=trials.read(trials.DEVELOPMENT)
        with self.assertRaisesRegex(ValueError,'Flight reused'):
            brief.distinct([],dev,dev)

    def test_no_missing_or_duplicate_crossing_cases(self):
        study=trials.audit(trials.REPEATS)
        changed=deepcopy(study)
        changed['crossings']['cross3'].pop()
        with self.assertRaises(ValueError):
            trials.summarize(changed)
        other=study['crossings']['cross2']
        other[0]['case']=other[1]['case']
        with self.assertRaisesRegex(ValueError,'Invalid crossing'):
            trials.summarize(study)

    def test_clip_or_move_a_pass(self):
        study=trials.read(trials.REPEATS)
        tracks=paths.verify(study,trials.read(paths.FILE))
        good=next(r for r in study['crossings']['cross1'] if trials.verified(r))
        log=good['ulog_sha256']
        with self.assertRaisesRegex(ValueError,'Clearance does not match'):
            paths.verify(study,{**tracks,log:tracks[log][:-1]})
        with self.assertRaisesRegex(ValueError,'Clearance does not match'):
            paths.verify(study,{**tracks,log:[[t,x+70.,y] for t,x,y in tracks[log]]})

    def test_dashboard_matches_evidence(self):
        self.assertEqual(brief.OUTPUT.read_bytes(),brief.render().encode())

if __name__=='__main__':
    unittest.main()
