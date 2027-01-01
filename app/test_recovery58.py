"""Interruption and turn review regressions using geometric observations."""
from collections import Counter
from dataclasses import replace
import json
import math
import unittest
from unittest.mock import patch

if __package__:
    from . import test_local_guidance as local, test_integrated_session as link
else:
    import test_local_guidance as local, test_integrated_session as link

g=local.g


class Recovery(unittest.TestCase):
    def setUp(self):
        self.planner=g.Planner(local.area(),local.limits(),local.cfg())

    def update(self,i,token=1,*,gap=False):
        img=local.camera(i,None if gap else (49.,0.,0.))
        img=replace(img,state='ambiguous' if gap else 'tracking',
                    generation=1 if i<7 else 2,encounter=None if gap else token)
        p=local.pose(100.+.1*i)
        return self.planner.step(p,local.sweep(),img,p.stamp)

    def test_motion_fit_does_not_override_retained_position(self):
        for i in range(7):
            cmd=self.update(i)
        self.assertEqual(cmd.state,'FOLLOW')
        self.update(7,gap=True)
        for i in range(8,16):
            fresh=self.update(i)
            self.assertIn(fresh.state,('ACQUIRE','AVOID'))
            self.assertIsNone(self.planner.feedback['range_rate_mps'])
            self.assertEqual(self.planner.feedback['last_positions_held'],1)
        self.assertIsNotNone(self.planner.track.velocity)
        self.assertEqual(self.update(16).state,'FOLLOW')
        self.assertFalse(self.planner.pending)

    def test_second_or_unidentified_bird_cannot_resolve_occlusion(self):
        for token in (None,2):
            self.setUp()
            for i in range(7):
                self.update(i)
            old=self.update(7,gap=True)
            for i in range(8,19):
                cmd=self.update(i,token)
                self.assertNotEqual(cmd.state,'FOLLOW')
                self.assertLessEqual(cmd.eas,old.eas)
                self.assertEqual(self.planner.feedback['response_weight'],0.)
                self.assertEqual(self.planner.feedback['last_positions_held'],1)
                old=cmd
            self.assertIsNotNone(self.planner.track.velocity)

    def check_refusal(self,reason,sweep):
        with self.assertRaises(g.NoLocalRoute):
            self.planner.step(local.pose(),sweep,local.camera(),100.)
        self.assertIsNone(self.planner.last)
        review=self.planner.feedback
        turns=review['rejected_turns']
        self.assertEqual(len(turns),review['candidates_checked'])
        self.assertEqual(Counter(t[2] for t in turns),review['turn_vetoes'])
        self.assertEqual(set(review['turn_vetoes']),{reason})
        self.assertTrue(all(0<=depth<=3 and math.isfinite(angle) for depth,angle,_ in turns))

    def test_distinguishes_coverage_and_boundary(self):
        self.check_refusal('coverage',replace(local.sweep(),known=1,ranges=(0.,)*35+(35.,)+(0.,)*36))
        self.setUp()
        self.planner.zone=self.planner.zone.buffer(-497.)
        self.check_refusal('boundary',local.sweep())

    def test_independent_motion_and_turn_space_vetoes(self):
        with patch.object(self.planner.motion,'blocks',return_value=True):
            self.check_refusal('moving_contact',local.sweep())
        self.setUp()
        with patch.object(self.planner,'_exit',return_value=False):
            self.check_refusal('turn_space',local.sweep())

    def test_no_packet_and_serializable_review_for_rejected_sweep(self):
        example=link.Commands()
        example.setUp()
        self.addCleanup(example.doCleanups)
        example.frame(0)
        with patch.object(example.driver.planner.motion,'blocks',return_value=True):
            with self.assertRaises(ValueError):
                example.driver.tick()
        example.silent()
        row=json.loads(example.log.getvalue().splitlines()[-1])
        self.assertNotIn('seq',row)
        self.assertNotIn('sent_s',row)
        self.assertEqual(set(row['route_review']['turn_vetoes']),{'moving_contact'})


if __name__=='__main__':
    unittest.main()
