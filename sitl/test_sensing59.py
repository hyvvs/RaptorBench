"""Reacquisition uses live visual evidence after a checked survey diversion."""
import json
import unittest
from unittest.mock import patch

if __package__:
    from . import sensing58 as m, sensing59 as q
else:
    import sensing58 as m, sensing59 as q


class ShiftedCrossings(unittest.TestCase):
    def setUp(self):
        self.data=json.loads(q.ARCHIVE.read_bytes())

    def test_comparison(self):
        s=q.summarize(m,self.data)
        self.assertEqual(self.data['summary'],s)
        self.assertEqual(s['original']['pairs'],162)
        self.assertEqual(s['shifted']['pairs'],96)
        self.assertEqual(s['original']['changes']['no route to no route'],47)
        self.assertEqual(s['crossing_4.7']['changes']['tracking incomplete to complete'],42)
        self.assertEqual(s['original']['after']['view_lost'],44)
        self.assertEqual(s['original']['after']['visible_conflicts'],0)
        self.assertEqual(s['shifted']['after']['visible_conflicts'],0)

    def test_unique_pairs_and_frozen_fixture(self):
        scenes=q.shifted(m)
        self.assertEqual(len(set(scenes)),len(scenes))
        self.assertFalse(set(scenes)&set(m.schedule()))
        self.data['candidate']['sources']['app/horizon_scan.py']='a'*64
        with self.assertRaisesRegex(ValueError,'Changed obstacle experiment'):
            q.summarize(m,self.data)

    def test_reject_incomplete_or_reused_rows(self):
        rows=self.data['candidate']['shifted']
        for changed in (rows[:-1], [rows[1],*rows[1:]], [dict(rows[0],sector_counts=[]),*rows[1:]]):
            with self.assertRaises(ValueError):
                q.check_shifted(m,changed)

    def test_blocked_forward_sector_stays_blocked(self):
        row=m.run(m.Scenario('combined',-1,18,4.,4.7,0))
        self.assertEqual(row['outcome'],'no route')
        self.assertIn('coverage',row['vetoes'])
        self.assertFalse(row['recovered'])

    def test_actual_late_diversions(self):
        step=m.g.Planner.step
        events=[]
        def record(plan,pose,scan,sample,now):
            diversion=plan._diversion
            cmd=step(plan,pose,scan,sample,now)
            if plan.feedback['resume_survey_course']:
                self.assertEqual(sample.state,'searching')
                self.assertFalse(plan.pending)
                self.assertIsNone(cmd.track)
                self.assertIn(cmd.state,('AVOID','SEARCH'))
                self.assertTrue(diversion.moving)
                self.assertLessEqual(now,diversion.until)
                events.append(cmd.state)
            if cmd.state=='FOLLOW':
                self.assertEqual(sample.state,'tracking')
                self.assertFalse(plan.pending)
            return cmd
        with patch.object(m.g.Planner,'step',record):
            for direction in (-1,1):
                events.clear()
                trial=m.run(m.Scenario('objects',direction,10,4.,4.7,None))
                self.assertTrue(events)
                self.assertEqual(trial['outcome'],'complete')
                self.assertTrue(trial['lost_view_after_gap'] and trial['recovered'])


if __name__=='__main__':
    unittest.main()
