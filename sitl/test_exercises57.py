"""Regression and artifact checks for the software campaign."""
import csv
import json
import unittest

if __package__:
    from . import grid57, performance57, continuity57
else:
    import grid57, performance57, continuity57


class Grid(unittest.TestCase):
    def test_schedule(self):
        plan = grid57.schedule()
        self.assertEqual(len(plan),4500)
        self.assertEqual(len({r[2] for r in plan}),len(plan))
        self.assertEqual(sum(r[3]=='reserved' for r in plan),900)
        self.assertEqual(len(grid57.GEOMETRY),5)

    def test_report_and_challenging_samples(self):
        result = grid57.summarize(grid57.BASE)
        self.assertEqual(result,json.loads((grid57.BASE/'summary.json').read_text()))
        plan=grid57.schedule()
        for group in grid57.GROUPS:
            with (grid57.BASE/(group+'.csv')).open(newline='') as stream:
                rows=list(csv.DictReader(stream))
            for row in (rows[0],next((x for x in rows if x['outcome']=='FAIL'),rows[-1])):
                observed=grid57.exercise(plan[int(row['id'])-1])
                # Float details in component reports may vary across platforms.
                for field in ('scenario','id','outcome','seed','split'):
                    self.assertEqual(observed[field],row[field])

    def test_dropped_or_repeated_cases_do_not_count(self):
        raw=(grid57.BASE/'wind.csv').read_bytes().splitlines(keepends=True)
        for altered in (raw[:-1],raw+[raw[-1]],raw[:-1]+[raw[1]]):
            with self.assertRaises(ValueError):
                grid57.report('wind',b''.join(altered))

    def test_continuity_intervention_does_not_forge_frames(self):
        with (grid57.BASE/'combined.csv').open(newline='') as f:
            rows=list(csv.DictReader(f))
        sample=next(r for r in rows if not json.loads(r['metrics'])['interruption'] and r['outcome']=='PASS')
        result=continuity57.counterpart(sample)
        self.assertEqual(result['alternative'],'PASS')
        self.assertFalse(result['interruption'])
        with self.assertRaises(ValueError):
            continuity57.summarize([result])

    def test_feedback_requires_consistent_timing(self):
        def row(t):
            return dict(sent_s=t,command=dict(state='FOLLOW',eas=13.),
                        pose=dict(eas=12.,alt=10.-t),feedback=dict(response_limited=True,lag_cap_mps=2.),
                        health=dict(watchdog=dict(margin_ms=100.)))
        rows=[row(.1*i) for i in range(5)]
        result=performance57.profile(rows)
        self.assertAlmostEqual(result['mean_request_gap_mps'],1.)
        self.assertAlmostEqual(result['max_drop_m'],.4)
        self.assertAlmostEqual(result['limited_s'],.4)
        for bad in ([],[row(0.),row(.25)],[row(.1),row(.1)],rows+[dict(row(.5),health={})]):
            with self.assertRaises(ValueError):
                performance57.profile(bad)


if __name__=='__main__':
    unittest.main()
