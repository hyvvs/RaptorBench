"""Measurement and coverage integrity for the five fixed-pose replays."""
import json
import unittest
if __package__:
    from . import replay58 as m, fresh58
else:
    import replay58 as m, fresh58


class Replay(unittest.TestCase):
    def setUp(self):
        data=m.read(m.HERE/'replay58.json')
        self.traces=data['traces']
        self.results=data['summary']

    def test_saved_turns_and_unknown_scene(self):
        self.assertEqual(json.loads(json.dumps(m.summarize(self.traces))),self.results)
        self.assertEqual(len(self.results),5)
        for row in self.results.values():
            self.assertEqual(len(row['rejected_turns']),row['checked'])
            self.assertLess(row['last_fix_age_s'],1.)
            self.assertEqual(row['held'],1)
            self.assertGreater(row['reasons']['previous_sighting'],0)
        self.traces.pop('retry57')
        with self.assertRaises(ValueError):
            m.summarize(self.traces)

    def test_trace_or_measurement_substitution(self):
        self.traces['retry57']['source']='f'*64
        with self.assertRaisesRegex(ValueError,'Unrecognized'):
            m.summarize({'retry57':self.traces['retry57'],**self.traces})
        self.traces['retry57']['rows'][3][-1]['distance']+=.5
        with self.assertRaisesRegex(ValueError,'Camera'):
            m.replay(self.traces['retry57'])

    def test_new_seeds_and_wind_balance(self):
        rows=fresh58.schedule()
        self.assertEqual(len(rows),15)
        self.assertEqual(len(set(x['id'] for x in rows)),15)
        seeds={x['seed'] for x in rows}
        self.assertFalse(seeds & {x['seed'] for x in fresh58.sweep55.manifest()})
        self.assertEqual(len(seeds),3)
        for seed in seeds:
            self.assertEqual([r['wind'] for r in rows if r['seed']==seed],list(fresh58.sweep55.WINDS))
        self.assertTrue(all(r['survey_s']>=70 for r in rows if r['vertical']))


if __name__=='__main__':
    unittest.main()
