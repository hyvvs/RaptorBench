"""Deadline replay and recorded timing integrity tests. No PX4 process."""
import json
import sys
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import deadline58 as d
else:
    import deadline58 as d


class Deadlines(unittest.TestCase):
    def test_examples_reproduce_and_refuse_for_expected_reason(self):
        actual=d.run()
        self.assertEqual(json.loads(json.dumps(actual)),json.loads((d.HERE/'deadline58.json').read_text()))
        self.assertEqual(len(actual['examples']),10)
        faults=actual['examples'][3:]
        errors=['did not settle']*4+['Airspeed 99.000','backlog','clock reversed']
        for item,why in zip(faults,errors):
            self.assertIn(why,item['reason'])
        self.assertEqual(faults[1]['trace']['read_ns'],21_000_000)
        self.assertEqual(faults[2]['trace']['decode_ns'],21_000_000)
        self.assertEqual(faults[3]['trace']['superseded'],8)

    def test_exact_tick_and_elapsed_time(self):
        self.assertGreater(44.020-44.,.020)
        x=d.exercise('tick')
        self.assertEqual(x['outcome'],'reviewed')
        self.assertEqual(x['trace']['elapsed_ns'],d.LIMIT)
        self.assertEqual(x['trace']['reviews'],2)
        self.assertEqual(x['trace']['packets'],2)
        self.assertEqual(x['eas'],16.)
        excess=d.exercise('edge',late_ns=1)
        self.assertEqual(excess['outcome'],'refused')
        self.assertEqual(excess['trace']['elapsed_ns'],d.LIMIT+1)

    def trace(self,report):
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/'sortie.jsonl'
            path.write_text('{}\n'+json.dumps(dict(sent_s=1.,health=dict(settle=report)))+'\n')
            return d.review_trace(path)

    def test_missing_or_changed_telemetry(self):
        t=d.exercise('tick')['trace']
        r=self.trace(t)
        self.assertEqual((r['sent'],r['reviewed_again'],r['at_deadline']),(1,1,1))
        for bad in [None,dict(t,superseded=2),dict(t,arrivals=[]),
                    dict(t,elapsed_ns=d.LIMIT+1),dict(t,read_ns=1.5),
                    dict(t,decode_ns=d.LIMIT),dict(t,arrivals=t['arrivals'][::-1])]:
            with self.assertRaises(ValueError):
                self.trace(bad)

    def test_arrival_history_has_a_bound(self):
        with patch.object(sys, 'path', [str(d.HERE.parent/'app'),*sys.path]):
            import flight_input
        timer=flight_input._ReviewTiming(.020)
        for i in range(40):
            stamp=timer.now()
            timer.read(stamp,stamp,50,50,1)
        self.assertEqual((len(timer.arrivals),timer.reads),(32,40))


if __name__=='__main__':
    unittest.main()
