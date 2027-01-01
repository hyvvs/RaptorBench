"""Reproduce the paired sensor controls from stored seeds."""
import json
from pathlib import Path
import unittest

import numpy as np

if __package__:
    from . import lidar56
else:
    import lidar56


class Replay(unittest.TestCase):
    def test_artifact_and_control_counts(self):
        results = lidar56.compare()
        rows = results.pop('rows')
        saved = Path(__file__).with_name('lidar56.json')
        self.assertEqual(results, json.loads(saved.read_text()))
        self.assertEqual(len(rows),312)
        self.assertEqual(len({(r['scene'],r['seed']) for r in rows}),312)
        for r in rows:
            scene = r['scene']
            if scene in lidar56.STATIC:
                self.assertLessEqual(r['revised_m'],r['original_m'])
                self.assertEqual(r['original_limited'],scene=='direct')
                self.assertEqual(r['centre_veto'],scene in ('partial','partial_tagged','aligned_opening'))
                self.assertEqual(r['revised_limited'],r['original_limited'] or r['centre_veto'])
                if scene=='between_beams':
                    self.assertEqual((r['intersections'],r['returns']),(0,0))
            else:
                self.assertEqual(r['original_crossing'],scene=='continuous')
                self.assertEqual(r['revised_crossing'],scene in ('intermittent','continuous'))
                if scene=='intermittent':
                    self.assertEqual(r['echoes'],4)
                if scene=='ambiguous':
                    self.assertEqual(r['echoes'],5)

    def test_indistinguishable_controls(self):
        for seed,weather in enumerate(lidar56.fixture.WEATHER):
            for hazard,control in [('partial','aligned_opening'),('between_beams','clear')]:
                a, *_ = lidar56._wire(seed,hazard,weather)
                b, *_ = lidar56._wire(seed,control,weather)
                np.testing.assert_array_equal(a.flu,b.flu)
                np.testing.assert_array_equal(a.tags,b.tags)
