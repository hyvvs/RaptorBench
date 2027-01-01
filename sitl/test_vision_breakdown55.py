import csv
import io
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.resolve()))
import vision_breakdown55 as report


CLIP = dict(id=1, source='synthetic path', weather='rain', environment='forest',
            behaviour='soar', challenge='passing', rendered=2, objects=1, matches=1,
            false_detections=0, reference_crop_estimates=1, reference_crop_mae_m=0)


def markdown(*rows):
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=CLIP.keys())
    writer.writeheader()
    writer.writerows(rows)
    stream.seek(0)
    return report.render(report.read_clips(stream))


class Breakdown(unittest.TestCase):
    def test_pooled_counts_and_estimate_weighting(self):
        second = dict(CLIP, id=2, weather='fog', objects=9, matches=2, false_detections=3,
                      reference_crop_estimates=3, reference_crop_mae_m=2)
        text = markdown(CLIP, second)
        pooled = '| 2 | 4 | 10 | 3 | 3 | 30.00% | 50.00% | 4 | 40.00% | 1.5000 |'
        for key in ('Overall | All', 'Environment | forest', 'Challenge | passing', 'Behaviour | soar'):
            self.assertIn(f'| {key} {pooled}', text)
        self.assertIn('| Weather | fog | 1 | 2 | 9 | 2 | 3 | 22.22% | 40.00%', text)
        self.assertIn('| Weather | rain | 1 | 2 | 1 | 1 | 0 | 100.00% | 100.00% | 1 | 100.00% | 0.0000 |', text)

    def test_same_id_across_sources_and_zero_denominators(self):
        flight = dict(CLIP, source='PX4 samples', behaviour='dive', objects=0,
                      matches=0, reference_crop_estimates=0, reference_crop_mae_m=None)
        generated, px4 = markdown(CLIP, flight).split('## Flight-derived PX4 samples')
        self.assertIn('| Behaviour | soar |', generated)
        self.assertNotIn('Behaviour', px4)
        self.assertNotIn('dive', px4)
        self.assertIn('| Overall | All | 1 | 2 | 0 | 0 | 0 | — | — | 0 | — | — |', px4)
        self.assertIn('| 0 | 0 | 2 | — | 0.00% |', markdown(dict(flight, false_detections=2)))
        self.assertIn('| 1 | 0 | 0 | 0.00% | — |', markdown(dict(CLIP, matches=0)))

    def test_missing_data(self):
        self.assertEqual(markdown().count('No clips'), 2)
        text = markdown(CLIP, dict(CLIP, id=2, weather='', challenge='a|b', reference_crop_mae_m=None))
        self.assertIn('| Weather | Unknown |', text)
        self.assertIn('| Challenge | a&#124;b |', text)
        self.assertIn('| 2 | 100.00% | — |', text)

    def test_invalid_input(self):
        with self.assertRaises(ValueError):
            report.read_clips(io.StringIO('id,source\n'))
        with self.assertRaises(ValueError):
            markdown(CLIP, CLIP)
        for field, value in (('matches', 2), ('matches', -1), ('false_detections', 1.5),
                             ('objects', None), ('source', 'other'), ('reference_crop_estimates', 2),
                             ('reference_crop_mae_m', 'nan'), ('reference_crop_mae_m', -1)):
            with self.subTest(field=field, value=value), self.assertRaisesRegex(ValueError, 'Line 2'):
                markdown(dict(CLIP, **{field: value}))
