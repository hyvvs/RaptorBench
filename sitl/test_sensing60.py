"""Verify the compact 6.0 comparison independently of live flight tests."""
import json
from pathlib import Path
import tempfile
import unittest

if __package__:
    from . import sensing60 as study
else:
    import sensing60 as study


class GeometricStudy(unittest.TestCase):
    def test_all_planned_pairs(self):
        results = study.verify()
        for group, n in [('original', 162), ('shifted', 96), ('crossing_4.7', 72)]:
            s = results[group]
            self.assertEqual(s['pairs'], n)
            self.assertEqual(sum(s['changes'].values()), n)
            if group in study.SERIES:
                self.assertEqual(len(s['gained']) - len(s['lost']),
                                 s['after']['outcomes']['complete'] - s['before']['outcomes']['complete'])

    def test_fixture_and_schedules(self):
        old = study.baseline()
        for group in study.SERIES:
            with self.assertRaises(ValueError):
                study.pack(dict(old, **{group: old[group][1:]}))
            with self.assertRaises(ValueError):
                study.pack(dict(old, **{group: [old[group][1], *old[group][1:]]}))
        old['sources']['app/horizon_scan.py'] = 'f' * 64
        with self.assertRaisesRegex(ValueError, 'Different obstacle experiment'):
            study.pack(old)

    def test_archive_rejects_altered_fields_and_unknown_indices(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'changed.json'
            for key in ('1', '259'):
                data = json.loads(study.ARCHIVE.read_bytes())
                diff = data['changes']['shifted'].setdefault(key, {})
                if key == '1':
                    current = diff.get('climbed', study.baseline()['shifted'][0]['climbed'])
                    diff['climbed'] = not current
                path.write_text(study.canonical(data))
                with self.assertRaises(ValueError):
                    study.verify(path)


if __name__ == '__main__':
    unittest.main()
