"""Verify that the exploratory flights stay separate and complete."""
from copy import deepcopy
import unittest
from unittest.mock import patch

if __package__:
    from . import development61 as study
else:
    import development61 as study


class Development(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = study.audit()

    def test_complete_record(self):
        s = self.data['summary']
        self.assertEqual(len(study.logset(self.data)), 254)
        self.assertEqual((s['pilots']['attempts'], s['pilots']['verified']), (66, 53))
        self.assertEqual(s['batches']['m']['verified'], 10)
        self.assertEqual(s['preflight']['failed'], list(range(471, 521)))
        self.assertEqual(s['probes']['probe61']['failed'], [66])
        self.assertEqual(s['probes']['probe61b']['passed'], 3)
        self.assertEqual(self.data['probes']['probe61'][0]['id'], 20)
        self.assertEqual(self.data['speed20']['cases'][0]['case'], 1)

    def test_no_missing_or_duplicate_attempt(self):
        data = deepcopy(self.data)
        data['preflight'].pop()
        with self.assertRaisesRegex(ValueError, 'development log'):
            study.logset(data)
        data = deepcopy(self.data)
        data['crossings']['a'][0]['ulog_sha256'] = data['preflight'][0]['ulog_sha256']
        with self.assertRaisesRegex(ValueError, 'development log'):
            study.logset(data)

    def test_changes_to_test_conditions_are_rejected(self):
        data = deepcopy(self.data)
        data['config20']['repetition'] = 1
        with self.assertRaisesRegex(ValueError, 'case 20'):
            study.summarize(data)
        data = deepcopy(self.data)
        data['crossings']['m'][0]['uncertainty_m'] = .25
        with self.assertRaisesRegex(ValueError, 'pilot record'):
            study.summarize(data)

    def test_joint_rejects_reuse_across_the_two_studies(self):
        used = next(iter(study.logset(self.data)))
        for campaign, crossings in [([{'ulog_sha256': used}], set()), ([], {used})]:
            with patch.object(study, 'audit', return_value=self.data), \
                    patch.object(study.trials61, 'audit'), \
                    patch.object(study.trials61, 'joint'), \
                    patch.object(study.trials61, 'logset', return_value=crossings), \
                    patch.object(study.main, 'load_rows', return_value=campaign), \
                    self.assertRaisesRegex(ValueError, 'Development flight reused'):
                study.joint()


if __name__ == '__main__':
    unittest.main()
