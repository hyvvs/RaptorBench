"""Offline tests with synthetic parsed rows and a temporary campaign directory."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import duplicates55 as diagnostic


def topic(name, instance=0, **fields):
    return SimpleNamespace(name=name, multi_id=instance, data=fields)


def log(*topics):
    return SimpleNamespace(data_list=list(topics), dropouts=[], file_corruption=False)


class TimestampAudit(unittest.TestCase):
    def test_compare_every_field_with_matching_nans(self):
        data = dict(timestamp=np.array([5, 5, 5, 3, 3, 9], dtype=np.uint64),
                    vector=[[1., np.nan], [1., np.nan], [np.nan, 1.],
                            [0., 0.], [0., 0.], [1., 0.]],
                    unrelated=[10, 10, 10, 11, 12, 12])
        report = diagnostic.timestamps(data)
        self.assertEqual(report['same_timestamp'], 3)
        self.assertEqual(report['identical'], 1)
        self.assertEqual(report['conflicting'], 2)
        self.assertEqual(report['reversed'], 1)
        self.assertEqual([x['changed_fields'] for x in report['repeat_examples']],
                         [[], ['vector'], ['unrelated']])
        self.assertEqual(report['reversal_examples'], [dict(index=3, previous_us=5, timestamp_us=3)])
        json.dumps(report, allow_nan=False)

    def test_count_all_rows_even_when_examples_are_capped(self):
        data = dict(timestamp=[10]*12, scalar=[np.nan]*12)
        self.assertEqual(diagnostic.timestamps(data)['identical'], 11)
        with self.assertRaises(ValueError):
            diagnostic.timestamps(dict(timestamp=[10, 10], scalar=[1]))

    def test_recorded_states_and_nonzero_instance(self):
        status = topic('vehicle_status', timestamp=[1, 2, 2, 4], arming_state=[1, 2, 2, 1],
                       takeoff_time=[0, 0, 0, 0], failsafe=[0, 0, 0, 1])
        secondary = topic('vehicle_status', 1, timestamp=[1, 2], arming_state=[2, 2])
        land = topic('vehicle_land_detected', timestamp=[1, 2], landed=[1, 1])
        report = diagnostic.inspect(log(status, secondary, land))
        self.assertEqual(report['topics']['vehicle_status']['identical'], 1)
        self.assertEqual(report['arming_transitions'], [
            dict(timestamp_us=2, previous=1, current=2), dict(timestamp_us=4, previous=2, current=1)])
        self.assertTrue(report['failsafe_reported'])
        self.assertIs(report['takeoff_time_nonzero'], False)
        self.assertIs(report['all_landed_samples'], True)
        status.data['takeoff_time'][-1] = 4
        self.assertIs(diagnostic.inspect(log(status))['takeoff_time_nonzero'], True)

    def test_missing_is_unknown(self):
        report = diagnostic.inspect(log())
        self.assertIn('vehicle_status', report['missing_topics'])
        for key in ('initial_arming_state', 'last_arming_state', 'arming_transitions',
                    'takeoff_time_nonzero', 'all_landed_samples', 'failsafe_reported'):
            self.assertIsNone(report[key])

    def test_multiple_instance_zero_streams_cannot_hide_a_repeat(self):
        first = topic('vehicle_status', timestamp=[1, 1])
        second = topic('vehicle_status', timestamp=[2, 3])
        with self.assertRaisesRegex(ValueError, 'Ambiguous instance'):
            diagnostic.inspect(log(first, second))


class CampaignAudit(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.cases = diagnostic.manifest()

    def record(self, number, outcome='FAIL', raw=b'ulog'):
        folder = self.root / f'case-{number:03d}'
        logs = folder / 'trial/log/session'
        logs.mkdir(parents=True)
        record = dict(case=self.cases[number-1], outcome=outcome, problem='original failure')
        if raw is not None:
            (logs / 'example.ulg').write_bytes(raw)
            record['ulog_sha256'] = hashlib.sha256(raw).hexdigest()
        path = folder / 'record.json'
        path.write_text(json.dumps(record))
        return path

    def test_skip_success_and_flight_preserve_failures(self):
        self.record(346, 'PASS')
        self.record(662)
        paths = [self.record(i, raw=str(i).encode()) for i in (381, 421, 471)]
        before = [p.read_bytes() for p in paths]
        status = topic('vehicle_status', timestamp=[1, 1], arming_state=[1, 1])
        with patch.object(diagnostic, 'read_log', return_value=log(status)) as reader:
            report = diagnostic.audit(self.root)
        self.assertEqual([c.args[0] for c in reader.call_args_list], [b'381', b'421', b'471'])
        self.assertEqual(report['inspected'], 3)
        self.assertEqual(report['totals']['identical'], 3)
        self.assertEqual(set(report['summary']), {'ground'})
        self.assertEqual(report['summary']['ground']['records_with_repeats'], 3)
        self.assertEqual([r['original_outcome'] for r in report['cases']], ['FAIL']*3)
        self.assertEqual([p.read_bytes() for p in paths], before)
        self.assertEqual(len(report['missing_record_ids']), 171)

    def test_unavailable_or_mismatched_logs_are_never_parsed(self):
        self.record(381, raw=None)
        second = self.record(385)
        (second.parent / 'trial/log/session/second.ulg').write_bytes(b'extra')
        third = self.record(388)
        (third.parent / 'trial/log/session/example.ulg').write_bytes(b'changed')
        with patch.object(diagnostic, 'read_log') as reader:
            report = diagnostic.audit(self.root)
        reader.assert_not_called()
        self.assertEqual(report['failed_records'], 3)
        self.assertEqual(report['inspected'], 0)
        summary = report['summary']['ground']
        self.assertEqual(summary['missing_ulogs'], 1)
        self.assertEqual(summary['ambiguous_ulogs'], 1)
        self.assertEqual(summary['unverified_ulogs'], 1)
        self.assertTrue(all('unavailable' in row and not row['hash_verified']
                            for row in report['cases']))

    def test_expanded_scope_counts_records_once_per_category(self):
        self.record(1, raw=b'regression')
        self.record(46, raw=b'flight')
        self.record(381, raw=b'ground')
        self.record(421, raw=None)
        self.record(662, raw=None)
        self.record(900, outcome='PASS')
        status = topic('vehicle_status', timestamp=[1, 2, 2, 3], arming_state=[1, 2, 2, 1])
        actuator = topic('actuator_motors', timestamp=[3, 3, 3, 2], control=[1, 1, 2, 2])
        with patch.object(diagnostic, 'read_log', return_value=log(status, actuator)) as reader:
            report = diagnostic.audit(self.root, all_failures=True)
        self.assertEqual([c.args[0] for c in reader.call_args_list], [b'flight', b'ground'])
        self.assertEqual([r['id'] for r in report['cases']], [46, 381, 421, 662])
        ground, flight = (report['summary'][k] for k in ('ground', 'flight'))
        self.assertEqual(ground['scheduled'], 175)
        self.assertEqual(flight['scheduled'], 680)
        self.assertEqual(len(report['missing_record_ids']), 850)
        self.assertEqual(report['totals']['same_timestamp'], 4)
        for summary in (ground, flight):
            self.assertEqual(summary['missing_ulogs'], 1)
            self.assertEqual(summary['records_with_repeats'], 1)
            self.assertEqual(summary['records_with_status_repeats'], 1)
            self.assertEqual(summary['records_with_identical_repeats'], 1)
        self.assertEqual(ground['records_with_conflicts'], 0)
        self.assertEqual(ground['records_with_reversals'], 0)
        self.assertEqual(flight['records_with_conflicts'], 1)
        self.assertEqual(flight['records_with_reversals'], 1)

    def test_wrong_seed_is_rejected(self):
        path = self.record(381)
        row = json.loads(path.read_text())
        row['case']['seed'] += 1
        path.write_text(json.dumps(row))
        with self.assertRaisesRegex(ValueError, 'Unexpected ground record'):
            diagnostic.audit(self.root)

    def test_parser_error_preserves_other_diagnostics(self):
        self.record(381, raw=b'malformed')
        self.record(385, raw=b'retained')
        with patch.object(diagnostic, 'read_log', side_effect=[ValueError('bad log'), log()]):
            report = diagnostic.audit(self.root)
        first, second = report['cases']
        self.assertEqual(report['inspected'], 1)
        self.assertEqual(report['summary']['ground']['unreadable_ulogs'], 1)
        self.assertTrue(first['hash_verified'])
        self.assertIn('bad log', first['unavailable'])
        self.assertEqual(second['missing_topics'], list(diagnostic.TOPICS))
