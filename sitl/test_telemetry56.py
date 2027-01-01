"""Offline ULog repeat handling. No SIH process or command output."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import physics55
import sensor_dropout
import telemetry56
import test_faults55
import test_physics55
import test_sensor_dropout
from ulog_timeline import TopicView


def duplicate(data, idx):
    for name in data:
        data[name] = np.insert(data[name], idx, data[name][idx], axis=0)


class View(unittest.TestCase):
    def view(self, **data):
        return TopicView(SimpleNamespace(get_dataset=lambda name: SimpleNamespace(data=data)))

    def test_runs_of_identical_rows_preserve_source(self):
        time = np.array([3,3,3,4,6,6], dtype=np.uint64)
        vector = np.array([[1.,np.nan]]*4 + [[0.,np.nan]]*2)
        view = self.view(timestamp=time, vector=vector)
        out = view.read('sample')
        np.testing.assert_array_equal(out['timestamp'], [3,4,6])
        np.testing.assert_array_equal(out['vector'], vector[[0,3,4]])
        self.assertIs(view.read('sample'), out)
        self.assertEqual(view.removed, {'sample':3})
        self.assertEqual(len(time), 6)

    def test_conflicts_in_every_column_count(self):
        for pairs in ([[5.,np.nan],[np.nan,5.]], [1.,1.+1e-14], [np.nan,0.]):
            with self.subTest(pairs=pairs):
                view = self.view(timestamp=[5,5], value=[1.,1.], unrelated=pairs)
                with self.assertRaisesRegex(ValueError, 'Conflicting.*unrelated'):
                    view.read('sample')
                self.assertEqual(view.removed, {})

    def test_malformed_and_reversed_never_sorted(self):
        for t in (np.array([3,2],dtype=np.uint64), [3,3,2], [1.,1.], [], [4,-1]):
            with self.subTest(t=t), self.assertRaises(ValueError):
                self.view(timestamp=t).read('sample')
        with self.assertRaises(ValueError):
            self.view(timestamp=[2,2], short=[1.]).read('sample')
        duplicate_topic = SimpleNamespace(name='sample', multi_id=0)
        with self.assertRaisesRegex(ValueError,'Ambiguous'):
            TopicView(SimpleNamespace(data_list=[duplicate_topic]*2)).read('sample')


class Evidence(unittest.TestCase):
    def test_repeat_restores_identical_physics_without_extra_weight(self):
        log = test_physics55.Flight()
        before = physics55.analyse(log)
        topics = ('vehicle_status','position_setpoint_triplet','actuator_motors','battery_status')
        for topic in topics:
            duplicate(log.topics[topic].data, 120)
        result = physics55.analyse(log)
        self.assertEqual(result['evidence'],'complete')
        self.assertEqual(result['identical_repeats_removed'],dict.fromkeys(topics,1))
        for key in ('energy','landing','sih'):
            self.assertEqual(before[key],result[key])

    def test_matching_extracted_fields_cannot_hide_a_conflict(self):
        log = test_physics55.Flight()
        topic = log.topics['vehicle_status'].data
        topic['failsafe'] = np.zeros_like(topic['timestamp'])
        duplicate(topic, 190)
        topic['failsafe'][190] = 1
        result = physics55.analyse(log)
        self.assertEqual(result['evidence'],'partial')
        self.assertIsNone(result['energy'])
        self.assertIn('failsafe',result['missing'][0])

    def test_gap_and_dropout_still_incomplete(self):
        log = test_physics55.Flight()
        topic = log.topics['vehicle_status'].data
        for key in topic:
            topic[key] = np.delete(topic[key],np.s_[150:210])
        duplicate(topic, 150)
        log.dropouts = [1]
        result = physics55.analyse(log)
        self.assertEqual(result['evidence'],'partial')
        self.assertIn('PX4 log corruption or dropout',result['missing'])
        self.assertIn('Energy: Missing vehicle status while armed',result['missing'])

    def test_negative_launch_checks_use_only_observable_evidence(self):
        f = test_sensor_dropout.Dropout()
        f.setUp()
        f.stop()
        status = f.data['vehicle_status']
        duplicate(status,1)
        result = sensor_dropout.verify(f.log,f.record)
        self.assertEqual(result['identical_repeats_removed'],{'vehicle_status':1})
        self.assertIs(result['takeoff'],False)
        status['takeoff_time'][2]=1
        with self.assertRaisesRegex(ValueError,'Conflicting'):
            sensor_dropout.verify(f.log,f.record)

    def test_veto_requires_unchanged_ground_state(self):
        f = test_faults55.GroundEvidence()
        f.setUp()
        duplicate(f.truth,20)
        self.assertEqual(f.audit()['identical_repeats_removed'],{'vehicle_local_position_groundtruth':1})
        f.truth['vz'][21]=0.1
        with self.assertRaisesRegex(ValueError,'Conflicting'):
            f.audit()

    def test_archive_digest_required_before_parsing(self):
        with TemporaryDirectory() as root:
            logs = Path(root)/'case-049/trial/log/session'
            logs.mkdir(parents=True)
            (logs/'a.ulg').write_bytes(b'unverified')
            with patch.object(telemetry56.duplicates55, 'read_log') as reader:
                with self.assertRaisesRegex(ValueError,'ULog changed'):
                    telemetry56.inspect(dict(case=dict(id=49),ulog_sha256='0'*64),Path(root))
                reader.assert_not_called()


if __name__ == '__main__':
    unittest.main()
