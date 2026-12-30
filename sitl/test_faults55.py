"""Checks for the seeded ground tests. These fixtures never start PX4."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

import faults55 as f


class GroundMatrix(unittest.TestCase):
    def test_seeded_ground_cases(self):
        for group, n, variants in (('sensor', 75, 4), ('link', 50, 5), ('power', 50, 5)):
            designs = {}
            for i in range(1, n+1):
                case = dict(group=group, index=i, seed=500+i)
                row = f.plan(case)
                self.assertEqual(row, f.plan(case))
                delay = row['delay_s']
                self.assertTrue(0 < delay < (1.65 if group == 'sensor' else 1.2))
                designs.setdefault(row['fault'], set()).add(delay)
            self.assertEqual(len(designs), variants)
            self.assertEqual(sum(map(len, designs.values())), n)

    def test_unknown_cases_never_launch(self):
        case = dict(group='power', index=50, seed=42, sim_speed=6)
        with TemporaryDirectory() as d:
            root = Path(d)
            for bad in (dict(group='other'), dict(index=51), dict(seed=-1),
                        dict(sim_speed=float('nan')), dict(index=True)):
                with self.assertRaises(ValueError):
                    f.run(root, root, case | bad, 4)
            for instance in (0, 91, True):
                with self.assertRaises(ValueError):
                    f.run(root, root, case, instance)
            (root/'log').mkdir()
            with self.assertRaisesRegex(ValueError, 'new ground test'):
                f.run(root, root, case, 1)


class GroundEvidence(unittest.TestCase):
    def setUp(self):
        times = np.arange(0, 4_000_000, 50_000)
        ones, zeros = np.ones_like(times), np.zeros_like(times)
        self.status = dict(timestamp=times, arming_state=ones.copy(), takeoff_time=zeros.copy(),
                           pre_flight_checks_pass=ones.copy())
        self.land = dict(timestamp=times, landed=ones.copy())
        self.truth = dict(timestamp=times, **{k: zeros.astype(float) for k in ('vx','vy','vz','z')})
        sources = dict(vehicle_status=self.status, vehicle_land_detected=self.land,
                       vehicle_local_position_groundtruth=self.truth)
        self.log = SimpleNamespace(dropouts=[], logged_messages=[], data_list=[],
                                   get_dataset=lambda name: SimpleNamespace(data=sources[name]))

    def audit(self):
        return f._ground_log(self.log, 1.5, 2.2)

    def test_still_and_disarmed(self):
        self.assertIs(self.audit()['takeoff'], False)
        for data, key, bad in ((self.land, 'landed', 0), (self.status, 'arming_state', 2),
                               (self.status, 'pre_flight_checks_pass', 0),
                               (self.status, 'takeoff_time', 1), (self.truth, 'z', .02),
                               (self.truth, 'vy', .11), (self.truth, 'vz', np.nan)):
            original = data[key][30]
            data[key][30] = bad
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.audit()
            data[key][30] = original

    def test_missing_coverage(self):
        for data in (self.truth, self.status, self.land):
            times = data['timestamp']
            for partial in (times[40:], times[:40], np.delete(times, np.s_[10:45])):
                data['timestamp'] = partial
                with self.assertRaisesRegex(ValueError, 'Missing ground evidence'):
                    self.audit()
            data['timestamp'] = times
        self.log.dropouts.append(1)
        with self.assertRaises(ValueError):
            self.audit()

    def test_command_or_release_fails_even_without_movement(self):
        self.log.logged_messages = [SimpleNamespace(message='RB_SIH_RELEASE WITHHELD')]
        with self.assertRaisesRegex(ValueError, 'Release'):
            self.audit()
        self.log.logged_messages.clear()
        for cmd in (22, 176, 300, 400):
            self.log.data_list = [SimpleNamespace(name='vehicle_command', data=dict(command=[cmd]))]
            with self.assertRaisesRegex(ValueError, 'command'):
                self.audit()
