"""Verify separation of exploratory flights and reject inconsistent turn evidence."""
from copy import deepcopy
import math
import unittest

if __package__:
    from . import arrival62 as arrival, development62 as dev
else:
    import arrival62 as arrival, development62 as dev


class TurnEvidence(unittest.TestCase):
    def setUp(self):
        self.data = dev.read(dev.trials.previous.REPEATS)
        self.details = {k: [] for k in dev.trials.logset(self.data)}
        requests = [dict(state='AVOID', t=i*.1, course=c) for i, c in
                    enumerate([.003, math.tau-.001, 0., math.tau])]
        self.key = next(iter(self.details))
        self.details[self.key] = [dict(requests=requests, remaining_s=.25, offset_s=.7)]

    def test_exact_held_course_with_wrap(self):
        self.assertEqual(arrival.validate(self.data, self.details),
                         dict(held_requests=1, held_flights=1))

    def test_no_missing_flight(self):
        self.details.pop(self.key)
        with self.assertRaisesRegex(ValueError, 'Missing turn evidence'):
            arrival.validate(self.data, self.details)

    def test_no_substitute_or_interrupted_turn(self):
        for i, change in [(2, dict(course=.001)), (0, dict(course=.02)),
                          (1, dict(state='FOLLOW')), (3, dict(t=.4))]:
            with self.subTest(i=i, change=change), self.assertRaises(ValueError):
                altered = deepcopy(self.details)
                altered[self.key][0]['requests'][i].update(change)
                arrival.validate(self.data, altered)

    def test_no_extra_credit(self):
        for delay in (.249, .35, float('nan')):
            self.details[self.key][0]['remaining_s'] = delay
            with self.assertRaisesRegex(ValueError, 'Invalid continuing turn'):
                arrival.validate(self.data, self.details)


class DevelopmentEvidence(unittest.TestCase):
    def test_development_manifest_and_summary(self):
        data = dev.read(dev.FILE)
        self.assertEqual(len(dev.logset(data)), 38)
        self.assertEqual(dev.verify()['final_candidates'], ['o', 'p', 'q'])
        del data['crossings']['a']
        with self.assertRaisesRegex(ValueError, 'Pilot manifest'):
            dev.summarize(data)

    def test_no_duplicate_between_studies(self):
        data = dev.read(dev.FILE)
        data['focused'][0]['ulog_sha256'] = data['crossings']['a'][0]['ulog_sha256']
        with self.assertRaisesRegex(ValueError, 'Reused or missing'):
            dev.logset(data)


class FailureEvidence(unittest.TestCase):
    def setUp(self):
        if __package__:
            from . import failures62
        else:
            import failures62
        self.verify = failures62.verify
        matched = dict(ulog_sha256='a'*64, landed=True,
                       problem='Conflicting position_setpoint_triplet timestamp in current.alt at 900 us')
        self.rows = [dict(id=10, outcome='FAIL', **matched), dict(id=11, outcome='PASS')]
        self.items = {'10': dict(triplets=[dict(time_us=900, changed=['current.alt'])], **matched)}

    def test_requires_matching_conflict(self):
        self.assertEqual(self.verify(self.rows, self.items)['failed'], [10])
        for pair in [dict(time_us=800, changed=['current.alt']), dict(time_us=900, changed=[])]:
            self.items['10']['triplets'] = [pair]
            with self.assertRaisesRegex(ValueError, 'No matching PX4 conflict'):
                self.verify(self.rows, self.items)

    def test_no_dropped_or_substituted_failures(self):
        with self.assertRaisesRegex(ValueError, 'Inconsistent failure list'):
            self.verify(self.rows, {})
        for updates in [dict(landed=False), dict(problem=''), dict(ulog_sha256='b'*64)]:
            with self.assertRaisesRegex(ValueError, 'Different case'):
                self.verify(self.rows, {'10': dict(self.items['10'], **updates)})


class SupplementaryTests(unittest.TestCase):
    def setUp(self):
        if __package__:
            from . import followup62
        else:
            import followup62
        self.audit = followup62
        self.row = dict(mission=[[10, 2, -1], [20, 2, -1], [30, 3, 2]],
                        setpoints_us=[10, 30, 40], next_type=[5, 4, 5], current_type=[2, 2, 4])

    def test_marker_suppressed_only_at_transition(self):
        self.audit.check_transition(self.row)
        for times in [[10, 20, 30, 40], [10, 20, 40], [10, 25, 30, 40], [10, 40]]:
            with self.subTest(times=times), self.assertRaises(ValueError):
                self.audit.check_transition(dict(self.row, setpoints_us=times))

    def test_approach_preserved(self):
        with self.assertRaises(ValueError):
            self.audit.check_transition(dict(self.row, next_type=[5, 5, 5]))


class AdditionalCrossings(unittest.TestCase):
    def setUp(self):
        if __package__:
            from . import rollout62
        else:
            import rollout62
        self.audit = rollout62
        self.data = rollout62.read(rollout62.FILE)

    def test_all_new_identifiers_and_matching_controller(self):
        result = self.audit.summarize(self.data)
        self.assertEqual(self.data['summary'], result)
        self.assertEqual(result['overall']['attempts'], 30)
        self.data['modules'][self.audit.extra.MODULE] = self.audit.read(self.audit.extra.FILE)['base']
        with self.assertRaisesRegex(ValueError, 'Unexpected controller'):
            self.audit.summarize(self.data)

    def test_primary_flight_cannot_count_again(self):
        first = self.audit.direct.audit()['crossings']['cross1'][0]
        self.data['crossings']['cross1'][0]['ulog_sha256'] = first['ulog_sha256']
        with self.assertRaisesRegex(ValueError, 'Reused PX4 evidence'):
            self.audit.summarize(self.data)
