import unittest

import speed_audit


class SpeedAuditTests(unittest.TestCase):
    def check(self, times=None, values=None):
        data = dict(timestamp=[i*100_000 for i in range(13)] if times is None else times,
                    calibrated_airspeed_m_s=[11.]*13 if values is None else values)
        data['airspeed_source'] = [1]*len(data['timestamp'])
        return speed_audit.samples(data, .1, 1.1)

    def test_inclusive_and_unrounded(self):
        result = self.check(values=[0., 9.1, 9.099999, 20., 20.000001] + [10.]*7 + [0.])
        self.assertEqual((result['count'], result['below'], result['above']), (11, 1, 1))
        self.assertEqual(self.check()['max_gap_ms'], 100.)

    def test_coverage_including_both_edges(self):
        times = [k*100_000 for k in range(13) if k != 6]
        self.assertEqual(self.check(times, [11.]*12)['gaps_over_150ms'], 1)
        for i in (1, 11, 18):
            times = [k*40_000+100_000 for k in range(26) if not i-1 <= k < i+8]
            with self.assertRaises(ValueError):
                self.check(times=times, values=[11.]*len(times))
        with self.assertRaises(ValueError):
            self.check(values=[float('nan')]*13)
        with self.assertRaises(ValueError):
            self.check(times=[500_000]*13)

    def test_source_must_remain_the_simulated_pitot(self):
        data = dict(timestamp=[k*100_000 for k in range(11)],
                    calibrated_airspeed_m_s=[11.]*11, airspeed_source=[1]*10+[2])
        with self.assertRaises(ValueError):
            speed_audit.samples(data, 0, 1)
