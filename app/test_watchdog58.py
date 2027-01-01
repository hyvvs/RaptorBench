"""Fault injection at the survey transmission boundary, no aircraft required."""
import json
import math
import sys
import unittest
from types import SimpleNamespace as NS

if __package__:
    from . import flight_input, flight_health, test_integrated_session as sessions, watchdog58
else:
    import flight_input, flight_health, test_integrated_session as sessions, watchdog58


class Timing(unittest.TestCase):
    def setUp(self):
        self.pilot = NS(link=NS(seen={}))
        self.c = NS(seq=0, sent=None, received=0.)
        self.watch = flight_health.LinkWatch(flight_input._TIMES)
        self.step(0)

    def step(self, n, *, delay=0, source='ATTITUDE'):
        self.now = 200.+n*.1
        self.c.seq = n
        self.c.received = self.now
        self.c.sent = (200.+(n-1)*.1) if n else None
        for index, name in enumerate(flight_input._TIMES, 1):
            # Two independent receipt timelines. Their boot epochs need not
            # have the same numerical origin as the companion's clock.
            boot = 420000 + 100*n - (delay if name == source else 0)
            self.pilot.link.seen[name] = self.now-.02, n*10+index, NS(time_boot_ms=boot)

    def review(self, response=.35):
        self.watch.check(self.pilot, self.c, self.now, self.now-.08, response)
        return self.watch.report

    def test_deadlines_include_all_existing_required_topics(self):
        for kind, budget in flight_input._TIMES.items():
            for bad in (None, float('nan'), self.now-budget-.001, self.now+.001):
                with self.subTest(kind=kind, stamp=bad):
                    self.setUp()
                    self.pilot.link.seen[kind] = bad, 1, NS(time_boot_ms=0)
                    with self.assertRaisesRegex(ValueError, kind):
                        self.review()
                    self.assertEqual(self.watch.report['state'], 'stop')

    def test_steady_relative_offset_and_same_message_do_not_simulate_new_data(self):
        a = self.review()
        self.assertEqual(a['extra_delay_ms']['GLOBAL_POSITION_INT'], 0.)
        self.step(1)
        # Reuse the original counter regardless of topic dictionary order.
        self.pilot.link.seen['ATTITUDE'] = (199.98, list(flight_input._TIMES).index('ATTITUDE')+1,
                                              NS(time_boot_ms=420000))
        self.assertEqual(self.review()['extra_delay_ms']['ATTITUDE'], 0.)
        self.step(2)
        b = self.review()
        self.assertEqual(b['extra_delay_ms']['ATTITUDE'], 0.)
        self.assertIsNot(a, b)

    def test_recent_receipt_cannot_clear_old_source_time(self):
        for kind in ('ATTITUDE', 'GLOBAL_POSITION_INT'):
            with self.subTest(kind=kind):
                self.setUp()
                self.review()
                # A continuous series of fresh arrivals with slower source
                # advancement accumulates latency. Each frame is individually
                # inside the existing source and receipt checks.
                for i in range(1, 5):
                    self.step(i, delay=80*i, source=kind)
                    result = self.review()
                self.assertEqual(result['extra_delay_ms'][kind], 320.)
                self.assertEqual(result['tight'], [kind])
                self.assertEqual(result['limiting'], kind)
                self.assertAlmostEqual(result['margin_ms'], 10.)
                self.step(5, delay=335, source=kind)
                with self.assertRaisesRegex(ValueError, kind):
                    self.review()
                self.step(5)
                with self.assertRaisesRegex(ValueError, kind):
                    self.review()

    def test_counter_rewrite_and_reversed_source_fail(self):
        for count, boot in ((6, 420001), (1, 420100), (16, 420000), (16, 419999), (16, None)):
            with self.subTest(count=count, boot=boot):
                self.setUp()
                self.review()
                self.step(1)
                self.pilot.link.seen['ATTITUDE'] = 200.08, count, NS(time_boot_ms=boot)
                with self.assertRaisesRegex(ValueError, 'ATTITUDE'):
                    self.review()

    def test_tighter_configured_response_applies_to_delayed_source(self):
        self.review()
        for i in range(1, 4):
            self.step(i, delay=80*i)
            self.review()
        self.step(4, delay=260)
        with self.assertRaisesRegex(ValueError, 'ATTITUDE'):
            self.review(response=.25)

    def test_sequence_and_bridge_deadlines(self):
        for field, value in (('sent', 199.85), ('sent', 199.99), ('sent', math.inf),
                             ('received', 199.7), ('received', 200.2), ('seq', 2)):
            with self.subTest(field=field):
                self.setUp()
                self.review()
                self.step(1)
                setattr(self.c, field, value)
                with self.assertRaises(ValueError):
                    self.review()

    def test_clock_or_budget_reversal_latches(self):
        for now, budget in ((199.5, .35), (200.1, 0), (200.1, math.nan), (math.inf, .35)):
            with self.subTest(now=now, budget=budget):
                self.setUp()
                self.review()
                self.step(1)
                self.now = now
                with self.assertRaisesRegex(ValueError, 'clock or response'):
                    self.review(budget)

    def test_missing_link_does_not_bypass_checks(self):
        self.pilot = NS()
        with self.assertRaisesRegex(ValueError, 'No MAVLink observations'):
            self.review()


@unittest.skipUnless(sys.platform.startswith('linux'), 'Linux external mode socket')
class SurveyBoundary(unittest.TestCase):
    def setUp(self):
        self.run = sessions.Commands()
        self.run.setUp()
        self.addCleanup(self.run.doCleanups)

    def rows(self):
        return list(map(json.loads, self.run.log.getvalue().splitlines()))

    def test_stalled_clock_stops_output_and_rejects_later_refresh(self):
        r = self.run
        r.driver.tick()
        r.packet()
        initial = r.pilot.link.seen['ATTITUDE'][2].time_boot_ms
        r.frame(1)
        r.pilot.link.seen['ATTITUDE'][2].time_boot_ms = initial
        with self.assertRaisesRegex(ValueError, 'ATTITUDE'):
            r.driver.tick()
        r.silent()
        r.frame(2)
        with self.assertRaisesRegex(ValueError, 'ATTITUDE'):
            r.driver.tick()
        r.silent()
        self.assertEqual(r.c.seq, 1)
        rows = self.rows()
        self.assertEqual(rows[1]['watchdog_fault']['state'], 'stop')
        self.assertNotIn('seq', rows[1])
        summary = watchdog58.summarize(rows)
        self.assertTrue(summary['watchdog_stop'])
        self.assertEqual(summary['transmissions'], 1)
        with self.assertRaisesRegex(ValueError, 'after watchdog stop'):
            watchdog58.summarize(rows+[rows[0]])

    def test_tight_heartbeat_recovers_without_reusing_a_command(self):
        r = self.run
        r.frame(0)
        old = r.pilot.link.seen['HEARTBEAT']
        r.pilot.link.seen['HEARTBEAT'] = r.now-1.5, *old[1:]
        r.driver.tick()
        r.packet()
        r.frame(1)
        r.driver.tick()
        r.packet()
        r.silent()
        a, b = self.rows()
        self.assertEqual(a['health']['watchdog']['tight'], ['HEARTBEAT'])
        self.assertEqual(b['health']['watchdog']['state'], 'within')
        summary = watchdog58.summarize([a,b])
        self.assertEqual(summary['tight_reviews'], 1)
        self.assertEqual(summary['tight_by_stream'], {'HEARTBEAT':1})
        self.assertEqual(summary['transmissions'], 2)
        self.assertAlmostEqual(summary['minimum_margin_ms'], 100.)
        self.assertNotIn('pose', json.dumps(summary))
        with self.assertRaisesRegex(ValueError, 'sequence'):
            watchdog58.summarize([b])
        a['health']['watchdog']['margin_ms'] = float('nan')
        with self.assertRaisesRegex(ValueError, 'Invalid'):
            watchdog58.summarize([a])

    def test_legacy_and_empty_logs_do_not_imply_observed_margin(self):
        summary = watchdog58.summarize([dict(seq=1, sent_s=1., bridge='ACTIVE')])
        self.assertEqual(summary['missing_reports'], 1)
        self.assertIsNone(summary['minimum_margin_ms'])
        self.assertIsNone(watchdog58.summarize([])['last_reviewed_seq'])


if __name__ == '__main__':
    unittest.main()
