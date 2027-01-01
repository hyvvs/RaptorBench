"""Duration, continuity, local privacy and older flight log checks."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import guidance_review as review, observation60 as obs
else:
    import guidance_review as review, observation60 as obs


class Clips(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log = Path(tmp.name)/'guidance.jsonl'
        self.events = [dict(bridge='ACTIVE', sent_s=9000.+i/10, seq=70+i, sweep=200+i,
                            frame=700+i, capture_s=8999.9+i/10, vision='tracking',
                            generation=2, encounter=1,
                            command=dict(state='FOLLOW', distance=59., eas=12.,
                                         track=[2, 1, 1], detail='sensitive'),
                            pose=dict(alt=12000., east=456789., eas=11.),
                            feedback=dict(range_error_m=4., range_uncertainty_m=1.))
                       for i in range(10)]

    def read(self):
        self.log.write_text(''.join(json.dumps(r)+'\n' for r in self.events), encoding='utf-8')
        return review.read(self.log)

    def test_inclusive_minimum_without_fabricated_trailing_time(self):
        a = obs.segments(*self.read(), minimum_s=.9)
        self.assertEqual((a['span_s'],a['qualified_s'],a['count']), (.9,.9,1))
        self.assertEqual(a['clips'][0]['ended'], 'End of active record')
        b = obs.segments(*self.read(), minimum_s=.901)
        self.assertEqual(b['count'], 0)
        self.assertEqual(len(b['clips']), 1)
        self.assertFalse(b['clips'][0]['qualifies'])

    def test_interruption_for_each_key(self):
        for name in ('generation','encounter','track'):
            with self.subTest(key=name):
                self.setUp()
                for r in self.events[5:]:
                    if name == 'track':
                        r['command']['track'] = [2,2,2]
                    else:
                        r[name] = 45
                report = obs.segments(*self.read(), minimum_s=.4)
                self.assertEqual(report['identity_changes'], 1)
                self.assertEqual(report['clips'][0]['ended'], 'Tracking key changed')
                self.assertEqual(report['qualified_s'], .8)
                self.assertEqual(report['count'], 2)

    def test_no_join_over_unreliable_measurement_or_non_follow_activity(self):
        for what,reason in [('weak','Visual interruption'),('uncertain','Uncertainty exceeds band'),
                            ('unknown','Uncertainty missing'),('far','Outside distance band'),
                            ('turn','Diversion')]:
            with self.subTest(what=what):
                self.setUp()
                e = self.events[4]
                if what == 'weak':
                    e['vision'] = 'ambiguous'
                elif what == 'uncertain':
                    e['feedback']['range_uncertainty_m'] = 1.01
                elif what == 'unknown':
                    e['feedback'].pop('range_uncertainty_m')
                elif what == 'far':
                    e['command']['distance'] = 60.1
                else:
                    e['command']['state'] = 'AVOID'
                report = obs.segments(*self.read(), minimum_s=.4)
                self.assertEqual(report['clips'][0]['ended'], reason)
                self.assertEqual([x['duration_s'] for x in report['clips']], [.3,.4])
                self.assertEqual(report['qualified_s'], .4)

    def test_command_scan_or_frame_discontinuity_splits_clips(self):
        for field in ('sent_s','capture_s','seq','sweep','frame','rejection'):
            with self.subTest(field=field):
                self.setUp()
                if field == 'rejection':
                    self.events.insert(5, dict(rejected='sensitive'))
                else:
                    for e in self.events[5:]:
                        e[field] += dict(sent_s=.15,capture_s=.15,seq=1,sweep=1,frame=-1)[field]
                report = obs.segments(*self.read(), minimum_s=.45)
                self.assertEqual(report['clips'][0]['ended'], 'Sample gap')
                self.assertEqual(report['qualified_s'], 0.)
                self.assertEqual(report['gaps'], 1)

    def test_old_log_and_missing_identity_keys(self):
        for r in self.events:
            for field in ('generation','encounter','seq','frame','sweep','capture_s'):
                r.pop(field)
            r['command'].pop('track')
        rows, goal = self.read()
        result = obs.segments(rows, goal, minimum_s=.5)
        self.assertTrue(result['missing_keys'])
        self.assertEqual(result['qualified_s'], .9)
        page = review.render(rows, goal, minimum_s=.5)
        self.assertIn('lack tracking keys', page)
        self.assertNotIn('Aircraft response and timing', page)

    def test_unknown_goal_and_single_sample_do_not_count(self):
        rows, goal = self.read()
        for subset, value in ((rows, None), (rows[:1], goal), ([], goal)):
            self.assertEqual(obs.segments(subset, value, minimum_s=0.)['clips'], [])
        for invalid in (-1, float('nan'), True):
            with self.assertRaises(ValueError):
                obs.segments(rows, goal, minimum_s=invalid)

    def test_health_overview_and_no_free_text(self):
        self.events[1]['feedback'].update(speed_response_s=2.5, response_weight=.6,
                                           measured_acceleration_mps2=-.3)
        self.events[1]['health'] = dict(watchdog=dict(margin_ms=45.2, reason='sensitive'))
        self.events[2]['health'] = dict(watchdog=dict(margin_ms=30.25))
        self.events[2]['command']['track'] = ['<script>', 'sensitive']
        page = review.render(*self.read(), minimum_s=.2)
        for text in ('2.500 s','0.600','-0.300 m/s²','30.250 ms','Tracking key changed'):
            self.assertIn(text, page)
        for text in ('sensitive','<script','456789','12000.0','9000.0','45.200 ms'):
            self.assertNotIn(text, page)


if __name__ == '__main__':
    unittest.main()
