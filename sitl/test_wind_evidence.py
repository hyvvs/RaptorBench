"""Cross-check public SIH summaries. No logs, hardware or network required."""
from collections import Counter
import itertools
import json
from pathlib import Path
from statistics import mean, median
import unittest

import campaign
import wind_plot
import lateral_exercise
from sensor_dropout import FAULTS
from startup_health import STREAMS


HERE=Path(__file__).resolve().parent


def read(name):
    return json.loads((HERE/(name+'.json')).read_text())


class Evidence(unittest.TestCase):
    def test_primary_matrix_and_plot(self):
        report=read('wind53')
        counts=Counter((r['mode'],r['wind']) for r in report['attempt_records'])
        self.assertEqual(counts,Counter(itertools.product(campaign.MODES,campaign.PROFILES)))
        self.assertEqual(wind_plot.render(report,read('landings52'))+'\n',
                         (HERE/'wind53.svg').read_text())

    def test_failure_retention_and_evidence(self):
        seen=set()
        ids=set()
        for name in ('development53','wind53','repeats53','candidate53','confirmation53'):
            report=read(name)
            trials=report['attempt_records']
            passed=[t for t in trials if t['outcome']=='PASS']
            self.assertEqual(len(trials),report['attempts'])
            self.assertEqual(len(passed),report['mission_passes'])
            self.assertEqual(sum(r.get('last_phase')=='LANDED AND DISARMED' for r in trials),
                             report['reported_landed_and_disarmed'])
            self.assertEqual(report['all_passed'],len(trials)==len(passed) and
                             all(t['landing']['within_precision'] for t in passed))
            for t in trials:
                self.assertNotIn(t['id'],ids)
                ids.add(t['id'])
                self.assertNotIn(t['ulog_sha256'],seen)
                seen.add(t['ulog_sha256'])
                if t['outcome']!='PASS':
                    self.assertTrue(t.get('problem') or t.get('error'))
                    continue
                self.assertEqual(t['landing']['ulog_sha256'],t['ulog_sha256'])
                self.assertEqual(t['wind_test']['profile'],t['wind'])
                for part in ('survey','final'):
                    self.assertLessEqual(t['wind_test'][part]['pitot_rmse_mps'],.3)
                self.assertEqual(set(t['launch_checks']['streams']),set(STREAMS))
                self.assertLessEqual(t['worst_startup_gap_ms'],350.)
                if t['mode']=='blocked_return':
                    self.assertIsNone(t['tracking'])
                else:
                    post=t['lateral_avoidance']
                    self.assertGreater(post['minimum_horizontal_m'],post['padded_horizontal_m'])
                    self.assertGreater(post['left_after_request_m'],lateral_exercise.MIN_LEFT_M)
                    self.assertGreater(t['minimum_at_capture_m'],12.)
                    self.assertEqual(t['interrupted_tracks_reacquired'],3)
                    self.assertEqual(len(t['fresh_tracks']),3)
                if t['mode']=='vertical':
                    self.assertEqual(t['vertical_actions'],['CLIMB','DESCEND'])
            landings=[r.get('landing') or r.get('landing_only') for r in trials]
            landings=[r for r in landings if r]
            if landings:
                m=report['measured_landings']
                self.assertEqual(m['count'],len(landings))
                down=[r['speed_before_contact']['down_mps'] for r in landings]
                self.assertEqual(m['down_at_10cm_mps'],dict(
                    mean=round(mean(down),3),median=round(median(down),3),worst=max(down)))
        self.assertEqual(ids,set(range(11,19))|set(range(21,28))|set(range(31,69)))

    def test_injected_losses(self):
        seen=set()
        for key,(_,topic) in FAULTS.items():
            r=read(key+'_loss53')
            self.assertNotIn(r['ulog_sha256'],seen)
            seen.add(r['ulog_sha256'])
            self.assertEqual(r['sensor'],key)
            self.assertEqual(r['missing_topic'],topic)
            self.assertEqual(r['release'],'WITHHELD')
            self.assertFalse(r['takeoff'])
            self.assertGreaterEqual(r['disarmed_heartbeat_s'],r['disarm_s'])
            self.assertEqual(r['disarm_reason'],'auto_disarm_preflight')
            self.assertEqual(r['validation'],'PASS')
