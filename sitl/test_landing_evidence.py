"""Check published mission summaries without needing the original binary logs."""
import json
import math
from pathlib import Path
import unittest

from landing_plot import render


ROOT=Path(__file__).parent


def load(name):
    return json.loads((ROOT/name).read_text())


class Evidence(unittest.TestCase):
    def test_published_runs_and_individual_audits_agree(self):
        flights=load('landings52.json')
        attempts=[load(path.name) for path in ROOT.glob('landing52_*.json')]
        by_hash={flight['ulog_sha256']:flight for flight in attempts}
        self.assertEqual(len(by_hash),len(attempts))
        self.assertEqual(len(by_hash),flights['trials'])
        self.assertEqual(set(by_hash),{row['ulog_sha256'] for row in flights['runs']})
        for row in flights['runs']:
            audit=by_hash[row['ulog_sha256']]
            self.assertEqual(row['mission_validation'],audit['validation'])
            self.assertTrue(audit['telemetry_disarmed'] and audit['telemetry_landed'])
            self.assertEqual(audit['planned_contact_m_east_north'],[180,-170])
            self.assertTrue(audit['scenario']['precision'])
            self.assertTrue(audit['terrain']['glide_reference_distinguished'])
            self.assertTrue(audit['approach']['inside_lateral_limit'])
            self.assertAlmostEqual(row['contact_error_m'],audit['touchdown']['radial_error_m'],delta=.0056)
            for phase in ('contact','stop'):
                self.assertAlmostEqual(math.hypot(*row[phase+'_offset_m_east_north']),
                                       row[phase+'_error_m'],delta=.0013)
        self.assertEqual(flights['missions_passed'],sum(a['validation']=='PASS' for a in attempts))
        self.assertEqual(flights['series_passed'],flights['missions_passed']==len(attempts)
                         and flights['all_within_precision'])
        for event in load('incomplete52.json'):
            self.assertNotIn(event['ulog_sha256'],by_hash)
            self.assertEqual(event['validation'],'INCOMPLETE')

    def test_chart_matches_reports(self):
        svg=render(load('landing_baseline51.json'),load('landings52.json'))
        self.assertEqual((ROOT/'landings52.svg').read_text(),svg+'\n')
