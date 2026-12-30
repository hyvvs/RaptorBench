"""Small regression for the repeated-flight graphic."""
from pathlib import Path
import json
import unittest
from xml.etree import ElementTree

import landing_plot


class Plot(unittest.TestCase):
    def setUp(self):
        self.base=json.loads(Path(__file__).with_name('landing_baseline51.json').read_text())
        self.another=json.loads(json.dumps(self.base))
        for row in self.another['runs']:
            row['ulog_sha256']='example'+row['ulog_sha256']

    def test_graph_displays_both_positions(self):
        svg=landing_plot.render(self.base,self.another)
        root=ElementTree.fromstring(svg)
        self.assertIn('First contact',svg)
        self.assertIn('32.73',svg)
        self.assertIn('43.156',svg)
        self.assertEqual(len(root.findall('.//{*}circle')),14)

    def test_graph_marks_incomplete_avoidance(self):
        self.another['runs'][0]['mission_validation']='FAIL_OBSTACLE_COVERAGE'
        svg=landing_plot.render(self.base,self.another)
        self.assertIn('Tracking *',svg)
        self.assertIn('missed a required avoidance demonstration',svg)

    def test_rejects_reuse_or_incompatible_goal(self):
        with self.assertRaises(ValueError):
            landing_plot.render(self.base,self.base)
        self.another['precision_m']=20.
        with self.assertRaises(ValueError):
            landing_plot.render(self.base,self.another)
