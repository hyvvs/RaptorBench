"""Only data fields explicitly needed by the chart may be exported."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest
from xml.etree import ElementTree

import feedback_plot as plot


class SurveyPlot(unittest.TestCase):
    def setUp(self):
        self.rows=[[0.,'FOLLOW',58.,13.,12.],[.1,'LOST',None,12.9,12.],[.4,'ACQUIRE',58.,12.8,12.]]
        self.result=dict(requested_range_m=55.,active_requests=dict(FOLLOW=1,LOST=1,ACQUIRE=1),
                         touchdown=dict(allowed_radius_m=35.,radial_error_m=36.,inside_touchdown_radius=False))

    def test_extract_only_active_numeric_series(self):
        with TemporaryDirectory() as work:
            path=Path(work)/'sortie.jsonl'
            with path.open('w') as stream:
                for t,state,d,a,b in self.rows:
                    for stage in ('READY','ACTIVE'):
                        row=dict(bridge=stage,sent_s=4712.+t,private='sensitive',
                                 command=dict(state=state,distance=d,eas=a),pose=dict(eas=b,north=123.))
                        print(json.dumps(row),file=stream)
            series=plot.extract(path)
            self.assertEqual(series['samples'],self.rows)
            self.assertNotIn('private',json.dumps(series))
        svg=plot.render(self.rows,[self.result])
        ElementTree.fromstring(svg)
        self.assertIn('Outside',svg)
        self.assertNotIn('sensitive',svg)

    def test_reject_bad_evidence(self):
        for rows in (self.rows[::-1],self.rows[:-1],
                     [self.rows[0],[.1,'LOST',56.,12.,12.],self.rows[2]]):
            with self.assertRaises(ValueError):
                plot.render(rows,[self.result])

    def test_do_not_mix_goals(self):
        with self.assertRaises(ValueError):
            plot.render(self.rows,[self.result,self.result|dict(requested_range_m=60.)])
