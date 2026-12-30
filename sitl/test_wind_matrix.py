import unittest
from xml.etree import ElementTree
import wind_matrix


class WindMatrix(unittest.TestCase):
    def setUp(self):
        records=[dict(wind=w,mode=m,repetition=i,outcome='PASS',
                      landing=dict(within_precision=True,contact_error_m=1.,slide_m=7.,stop_error_m=8.,
                                   speed_before_contact=dict(down_mps=.7)))
                 for w in wind_matrix.WINDS for m in wind_matrix.MISSIONS for i in range(1,4)]
        self.report=dict(attempts=45,attempt_records=records,mission_passes=45,reported_landed_and_disarmed=45)

    def test_partial_and_audit_outcomes_stay_visible(self):
        a,b,c=self.report['attempt_records'][:3]
        a['outcome']='INCOMPLETE'
        del a['landing']
        b['outcome']='AUDIT_FAILED'
        b['landing_only']=b.pop('landing')
        b['landing_only']['slide_m']=9.5
        c['landing']['within_precision']=False
        self.report.update(mission_passes=43,reported_landed_and_disarmed=44)
        svg=wind_matrix.render(self.report)
        ElementTree.fromstring(svg)
        for label in ('Stop','Audit','Goal','8.25 m','43 / 45 passed'):
            self.assertIn('>'+label+'<',svg)

    def test_rejects_duplicate_cell_or_incorrect_count(self):
        self.report['mission_passes']=41
        with self.assertRaises(ValueError):
            wind_matrix.render(self.report)
        self.report['mission_passes']=45
        self.report['attempt_records'][1]['repetition']=1
        with self.assertRaises(ValueError):
            wind_matrix.render(self.report)
