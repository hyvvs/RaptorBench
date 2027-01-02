"""Check the command changed, the actual 5.5 mark and measurement rules did not."""
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import aim_study60
import landing_aim60 as aim
import landing_series
import mission
import validate


class SlideAim(unittest.TestCase):
    def plan(self,adjusted=True):
        doc=mission.plan(True)
        if adjusted:
            aim.prepare(doc)
        with TemporaryDirectory() as d:
            f=Path(d)/'fixture.plan'
            f.write_text(json.dumps(doc))
            plan=mission.field_plan.load(f,mission.field_area.load_area(f),mission.limits(),
                                        replace(mission.profile(),terrain_glide=True))
        return json.loads(json.dumps(vars(plan)))

    def test_scored_mark_and_approach_unchanged(self):
        plan=self.plan()
        self.assertAlmostEqual(landing_series.PROJECT(plan['land'][:2],'aim')[0],-1.4,delta=.005)
        old=self.plan(False)
        for key in ('land','approach_deg','approach_m'):
            self.assertEqual(aim.reference(plan)[key],old[key])
        self.assertEqual(landing_series.PRECISION_M,10.)
        self.assertEqual(landing_series.PROJECT(old['land'][:2],'mark'),(0.,0.))

    def test_command_is_logged_and_confirmed(self):
        plan=self.plan()
        cfg=dict(landing_aim=aim.record())
        lat,lon=aim.AIM
        data={'current.valid':[True,True],'current.type':[4,4],
              'current.lat':[lat,lat],'current.lon':[lon,lon]}
        aim.confirm(plan,cfg,data)
        aim.confirm(self.plan(False),{},data)
        with self.assertRaises(ValueError):
            aim.confirm(plan,{},data)
        data['current.lon'][-1]=aim.MARK[1]
        with self.assertRaises(ValueError):
            aim.confirm(plan,cfg,data)

    def test_early_touchdown_cannot_pass_by_scoring_against_command(self):
        # A first contact 9 m west of the command is more than 10 m west of the mark.
        lat,lon=aim.AIM
        data={'position_setpoint_triplet':{'timestamp':[1000000],'current.type':[4]},
              'vehicle_global_position_groundtruth':{'timestamp':[1100000,1200000,1300000],
                  'lat':[lat]*3,'lon':[lon-.001,lon-.000119,lon],'alt':[500.,488.,488.]}}
        log=SimpleNamespace(get_dataset=lambda name:SimpleNamespace(data=data[name]))
        review=dict(plan=self.plan(),site=dict(landing_height_m=488.,scatter_m=35.,slide_m=65.))
        td=validate.contact(log,review)
        self.assertGreater(td['radial_error_m'],10.)
        self.assertAlmostEqual(td['radial_error_m'],10.38,delta=.01)

    def test_legacy_and_other_geometry(self):
        doc=mission.plan(True)
        aim.prepare(doc)
        with self.assertRaises(ValueError):
            aim.prepare(doc)
        with self.assertRaises(ValueError):
            aim.prepare(mission.plan(False))
        doc=mission.plan(True)
        doc['mission']['items'][-2]['params'][1]=-85.
        with self.assertRaises(ValueError):
            aim.prepare(doc)

    def test_calibration_balances_radii(self):
        series=aim_study60.sweep(aim_study60.read())
        best=min(series,key=lambda r:r['worst_m'])
        self.assertEqual(best['lead_m'],aim.record()['lead_m'])
        self.assertLess(best['mean_stop_m'],series[0]['mean_stop_m'])
        self.assertGreater(best['mean_contact_m'],series[0]['mean_contact_m'])
        self.assertAlmostEqual(best['worst_m'],8.547,places=3)


if __name__=='__main__':
    unittest.main()
