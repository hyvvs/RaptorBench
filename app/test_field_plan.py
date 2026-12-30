"""Invented geometry, detector values and packets for regression only."""
from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import field_area, field_plan as fp, test_runway_plan as runway
    from .test_local_guidance import limits
    from .test_runway_plan import wire, coordinate
else:
    import field_area, field_plan as fp, test_runway_plan as runway
    from test_local_guidance import limits
    from test_runway_plan import wire, coordinate


def site():
    return fp.Site(heading_deg=0., heading_error_deg=2., launch_distance_m=24., launch_width_m=20.,
                   climb_deg=9., glide_deg=5., slide_m=16., scatter_m=4., approach_width_m=30.,
                   patch_before_m=25., patch_after_m=32., landing_height_m=55., start_error_m=1.,
                   height_error_m=1., return_pct=40., launch_timeout_s=110., recovery_timeout_s=240.,
                   trigger_mps2=20., trigger_s=.125, motor_delay_s=.625, preflight_disarm_s=12.)


def params():
    return dict(runway.params(), RWTO_TKOFF=0, FW_W_EN=0, FW_LND_TD_TIME=-1., MIS_LND_ABRT_ALT=40)


def document():
    # Due north departure. The separate patch faces east, five metres
    # higher than launch. Orbit is clockwise, to the south of final.
    d = runway.document()
    items = d["mission"]["items"]
    items[3]["params"][4:] = coordinate(-305,-280,25.)
    items[4]["params"][4:] = coordinate(-250,200,5.)
    return d


class FieldTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/"field.plan"
        self.doc = document()
        self.area = self.store()

    def store(self):
        self.path.write_text(json.dumps(self.doc))
        return field_area.load_area(self.path)

    def verify(self, profile=None, values=None, packets=None):
        self.store()
        return fp.review(self.path,wire(self.doc) if packets is None else packets,self.area,
                         limits(),site() if profile is None else profile,
                         params() if values is None else values)

    def test_independent_landing_axis_and_elevation(self):
        self.assertEqual([*dict(fp.FIELDS),"terrain_glide"],list(site().__dict__))
        self.assertIs(site().terrain_glide,False)
        self.assertEqual({k:type(x) for k,x in params().items()},fp.PARAMS)
        preview = fp.load(self.path,self.area,limits(),site())
        self.assertIsNone(preview.return_amsl)
        p = self.verify()
        self.assertNotEqual(p.signature,preview.signature)
        self.assertAlmostEqual(p.approach_deg,90.,delta=.02)
        self.assertAlmostEqual(p.approach_m,480.,delta=.2)
        self.assertEqual(p.start,(41.,2.,50.))
        self.assertEqual(p.land[2],55.)
        self.assertEqual(p.return_amsl,105.)
        self.assertEqual(p.abort_amsl,95.)
        self.assertGreater(p.reserve_m,2*params()["NAV_LOITER_RAD"])
        self.assertEqual(p,self.verify())
        self.assertNotEqual(p.signature,self.verify(replace(site(),trigger_s=.1)).signature)
        self.assertNotEqual(p.signature,self.verify(values=dict(params(),MIS_LND_ABRT_ALT=41)).signature)

    def test_terrain_choice_requires_matching_readback_before_launch(self):
        profile=replace(site(),terrain_glide=True)
        px4=dict(params(),FW_LND_USETER=2,FW_T_HRATE_FF=.3,FW_T_ALT_TC=5.,FW_LND_THRTC_SC=.2,
                   FW_LND_FL_TIME=.5,FW_LND_FLALT=.5,FW_LND_FL_SINK=.25,FW_T_SPDWEIGHT=.4)
        plan=self.verify(profile,px4)
        self.assertIn("Terrain-relative",plan.report)
        self.assertIn("requested sink 0.25 m/s",plan.report)
        self.assertNotEqual(plan.signature,self.verify(profile,px4|{"FW_LND_FL_TIME":.8}).signature)
        self.assertNotEqual(plan.signature,self.verify().signature)
        self.assertEqual(self.verify().land,plan.land)
        self.assertEqual(self.verify().approach_m,plan.approach_m)
        with self.assertRaisesRegex(ValueError,'FW_LND_USETER'):
            self.verify(site(),px4)
        with self.assertRaisesRegex(ValueError,'FW_LND_USETER'):
            self.verify(profile,params())
        for k,bad in [('FW_LND_ABORT',1),('FW_T_HRATE_FF',1.001),('FW_T_HRATE_FF',-1.),
                      ('FW_LND_FL_TIME',0.),('FW_LND_FL_TIME',5.01),('FW_LND_FLALT',-.5),
                      ('FW_LND_FL_SINK',2.1),('FW_T_SPDWEIGHT',-1.),('FW_T_SPDWEIGHT',2.1),
                      ('FW_LND_THRTC_SC',.1),('FW_T_ALT_TC',math.inf),('FW_T_ALT_TC',1.9)]:
            with self.subTest(field=k),self.assertRaisesRegex(ValueError,k):
                self.verify(profile,px4|{k:bad})
        for key in fp.GLIDE_PARAMS:
            for bad in (None,False,math.nan):
                with self.assertRaisesRegex(ValueError,key):
                    self.verify(profile,px4|{key:bad})
        for value in (0,1,'true',None,[]):
            with self.assertRaises(ValueError):
                replace(profile,terrain_glide=value)

    def test_ground_and_stopped_positions(self):
        p = self.verify()
        fp.verify_start(p,site(),p.start,0.)
        for point, yaw in [(p.start,math.pi/2), (p.start,float("nan")), (p.land,0.),
                           (coordinate(2.,0.,50.),0.)]:
            with self.assertRaises(ValueError):
                fp.verify_start(p,site(),point,yaw)
        for point in (p.land, coordinate(-250,210,55.), coordinate(-250,196,55.)):
            fp.verify_landing(p,site(),point)
        for point in (p.start,coordinate(-250,232,55.),coordinate(-250,175,55.),
                      coordinate(-236,200,55.),coordinate(-250,210,57.)):
            with self.assertRaises(ValueError):
                fp.verify_landing(p,site(),point)

    def test_counterclockwise_recovery(self):
        p = self.doc["mission"]["items"][3]["params"]
        p[1] = -55.
        p[4:] = coordinate(-195,-280,25.)
        self.assertAlmostEqual(self.verify().approach_deg,90.,delta=.02)

    def test_wrong_gear_detector_or_return_settings(self):
        for k,v in dict(RWTO_TKOFF=1, FW_W_EN=1, FW_LND_TD_TIME=1., RTL_TYPE=3, FW_LND_ABORT=0,
                        FW_LND_USETER=0, COM_DISARM_LAND=0., MIS_LND_ABRT_ALT=7,
                        RTL_RETURN_ALT=8., FW_LND_ANG=1.).items():
            with self.subTest(field=k), self.assertRaises(ValueError):
                self.verify(values=params()|{k:v})
        for key in fp.PARAMS:
            with self.subTest(field=key), self.assertRaises(ValueError):
                values = params()
                del values[key]
                self.verify(values=values)

    def test_bad_field_inputs(self):
        for k in ("trigger_mps2","trigger_s","motor_delay_s","preflight_disarm_s"):
            for value in (0.,-1.,True,None,math.inf):
                with self.subTest(field=k,value=value), self.assertRaises(ValueError):
                    replace(site(),**{k:value})
        for k,v in dict(heading_deg=10., heading_error_deg=25., launch_distance_m=380.,
                        launch_width_m=7., climb_deg=3., glide_deg=2., slide_m=29.,
                        scatter_m=13., approach_width_m=17., patch_before_m=5.,patch_after_m=18.,
                        landing_height_m=57.,return_pct=25.,launch_timeout_s=3.,
                        recovery_timeout_s=1.).items():
            with self.subTest(field=k), self.assertRaises(ValueError):
                self.verify(replace(site(),**{k:v}))

    def test_belly_patch_is_clear_of_launch(self):
        items = self.doc["mission"]["items"]
        items[3]["params"][4:] = coordinate(-55,-280,25.)
        items[4]["params"][4:] = coordinate(0,200,5.)
        with self.assertRaisesRegex(ValueError,"overlaps"):
            self.verify()

    def test_slide_end_and_orbit_also_clear_the_launch_crew(self):
        items = self.doc["mission"]["items"]
        for north, east in ((0,-30),(65,480)):
            items[3]["params"][4:] = coordinate(north-55,east-480,25.)
            items[4]["params"][4:] = coordinate(north,east,5.)
            with self.subTest(north=north), self.assertRaisesRegex(ValueError,"overlaps"):
                self.verify()

    def test_yaw_fallback_and_trigger_time_budget(self):
        with self.assertRaisesRegex(ValueError,"10 m"):
            self.verify(replace(site(),launch_distance_m=471.,launch_width_m=80.))
        with self.assertRaisesRegex(ValueError,"timeout"):
            self.verify(replace(site(),launch_timeout_s=58.5))
        with self.assertRaisesRegex(ValueError,"timeout"):
            self.verify(replace(site(),launch_timeout_s=60.),values=dict(params(),COM_SPOOLUP_TIME=3.))

    def test_patch_and_slide_reserve(self):
        items = self.doc["mission"]["items"]
        items[4]["params"][4:] = coordinate(-250,840,5.)
        with self.assertRaisesRegex(ValueError,"reserve"):
            self.verify()

    def test_invalid_orbit_tangent(self):
        items = self.doc["mission"]["items"]
        items[3]["params"][4:] = coordinate(-250,195,25.)
        with self.assertRaisesRegex(ValueError,"orbit"):
            self.verify()

    def test_never_substitute_mode_or_mission(self):
        with self.assertRaises(ValueError):
            self.verify(profile=runway.site())
        with self.assertRaises(ValueError):
            self.verify(packets=wire(runway.document()))
        with self.assertRaises(ValueError):
            self.verify(values=runway.params())

    def test_changed_fence_or_extra_rally(self):
        self.doc["rallyPoints"]["points"].append([41.,2.,80.])
        with self.assertRaisesRegex(ValueError,"rally"):
            self.verify()
        self.doc = document()
        self.doc["geoFence"]["circles"][0]["circle"]["radius"] += 1.
        with self.assertRaisesRegex(ValueError,"boundary"):
            self.verify()


if __name__ == "__main__":
    unittest.main()
