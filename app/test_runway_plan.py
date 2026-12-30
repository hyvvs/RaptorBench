"""Invented flight envelope and byte-level MAVLink 2 runway readback."""
from copy import deepcopy
from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from pymavlink.dialects.v20 import common as c

if __package__:
    from . import runway_plan as rp, field_area
    from .test_local_guidance import limits
else:
    import runway_plan as rp, field_area
    from test_local_guidance import limits


def site():
    return rp.Site(0.,120.,24.,30.,45.,9.,5.,2.,1.,1.,40.,110.,240.)


def params():
    return dict(RWTO_TKOFF=1, FW_W_EN=1, RTL_TYPE=1, FW_LND_USETER=1, FW_LND_ABORT=3,
                COM_DISARM_LAND=2., FW_LND_ANG=5., NAV_LOITER_RAD=50., NAV_FW_ALT_RAD=5.,
                NAV_FW_ALTL_RAD=1., RTL_RETURN_ALT=50., GF_MAX_HOR_DIST=0., GF_MAX_VER_DIST=0.,
                FW_LND_TD_OFF=3.)


def coordinate(north, east, height):
    return [41. + north/111054., 2. + east/84135., height]


def document():
    def item(cmd, p, coord):
        return dict(type="SimpleItem", autoContinue=True, command=cmd, frame=2 if cmd==189 else 3,
                    params=[*p,*coord])
    return dict(
        fileType="Plan", version=1, groundStation="QGroundControl",
        geoFence=dict(version=2, polygons=[], circles=[
            dict(version=1, inclusion=True, circle=dict(center=[41.,2.],radius=1000.))]),
        rallyPoints=dict(version=1,points=[]),
        mission=dict(firmwareType=12, vehicleType=1, version=2, plannedHomePosition=[41.,2.,50.],
                     items=[item(22,[0.,0.,0.,None],coordinate(480,0,50.)),
                            item(17,[0.,0.,60.,None],coordinate(660,0,50.)),
                            item(189,[0.,0.,0.,0.],[0,0,0]),
                            item(31,[1.,55.,0.,1.],coordinate(-450,55,25.)),
                            item(21,[0.,0.,0.,0.],coordinate(30,0,0.))]))


def wire(doc):
    encoder = c.MAVLink(None, srcSystem=13, srcComponent=1)
    decoder = c.MAVLink(None)
    messages = []
    for i,item in enumerate(doc["mission"]["items"]):
        a,b,d,yaw,lat,lon,height = item["params"]
        m = c.MAVLink_mission_item_int_message(
            246, 190, i, 2 if item["frame"]==2 else 6, item["command"], int(i==0),
            int(item["autoContinue"]), a,b,d, math.nan if yaw is None else yaw,
            round(lat*1e7), round(lon*1e7), height, c.MAV_MISSION_TYPE_MISSION)
        messages.append(decoder.parse_buffer(m.pack(encoder))[0])
        encoder.seq += 1
    return messages


class RunwayTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/"study.plan"
        self.doc = document()
        self.original = wire(self.doc)
        self.area = self.store()
        self.settings = params()

    def store(self):
        self.path.write_text(json.dumps(self.doc))
        return field_area.load_area(self.path)

    def verify(self, *, runway=None, packets=None, profile=None):
        return rp.review(self.path, self.original if packets is None else packets, self.area,
                         profile or limits(), runway or site(), self.settings)

    def test_synthetic_completed_readback(self):
        self.assertEqual(list(dict(rp.FIELDS)), list(site().__dict__))
        self.assertEqual({k:type(x) for k,x in params().items()}, rp.PARAMS)
        preview = rp.load(self.path,self.area,limits(),site())
        self.assertIsNone(preview.return_amsl)
        p = self.verify()
        self.assertEqual(p.start,(41.,2.,50.))
        self.assertAlmostEqual(p.anchor[2],100.)
        self.assertEqual(p.radius_m,60.)
        self.assertEqual(p.approach_radius_m,55.)
        self.assertEqual(p.return_amsl,100.)
        self.assertGreater(p.reserve_m, 2*self.settings["NAV_LOITER_RAD"])
        self.assertIn("matched",p.report)
        self.assertNotEqual(p.signature,preview.signature)
        self.assertEqual(p,self.verify())
        self.settings["NAV_LOITER_RAD"] += 1
        self.assertNotEqual(p.signature,self.verify().signature)

    def test_qgc5_landing_expansion_and_contradictions(self):
        items = self.doc["mission"]["items"]
        del items[2:]
        items.append(dict(type="ComplexItem", complexItemType="fwLandingPattern", version=2,
                          altitudesAreRelative=True, landingApproachCoordinate=coordinate(-450,55,25.),
                          landCoordinate=coordinate(30,0,0.), loiterRadius=55., loiterClockwise=True,
                          stopTakingPhotos=False, stopVideoPhotos=False, useDoChangeSpeed=False,
                          useLoiterToAlt=True, valueSetIsDistance=True))
        self.store()
        self.verify()
        for key in ("useLoiterToAlt", "useDoChangeSpeed", "stopVideoPhotos",
                    "stopTakingPhotos", "loiterClockwise", "altitudesAreRelative"):
            with self.subTest(key=key):
                items[-1][key] = not items[-1][key]
                self.store()
                with self.assertRaises(ValueError):
                    self.verify()
                items[-1][key] = not items[-1][key]

    def test_counterclockwise_with_correct_tangent(self):
        approach = self.doc["mission"]["items"][3]["params"]
        approach[1] = -55.
        self.store()
        with self.assertRaises(ValueError):
            self.verify(packets=wire(self.doc))
        approach[4:] = coordinate(-450,-55,25.)
        self.store()
        self.verify(packets=wire(self.doc))

    def test_ground_position_and_yaw(self):
        p = self.verify()
        rp.verify_start(p,site(),position=p.start,yaw=0.)
        rp.verify_start(p,site(),position=coordinate(.5,0,50.),yaw=-.01)
        for pos,yaw in [(coordinate(2.,0,50.),0.), (coordinate(0.,0,52.),0.),
                        (p.start,.05), (p.start,math.nan), (p.start,math.tau),
                        ([41.,2.,None],0.)]:
            with self.subTest(pos=pos,yaw=yaw), self.assertRaises(ValueError):
                rp.verify_start(p,site(),pos,yaw)

    def test_terrain_glide_not_accepted_for_runway(self):
        self.settings = params() | dict(FW_LND_USETER=2)
        with self.assertRaisesRegex(ValueError,'FW_LND_USETER'):
            self.verify()

    def test_parameters_are_typed_and_confirmed(self):
        for k,v in params().items():
            with self.subTest(k=k):
                self.settings = params()
                del self.settings[k]
                with self.assertRaises(ValueError):
                    self.verify()
                self.settings[k] = True
                with self.assertRaises(ValueError):
                    self.verify()
        for k,v in dict(RWTO_TKOFF=0, FW_W_EN=0, RTL_TYPE=3, FW_LND_USETER=0, FW_LND_ABORT=1,
                        COM_DISARM_LAND=-1., FW_LND_ANG=2., NAV_LOITER_RAD=-5., NAV_FW_ALT_RAD=29.,
                        NAV_FW_ALTL_RAD=8., RTL_RETURN_ALT=19., GF_MAX_HOR_DIST=800.,
                        GF_MAX_VER_DIST=69., FW_LND_TD_OFF=10.).items():
            self.settings = params() | {k:v}
            with self.subTest(k=k), self.assertRaises(ValueError):
                self.verify()

    def test_changed_mission_after_review(self):
        p = self.verify()
        self.original[0].x += 1  # QGC E7 rounding
        self.assertNotEqual(self.verify().signature,p.signature)
        self.original[0].x += 1
        with self.assertRaises(ValueError):
            self.verify()
        for index,name,value in [(0,"command",16),(0,"seq",1),(0,"frame",0),(0,"param4",2.),
                                 (1,"param3",0.),(1,"autocontinue",0),(2,"x",1),(2,"param3",1.),
                                 (3,"param2",-55.), (3,"param4",0.),(4,"param2",1.),
                                 (4,"z",math.nan),(4,"mission_type",1)]:
            msgs = wire(self.doc)
            setattr(msgs[index],name,value)
            with self.subTest(index=index,field=name), self.assertRaises(ValueError):
                self.verify(packets=msgs)
        with self.assertRaises(ValueError):
            self.verify(packets=wire(self.doc)[:-1])

    def test_require_mavlink2(self):
        msgs = wire(self.doc)
        data = msgs[0].pack(c.MAVLink(None), force_mavlink1=True)
        msgs[0] = c.MAVLink(None).parse_buffer(data)[0]
        with self.assertRaises(ValueError):
            self.verify(packets=msgs)

    def test_bad_geometry_even_when_wire_matches(self):
        for i,coords in [(0,coordinate(160,0,50.)), (0,coordinate(480,40,50.)),
                         (1,coordinate(510,0,50.)),(1,coordinate(880,0,50.)),
                         (3,coordinate(-130,55,25.)),(3,coordinate(-450,55,10.)),
                         (3,coordinate(-450,-55,25.)),(4,coordinate(30,0,2.)),
                         (4,coordinate(90,0,0.)),(4,coordinate(30,10,0.))]:
            self.doc = document()
            self.doc["mission"]["items"][i]["params"][4:] = coords
            self.store()
            with self.subTest(item=i, point=coords), self.assertRaises(ValueError):
                self.verify(packets=wire(self.doc))

    def test_not_the_reviewed_fence(self):
        self.doc["geoFence"]["circles"][0]["circle"]["radius"] += 100.
        self.store()
        with self.assertRaises(ValueError):
            self.verify()

    def test_no_rally_alternative_or_exclusion(self):
        self.doc["rallyPoints"]["points"].append([41.,2.,110.])
        self.store()
        with self.assertRaises(ValueError):
            self.verify()
        self.doc = document()
        self.doc["geoFence"]["circles"].append(dict(version=1,inclusion=False,
                                                     circle=dict(center=[41.001,2.003], radius=20.)))
        self.area = self.store()
        with self.assertRaisesRegex(ValueError, "exclusions"):
            self.verify()

    def test_concave_area_blocks_return(self):
        square = [[40.99,1.98],[40.99,2.02],[41.01,2.02],[41.01,1.98]]
        self.doc["geoFence"] = dict(version=2, circles=[],
                                     polygons=[dict(version=1,inclusion=True,polygon=square)])
        self.area = self.store()
        self.verify()
        square.insert(2,[41.,2.017])
        self.area = self.store()
        with self.assertRaisesRegex(ValueError, "convex"):
            self.verify()

    def test_no_extra_or_unsupported_actions(self):
        for key,value in (("params",[10,0,0,None,*coordinate(480,0,50.)]),
                          ("autoContinue",False),("frame",0),("Altitude",40.),("AltitudeMode",3),
                          ("type","ComplexItem"),("command",84)):
            self.doc = document()
            self.doc["mission"]["items"][0][key] = value
            self.store()
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.verify()
        self.doc = document()
        self.doc["mission"]["items"].append(deepcopy(self.doc["mission"]["items"][0]))
        self.store()
        with self.assertRaises(ValueError):
            self.verify()

    def test_site_checks(self):
        for k,v in dict(heading_deg=360., width_m=6., ground_roll_m=200., landing_roll_m=105.,
                        heading_error_deg=40., start_error_m=10., height_error_m=10., climb_deg=1.,
                        glide_deg=1., return_pct=25., launch_timeout_s=2., recovery_timeout_s=1.).items():
            with self.subTest(k=k), self.assertRaises(ValueError):
                self.verify(runway=replace(site(),**{k:v}))


if __name__ == "__main__":
    unittest.main()
