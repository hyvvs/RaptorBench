"""Synthetic local fixtures. No PX4 board, QGroundControl installation, or device."""
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from . import search_plan as sp
    from .area_guard import AreaGuard
    from .survey_link import review
else:
    import search_plan as sp
    from area_guard import AreaGuard
    from survey_link import review
from pymavlink.dialects.v20 import common as c


SETTINGS = dict(bearing_deg=90,launch_m=150,altitude_m=40,spacing_m=180,margin_m=25,
                radius_m=45,cruise_mps=12,budget_m=25000)


def sample():
    return dict(version=1,fileType="Plan",groundStation="QGroundControl",
                geoFence=dict(version=2,circles=[
                    dict(version=1,inclusion=True,circle=dict(center=[41.,2.],radius=850.))],polygons=[]),
                mission=dict(version=2,plannedHomePosition=[41.,2.,12.],items=[],firmwareType=12,vehicleType=1),
                rallyPoints=dict(version=2,points=[]))


def pattern():
    return dict(type="ComplexItem",complexItemType="fwLandingPattern",version=2,
                valueSetIsDistance=True,altitudesAreRelative=True,loiterClockwise=False,
                useLoiterToAlt=True,useDoChangeSpeed=False,stopTakingPhotos=False,stopVideoPhotos=False,
                landingApproachCoordinate=[41.,2.,30.],loiterRadius=60.,landCoordinate=[41.003,2.,0.],
                finalApproachSpeed=13.)


def wire(serialized):
    # Independent emulation of QGC's SimpleItem and landing pattern expansion.
    items = []
    def add(frame, command, params):
        p = [float("nan") if x is None else x for x in params]
        items.append(c.MAVLink_mission_item_int_message(246,190,len(items),frame,command,
                            int(not items),1,*p[:4],round(p[4]*1e7),round(p[5]*1e7),p[6]))
    for item in serialized:
        if item["type"]=="SimpleItem":
            add(item["frame"],item["command"],item["params"])
        else:
            add(2,189,[0]*7)
            r=item["loiterRadius"]*(1 if item["loiterClockwise"] else -1)
            add(3,31,[1,r,0,1,*item["landingApproachCoordinate"]])
            add(3,21,[0,0,0,0,*item["landCoordinate"]])
    return items


class SearchPlans(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path=Path(tmp.name)/"template.plan"
        self.output=self.path.with_name("survey.plan")
        self.source=sample()

    def make(self, **args):
        self.path.write_text(json.dumps(self.source),encoding="utf-8")
        return sp.make(self.path,**(SETTINGS|args))

    def onboard(self, plan):
        plan.save(self.output)
        read=json.loads(self.output.read_text(encoding="utf-8"))
        self.assertEqual(self.source["geoFence"],read["geoFence"])
        return review(wire(read["mission"]["items"]),(8,12,16),plan.home,self.output,
                      area_guard=AreaGuard(self.output,plan.margin_m))

    def test_roundtrip(self):
        result=self.make()
        self.assertEqual(result.home,(41.,2.))
        self.assertGreater(result.takeoff[1],result.home[1])
        self.assertAlmostEqual(result.takeoff[0],result.home[0],6)
        self.assertGreater(result.length_m,result.route.length_m)
        data=result.document["mission"]
        self.assertEqual((data["firmwareType"],data["vehicleType"]),(12,1))
        self.assertEqual([x["doJumpId"] for x in data["items"]],list(range(1,len(data["items"])+1)))
        self.assertEqual([x["command"] for x in data["items"]],[22]+[16]*len(result.route.points)+[20])
        for item in data["items"][:-1]:
            self.assertEqual((item["frame"],item["AltitudeMode"]),(3,1))
            self.assertEqual(item["params"][-1],40)
        data["items"].clear()
        read=self.onboard(result)
        self.assertTrue(sp.verify_mission(read,result))
        with self.assertRaises(FileExistsError):
            result.save(self.output)
        with self.assertRaises(ValueError):
            result.save(self.path.with_suffix(".txt"))

    def test_mismatch(self):
        result=self.make()
        plan=self.onboard(result)
        legs=plan.legs
        for change in (dict(legs=legs[1:]),dict(legs=legs[:1]+legs[1:][::-1]),
                       dict(legs=((legs[0][0],legs[0][1],43),*legs[1:])),
                       dict(has_return=False),dict(origin=(41.001,2.)),
                       dict(landing=((41.,2.,1.),(41.1,2.1,0.),55.))):
            with self.assertRaises(ValueError):
                sp.verify_mission(replace(plan,**change),result)
        self.path.write_text("changed")
        with self.assertRaisesRegex(ValueError,"changed"):
            result.save(self.path.with_name("new.plan"))

    def test_landing(self):
        self.source["mission"]["items"]=[pattern()]
        result=self.make()
        self.assertEqual(result.document["mission"]["items"][-1], pattern())
        onboard=self.onboard(result)
        self.assertTrue(sp.verify_mission(onboard,result))
        self.assertEqual(onboard.landing[2],-60)
        with self.assertRaises(ValueError):
            sp.verify_mission(replace(onboard,landing=(*onboard.landing[:2],60)),result)

    def test_bad_patterns(self):
        for changed in (dict(altitudesAreRelative=False),dict(useDoChangeSpeed=True),
                        dict(loiterRadius=30),dict(landCoordinate=[41.,2.,39.]),
                        dict(stopVideoPhotos=True),dict(useLoiterToAlt=False),
                        dict(valueSetIsDistance=1),dict(newField=True)):
            self.source["mission"]["items"]=[pattern() | changed]
            with self.assertRaises(ValueError):
                self.make()

    def test_budget_adapts_the_route(self):
        full = self.make()
        budget = full.length_m*.65
        short = self.make(budget_m=budget)
        self.assertLessEqual(short.length_m,budget)
        self.assertLess(short.route.passes,full.route.passes)
        self.assertTrue(short.route.skipped)
        self.source["mission"]["items"]=[pattern()]
        recovered=self.make(budget_m=budget)
        self.assertLessEqual(recovered.length_m,budget)
        with self.assertRaisesRegex(ValueError,"landing pattern"):
            self.make(budget_m=10)

    def test_return_disc(self):
        self.source["mission"]["items"]=[pattern()|dict(landingApproachCoordinate=[41.0071,2.,30.])]
        with self.assertRaises(ValueError):
            self.make()

    def test_exclusion_in_join_fan(self):
        doc=sample()
        doc["geoFence"]["circles"].append(dict(version=1,inclusion=False,
                    circle=dict(center=[41.001,2.00045],radius=3)))
        area=sp.parse_area(json.dumps(doc).encode())
        landing=((41.,2.,30.),(41.003,2.,0.),60.)
        area.check_route([(40.998,2.),(41.,2.),(41.003,2.)],10)
        with self.assertRaises(ValueError):
            sp._approach(area,(40.998,2.),landing,10)

    def test_invalid_template(self):
        for patch in (dict(plannedHomePosition=[41,2]),dict(plannedHomePosition=[0,0,0]),
                      dict(plannedHomePosition=[41.,2.01,12.]),dict(firmwareType=3),dict(vehicleType=2),
                      dict(vehicleType=True),dict(items=[dict(type="SimpleItem")]),dict(items=None)):
            self.source=sample()
            self.source["mission"].update(patch)
            with self.assertRaises(ValueError):
                self.make()
        self.source=sample()
        self.source["rallyPoints"]["points"].append([41.,2.,30.])
        with self.assertRaises(ValueError):
            self.make()

    def test_inputs(self):
        for name,value in (("bearing_deg",360),("bearing_deg",-1),("launch_m",0),("launch_m",1000),
                           ("radius_m",True),("spacing_m","10"),("cruise_mps",float("inf")),
                           ("altitude_m",None),("budget_m",2),("margin_m",float("nan"))):
            with self.assertRaises(ValueError):
                self.make(**{name:value})


if __name__=="__main__":
    unittest.main()
