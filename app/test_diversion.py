"""Geometry-only diversion tests. Inputs are fictional, with no flight I/O."""
from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

if __package__:
    from .diversion import Envelope, Motion, Screen
    from .obstacle_feed import Scan
    from .field_area import Area, Shape
    from .transects import _inverse
    from .search_plan import make
else:
    from diversion import Envelope, Motion, Screen
    from obstacle_feed import Scan
    from field_area import Area, Shape
    from transects import _inverse
    from search_plan import make


ORIGIN = (42.,12.)
XY = ((0,-180),(0,-110),(0,120),(90,120),(170,120),(170,40))


def sweep(*hits, offset=0., maximum=250., minimum=.1):
    values = [maximum]*72
    for i, d in hits:
        values[i] = d
    return Scan(4.,1000000,offset,tuple(values),maximum,minimum,0)


class DiversionTests(unittest.TestCase):
    def setUp(self):
        self.inverse = _inverse(ORIGIN)
        self.outer = Shape(True,(ORIGIN,),450.)
        self.area = Area((self.outer,))
        self.env = Envelope(18,8,20,.4,130,4)
        self.motion = Motion(2,ORIGIN,70,0,15,0,True)
        self.hit = sweep((0,85))
        self.legs = self.items(XY)
        self.screen = Screen(self.area,self.legs,self.env)

    def items(self,points):
        return tuple((*self.inverse(a,b),70.) for a,b in points)

    def check(self,expected,*,scan=None,motion=None,screen=None,destination=None):
        answer = (screen or self.screen).evaluate(motion or self.motion,scan or self.hit)
        self.assertEqual(answer.state,expected,answer)
        self.assertEqual(answer.destination,destination,answer)
        self.assertTrue(answer.reason)

    def test_forward_hit_and_sensor_axis(self):
        self.check("divert",destination=3)
        self.check("divert",destination=3,scan=sweep((36,85),offset=-180))
        self.check("divert",destination=3,scan=sweep((71,85),offset=5))
        self.check("divert",destination=3,scan=sweep((0,self.env.trigger_m)))
        self.check("monitor",scan=sweep((0,self.env.trigger_m+.01)))
        self.check("monitor",scan=sweep((0,85),offset=-180))

    def test_side_rear_and_absent_hits_do_not_divert(self):
        self.check("monitor",scan=sweep())
        for i in [18,36,54]:
            with self.subTest(i=i):
                self.check("monitor",scan=sweep((i,45)))

    def test_delayed_turn_and_second_obstacle_block_candidate(self):
        self.check("pilot",scan=sweep((0,25)))
        self.check("pilot",scan=sweep((0,85),(7,75)))  # On approach to new item
        self.check("pilot",scan=sweep((0,85),(10,180)))  # On outbound course
        self.check("divert",scan=sweep((0,85),(36,60)),destination=3)

    def test_no_outgoing_leg_or_insufficient_exit_length(self):
        for points in (XY[:-1],XY[:4]+((100,120),(100,40)),XY[:4]+((90,0),(90,-180))):
            with self.subTest(points=points):
                self.check("pilot",screen=Screen(self.area,self.items(points),self.env))

    def test_skip_rejected_candidate_and_rejoin_later(self):
        points = XY[:3]+((0,180),)+XY[3:]
        self.check("divert",destination=4,screen=Screen(self.area,self.items(points),self.env))

    def test_turn_size_and_insufficient_sweep(self):
        self.check("pilot",screen=Screen(self.area,self.legs,replace(self.env,radius_m=60)))
        self.check("pilot",scan=sweep((0,85),maximum=145))

    def test_insufficient_range_for_full_exit_and_occluded_exit(self):
        # Rejoin at 150 m, but the next point is over 208 m away.
        self.check("pilot",scan=sweep((0,85),maximum=170))
        # Nearer hit hides part of the outbound corridor without intersecting it.
        self.check("pilot",scan=sweep((0,85),(11,70)))

    def test_skew_takes_up_extra_scan_range(self):
        self.check("pilot",motion=replace(self.motion,skew_m=3.),scan=sweep((0,85),maximum=216.5))

    def test_clearance_check_even_with_no_forward_trigger(self):
        for east in (445,460):
            with self.subTest(east=east), self.assertRaises(ValueError):
                self.screen.evaluate(replace(self.motion,position=self.inverse(east,0)),sweep())
        area = Area((self.outer,Shape(False,(self.inverse(120,50),),18.)))
        screen = Screen(area,self.legs,self.env)
        for east in (120,143):
            with self.subTest(east=east), self.assertRaises(ValueError):
                screen.evaluate(replace(self.motion,position=self.inverse(east,50)),sweep())

    def test_exclusion_only_across_diversion_is_respected(self):
        # The original route avoids this hazard. A direct diagonal would enter it.
        centre = self.inverse(41,62)
        corner = tuple(self.inverse(a,b) for a,b in ((36,56),(48,56),(48,70),(36,70)))
        for hole in (Shape(False,(centre,),8), Shape(False,corner)):
            with self.subTest(hole=hole):
                self.check("pilot",screen=Screen(Area((self.outer,hole)),self.legs,self.env))
        obstacle = Shape(False,(self.inverse(0,51),),10)
        with self.assertRaises(ValueError):
            Screen(Area((self.outer,obstacle)),self.legs,self.env)

    def test_rotated_course_with_body_aligned_scanner(self):
        points = tuple((b,-a) for a,b in XY)
        east = replace(self.motion,east=15,north=0,yaw=math.pi/2)
        rotated = Screen(self.area,self.items(points),self.env)
        self.check("divert",motion=east,screen=rotated,destination=3)
        self.check("monitor",motion=east,screen=rotated,scan=sweep((18,85)))

    def test_bank_drift_early_leg_and_proximity_to_waypoint(self):
        for kw in (dict(level=False),dict(seq=1),dict(position=self.inverse(0,105)),
                   dict(position=self.inverse(40,0))):
            with self.subTest(kw=kw):
                self.check("pilot",motion=replace(self.motion,**kw))
        self.check("pilot",motion=replace(self.motion,yaw=math.radians(20)),scan=sweep((68,85)))

    def test_invalid_motion(self):
        for kw in (dict(seq=0),dict(seq=6),dict(north=0),dict(north=21),
                   dict(height=75),dict(yaw=math.nan),dict(east=math.inf),
                   dict(height=math.nan),dict(position=(91,0))):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                self.screen.evaluate(replace(self.motion,**kw),self.hit)

    def test_invalid_blind_unknown_or_dangerously_close_sweeps(self):
        for scan in (sweep((36,None)),sweep((0,85),(35,None)),sweep((1,math.nan)),
                     sweep((5,math.inf)),sweep((0,-1)),sweep((0,0)),
                     sweep((36,self.env.margin_m)),sweep((0,251)),
                     sweep(maximum=self.env.trigger_m+self.env.margin_m),
                     sweep(minimum=self.env.margin_m),sweep(offset=math.nan),
                     replace(self.hit,ranges=self.hit.ranges[:-1])):
            with self.subTest(scan=scan), self.assertRaises(ValueError):
                self.screen.evaluate(self.motion,scan)

    def test_invalid_profile_and_waypoint_constraints(self):
        for kw in (dict(radius_m=-2),dict(margin_m=0),dict(trigger_m=math.nan),
                   dict(latency_s=math.inf),dict(altitude_tolerance_m=True),
                   dict(speed_limit_mps=0),dict(trigger_m=self.env.lead_m+self.env.margin_m)):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                replace(self.env,**kw)
        for items in (self.legs[:3],self.legs*11,(*self.legs[:-1],(*self.legs[-1][:2],71))):
            with self.assertRaises(ValueError):
                Screen(self.area,items,self.env)

    def test_generated_survey_can_find_a_rejoin(self):
        # Use the actual geometry and serializer. Do not prescribe one route
        # ordering, since equally good sweeps can reverse direction.
        doc = dict(fileType="Plan",version=1,
                   mission=dict(version=2,plannedHomePosition=[*ORIGIN,100],items=[]),
                   geoFence=dict(version=2,polygons=[],circles=[dict(version=1,inclusion=True,
                                 circle=dict(center=list(ORIGIN),radius=240))]))
        with TemporaryDirectory() as work:
            path=Path(work)/'input.plan'
            path.write_text(json.dumps(doc),encoding="utf-8")
            generated=make(path,bearing_deg=0,launch_m=75,altitude_m=70,spacing_m=90,
                           margin_m=8,radius_m=18,cruise_mps=15,budget_m=80000)
        legs = tuple((*p,70) for p in (generated.takeoff,*generated.route.points))
        screen = Screen(generated.area,legs,self.env)
        for seq in range(2,len(legs)-3):
            previous,end = screen.xy[seq-1:seq+1]
            distance = math.dist(previous,end)
            dx,dy = ((b-a)/distance for a,b in zip(previous,end))
            if distance < 150:
                continue
            position = self.inverse(end[0]-115*dx,end[1]-115*dy)
            motion = Motion(seq,position,70,dx*15,dy*15,math.atan2(dx,dy),True)
            answer = screen.evaluate(motion,sweep((0,85),maximum=450))
            if answer.state == "divert":
                self.assertGreater(answer.destination,seq)
                self.assertLess(answer.destination,len(legs)-2)
                generated.area.check_route((position,legs[answer.destination][:2]),8.)
                return
        self.fail("No diversion was feasible in the generated test survey.")


if __name__=="__main__":
    unittest.main()
