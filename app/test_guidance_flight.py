"""Closed-loop geometry regressions with invented data and no devices.

The level, still-air integrator limits turn radius and speed changes. It
does not model PX4, aerodynamic transients or actual sensor coverage.
"""
from collections import deque
from dataclasses import replace
import math
import unittest

if __package__:
    from . import local_guidance as g
    from .flight_input import Pose
    from .test_local_guidance import area, camera, cfg, limits, sweep
else:
    import local_guidance as g
    from flight_input import Pose
    from test_local_guidance import area, camera, cfg, limits, sweep


DT = .1


def advance(p, cmd, lim):
    """Integrate a coordinated level turn over one short step."""
    speed = p.eas + max(-lim.slew*DT, min(lim.slew*DT,cmd.eas-p.eas))
    travel = (p.eas+speed)*.5*DT
    cap = travel/lim.radius_m
    turn = max(-cap, min(cap,math.remainder(cmd.course-p.yaw,math.tau)))
    bearing = p.yaw + turn/2
    yaw = p.yaw+turn
    arc = travel*(math.sin(turn/2)/(turn/2) if turn else 1.)
    return replace(p, stamp=p.stamp+DT, yaw=yaw, eas=speed,
                   east=p.east+arc*math.sin(bearing), north=p.north+arc*math.cos(bearing),
                   east_mps=speed*math.sin(yaw), north_mps=speed*math.cos(yaw),
                   roll=math.atan(speed*turn/(9.80665*DT)))


def observe(p, bird, i):
    """Synthetic camera measures the current bird in the rolling body frame."""
    e,n = bird[0]-p.east, bird[1]-p.north
    forward = e*math.sin(p.yaw)+n*math.cos(p.yaw)
    right = e*math.cos(p.yaw)-n*math.sin(p.yaw)
    if forward <= abs(right):
        return camera(i,t=p.stamp)
    return camera(i,(forward,right*math.cos(p.roll),-right*math.sin(p.roll)),p.stamp)


def scan(p, obstacle):
    """Ideal background with a point contact fixed in the world."""
    clear = sweep()
    if obstacle is None:
        return clear
    east,north = obstacle[0]-p.east, obstacle[1]-p.north
    distance = math.hypot(east,north)
    if distance >= clear.ranges[0]:
        return clear
    sector = round((math.atan2(east,north)-p.yaw)*72/math.tau)%72
    ranges,hits = list(clear.ranges),list(clear.hits)
    ranges[sector] = hits[sector] = distance
    return replace(clear,ranges=tuple(ranges),hits=tuple(hits),nearest_m=distance)


def flight(*, duration=10., turn_deg=0., obstacle=None, separation=60., bird_speed=9.,
           delayed=False):
    lim = limits()
    planner = g.Planner(area(),lim,cfg())
    bird = (0.,separation)
    speed = lim.cruise_eas
    p = Pose(100.,0.,0.,lim.survey_amsl,0.,speed,0.,speed,0.,0.,0.)
    delay_ticks = round(lim.response_s/DT) if delayed else 0
    pending = deque([g.Command(0.,p.alt,speed,"INITIAL",None,None,"")]*delay_ticks)
    for i in range(round(duration/DT)+1):
        t = i*DT
        image = observe(p,bird,i)
        cmd = planner.step(p,scan(p,obstacle),image,p.stamp)
        yield t,p,bird,cmd
        pending.append(cmd)
        p = advance(p,pending.popleft(),lim)
        # Bird starts due north and changes course smoothly over three seconds.
        heading = math.radians(turn_deg)*min(1., max(0.,(t+DT/2-2.)/3.))
        bird = (bird[0]+bird_speed*DT*math.sin(heading),
                bird[1]+bird_speed*DT*math.cos(heading))


class GuidanceFlight(unittest.TestCase):
    def check_run(self, **scenario):
        samples = list(flight(**scenario))
        lim = limits()
        self.assertEqual(len(samples),101)
        prev = lim.cruise_eas
        for t,p,bird,cmd in samples:
            with self.subTest(time=t):
                distance = math.dist((p.east,p.north),bird)
                self.assertIsNotNone(cmd.distance)
                self.assertAlmostEqual(cmd.distance,distance,places=6)
                self.assertGreater(distance,cfg().minimum)
                self.assertTrue(lim.min_eas <= cmd.eas <= lim.max_eas)
                self.assertLessEqual(abs(prev-cmd.eas),lim.slew*DT+1e-8)
                self.assertLessEqual(abs(math.degrees(p.roll)),lim.max_bank_deg)
                self.assertAlmostEqual(cmd.altitude,lim.survey_amsl)
                prev = cmd.eas
        # Check the final second rather than a single ideal instant.
        for _,p,_,cmd in samples[-11:]:
            self.assertEqual(cmd.state,"FOLLOW")
            self.assertLess(abs(cfg().desired-cmd.distance),1.2)
        return samples

    def test_no_route_search_turns_before_fence(self):
        if __package__:
            from .field_area import Area, Shape
        else:
            from field_area import Area, Shape
        lim = limits()
        boundary = Area((Shape(True, ((41., 2.),), 90.),))
        planner = g.Planner(boundary,lim,cfg())
        p = Pose(100.,0.,0.,100.,0.,9.,0.,9.,0.,0.,0.)
        turned = False
        for i in range(180):
            cmd = planner.step(p,sweep(),camera(i,t=p.stamp),p.stamp)
            self.assertIn(cmd.state, ("SEARCH","AVOID"))
            p = advance(p,cmd,lim)
            turned |= abs(p.yaw) > 1.
            self.assertLess(math.hypot(p.east,p.north),90.-lim.margin_m)
        self.assertTrue(turned)
        self.assertGreater(len(planner.visits),6)

    def test_turn_and_distance_feedback_from_both_sides(self):
        for angle,separation,direction in [(35.,60.,1),(-30.,49.,-1)]:
            with self.subTest(angle=angle):
                samples = self.check_run(turn_deg=angle,separation=separation)
                self.assertTrue(all(c.state == "FOLLOW" for _,_,_,c in samples[5:]))
                self.assertGreater(direction*(samples[20][1].eas-limits().cruise_eas),.5)
                self.assertGreater(direction*math.degrees(samples[-1][1].yaw),15.)

    def test_fixed_contact_then_resume_with_response_delay(self):
        obstacle = (0.,25.)
        samples = self.check_run(obstacle=obstacle,turn_deg=35.,delayed=True)
        self.assertEqual(samples[0][-1].state,"AVOID")
        self.assertGreater(sum(c.state == "AVOID" for _,_,_,c in samples),10)
        self.assertGreater(samples[-1][1].north,obstacle[1]+limits().horizon_m)
        # Even subtracting one whole integration step leaves clearance.
        minimum = min(math.dist((p.east,p.north),obstacle) for _,p,_,_ in samples)
        self.assertGreater(minimum-limits().max_ground*DT,limits().margin_m)


if __name__ == "__main__":
    unittest.main()
