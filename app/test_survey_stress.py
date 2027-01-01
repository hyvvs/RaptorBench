"""Deterministic local-planner stress runs. No PX4, hardware or field data.

The synthetic level aircraft has a fixed command delay, ideal crab correction
for a constant east wind, bounded turns and a clear 360-degree scan. The
bird flies a sinusoidal heading at constant ground speed. Range perturbations
and missing frames are injected after an ideal body-frame measurement.
"""
from collections import deque
from dataclasses import replace
import math
import unittest

if __package__:
    from . import test_guidance_flight as sim
else:
    import test_guidance_flight as sim


DT = sim.DT
GAPS = ((29,32,"ambiguous"),(83,87,"lost"))  # 10 Hz, end excluded


def disturbed_flight(direction,steps=151):
    lim = sim.limits()
    planner = sim.g.Planner(sim.area(),lim,sim.cfg())
    speed = lim.cruise_eas
    wind = direction*.7
    p = sim.Pose(100.,0.,0.,lim.survey_amsl,wind,speed,0.,speed,0.,0.,0.)
    bird = (0.,60.)
    initial = sim.g.Command(0.,p.alt,speed,"INITIAL",None,None,"")
    queue = deque([initial]*round(lim.response_s/DT))
    for i in range(steps):
        gap = next((state for start,end,state in GAPS if start<=i<end),None)
        generation = 1+sum(i>=end for _,end,_ in GAPS)
        if gap:
            image = replace(sim.camera(i,t=p.stamp),state=gap,generation=generation)
        else:
            real = sim.observe(p,bird,i)
            if real.state!="tracking":
                raise AssertionError(f"Unscheduled loss of field of view at frame {i}")
            # Bounded deterministic radial noise inside the ±0.5 m interval.
            distance = real.range_m + .11*math.sin(1.7*i) + .05*math.cos(.65*i)
            xyz = tuple(v*distance for v in real.ray_frd)
            image = replace(sim.camera(i,xyz,p.stamp),generation=generation,encounter=7)
        cmd = planner.step(p,sim.sweep(),image,p.stamp)
        yield i,p,bird,image,cmd,planner
        queue.append(cmd)
        delayed = queue.popleft()
        crab = math.asin(wind*math.cos(delayed.course)/p.eas)
        air = sim.advance(p,replace(delayed,course=delayed.course-crab),lim)
        p = replace(air,east=air.east+wind*DT,east_mps=air.east_mps+wind)
        heading = math.radians(16)*math.sin(math.tau*(i+.5)*DT/10.)
        bird = bird[0]+9*DT*math.sin(heading),bird[1]+9*DT*math.cos(heading)


class SurveyStress(unittest.TestCase):
    def test_wind_turns_stereo_jitter_and_repeated_interruptions(self):
        lim = sim.limits()
        for direction in (-1,1):
            with self.subTest(wind_sign=direction):
                prev = lim.cruise_eas
                states,errors,courses = [],[],[]
                captures,fitted,held=[],[],[]
                for i,p,bird,image,cmd,planner in disturbed_flight(direction):
                    true_distance = math.dist((p.east,p.north),bird)
                    self.assertGreater(true_distance,sim.cfg().minimum)
                    self.assertTrue(lim.min_eas <= cmd.eas <= lim.max_eas)
                    self.assertLessEqual(abs(cmd.eas-prev),lim.slew*DT+1e-8)
                    self.assertLessEqual(math.degrees(abs(p.roll)),lim.max_bank_deg)
                    self.assertLessEqual(math.hypot(p.east_mps,p.north_mps),lim.max_ground)
                    self.assertAlmostEqual(cmd.altitude,lim.survey_amsl)
                    if image.state!="tracking":
                        self.assertEqual(cmd.state,"LOST")
                        self.assertIsNone(cmd.distance)
                        self.assertIsNone(cmd.track)
                        self.assertIsNone(planner.track.velocity)
                        self.assertTrue(planner.pending)
                        self.assertLessEqual(cmd.eas,prev)
                        self.assertAlmostEqual(cmd.course,math.atan2(p.east_mps,p.north_mps))
                    else:
                        self.assertLessEqual(abs(cmd.distance-true_distance),.161)
                        self.assertEqual(cmd.track[0],image.generation)
                    prev = cmd.eas
                    states.append(cmd.state)
                    captures.append(image.capture_s)
                    fitted.append(planner.track.velocity is not None)
                    held.append(bool(planner.pending))
                    errors.append(abs(true_distance-sim.cfg().desired))
                    courses.append(cmd.course)
                for start,end,_ in GAPS:
                    self.assertEqual(states[start-1],"FOLLOW")
                    self.assertEqual(states[end:end+4],["ACQUIRE"]*4)
                    # The fit still arrives on the fifth fresh frame. An
                    # unresolved earlier position must block FOLLOW until
                    # the first sample at least 1 s after the pre-gap fix.
                    self.assertEqual(fitted[end:end+5],[False]*4+[True])
                    release=next(i for i in range(end,end+8)
                                 if captures[i]-captures[start-1]>=1.)
                    self.assertEqual(held[end:release+1],[True]*(release-end)+[False])
                    self.assertEqual(states[end:release],["ACQUIRE"]*(release-end))
                    self.assertEqual(states[release],"FOLLOW")
                self.assertFalse(planner.pending)
                self.assertEqual(states[-30:],["FOLLOW"]*30)
                self.assertLess(max(errors[-30:]),2.)
                self.assertGreater(max(courses)-min(courses),math.radians(10))

    def test_minimum_guard_during_reacquisition_and_follow(self):
        # Fault injection at the next frame, not a physically modelled dive.
        # The central estimate clears the limit but the near bound touches it.
        for steps in (32,60):
            with self.subTest(steps=steps):
                for i,p,_,_,last,planner in disturbed_flight(1,steps):
                    pass
                self.assertEqual(last.state,"LOST" if steps==32 else "FOLLOW")
                now = p.stamp+DT
                sample = sim.camera(i+1,(sim.cfg().minimum+.5,0.,0.),now)
                with self.assertRaisesRegex(ValueError,"minimum separation"):
                    planner.step(replace(p,stamp=now),sim.sweep(),sample,now)
                self.assertIs(planner.last,last)


if __name__ == "__main__":
    unittest.main()
