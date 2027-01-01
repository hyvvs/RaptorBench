"""Wind-response checks with lagged synthetic airspeed, independent of PX4."""
from collections import deque
from dataclasses import replace
import math
import random
from statistics import mean
import unittest

if __package__:
    from . import flight_dynamics as d, test_local_guidance as local
else:
    import flight_dynamics as d, test_local_guidance as local


WINDS=((0.,0.),(0.,-.7),(0.,.7),(-.7,0.),(.7,0.))
SEEDS=range(41,45)


class WindResponse(unittest.TestCase):
    def setUp(self):
        self.air=d.AirMotion()
        self.limits=replace(local.limits(),max_eas=13.,max_ground=16.,radius_m=20.,
                            horizon_m=31.,scan_range_m=39.)
        self.track=(1,3,'kite')

    def request(self,i,*,eas=9.,request=10.,rate=0.,gap=7.,roll=0.,along=-.6,
                encounter=1,state='FOLLOW',pose_i=None,climb=0.):
        p=local.pose(100.+(i if pose_i is None else pose_i)*.1,eas=eas,
                     north_mps=eas+along,roll=roll,climb=climb)
        f=local.g.Fix(100.+i*.1,(0.,p.north+55.+gap,100.),55.+gap,.5,self.track,encounter)
        previous=local.g.Command(0.,100.,request,state,f.distance,self.track,'')
        self.air.observe(p)
        return self.air.airspeed(p,(0.,f.distance,0.),(0.,p.north_mps+rate,0.),
                                 gap,.5,55.,0.,previous=previous,fix=f,limits=self.limits)

    def test_only_persistent_bounded_lag_with_real_excess_range(self):
        for along in (-.6,.6):
            with self.subTest(along=along):
                self.air=d.AirMotion()
                for i in range(60):
                    _,rate=self.request(i,along=along)
                    self.assertAlmostEqual(rate,0.)
                    self.assertLessEqual(self.air.range_trim,.7*self.limits.response_s*self.limits.slew)
                self.assertGreater(self.air.range_trim,.35)
                self.assertEqual(self.air.accel_damping,0.)
                self.request(60,along=along,request=9.)
                self.assertEqual(self.air.range_trim,0.)

    def test_no_trim_on_loss_change_descent_closure_or_limit(self):
        for change in (dict(gap=.3),dict(gap=-1.),dict(roll=.6),dict(rate=-1.),
                       dict(encounter=2),dict(state='AVOID'),dict(request=13.),dict(climb=-.2)):
            with self.subTest(change=change):
                self.air=d.AirMotion()
                for i in range(24):
                    self.request(i)
                self.assertGreater(self.air.report()['range_trim_mps'],0.)
                self.request(24,**change)
                self.assertEqual(self.air.range_trim,0.)

    def test_repeated_timestamps_add_no_evidence(self):
        for pose_i,frame_i in ((19,20),(20,19),(19,19)):
            with self.subTest(pose=pose_i,frame=frame_i):
                self.air=d.AirMotion()
                for i in range(20):
                    self.request(i)
                old=self.air.range_trim
                self.request(frame_i,pose_i=pose_i)
                self.assertGreater(old,0.)
                self.assertEqual(self.air.range_trim,old)

    def test_damping_requires_closure_and_acceleration(self):
        for rate,accel in ((-1.,.04),(-1.,0.),(.5,.04)):
            with self.subTest(rate=rate,accel=accel):
                self.air=d.AirMotion()
                for i in range(25):
                    self.request(i,eas=9.+i*accel,rate=rate,request=11.)
                damping=self.air.report()['accel_damping_mps']
                self.assertEqual(damping>0.,rate<0. and accel>0.)
                self.assertLessEqual(damping,.5*self.limits.slew)
                self.air.clear_track()
                self.assertEqual(self.air.accel_damping,0.)
                self.assertEqual(self.air.range_trim,0.)

    def run_wind(self,wind,seed,enabled,loss=.7):
        """One-dimensional range loop, constant crosswind and variable gusts.

        Feed the measured airspeed, ground speed and noisy observations to
        the production speed controller. Apply a four-tick delay, one-second
        response and constant speed loss. This omits the steering planner.
        """
        rng=random.Random(seed)
        lim=self.limits
        air=d.AirMotion()
        if not enabled:
            air._wind_feedback=lambda *args: None
        previous=local.g.Command(0.,100.,9.,'FOLLOW',58.,self.track,'')
        queue=deque([9.]*4)
        speed=9.
        gap=4.
        ranges=deque(maxlen=13)
        errors=[]
        cross,along=wind
        for i in range(450):
            t=i*.1
            gust=.5*math.sin(1.7*t) if seed%2 else 0.
            ground=math.sqrt(speed**2-cross**2)+along+gust
            p=local.pose(t=t,eas=speed,north_mps=ground,yaw=-math.asin(cross/speed))
            air.observe(p)
            bird=9.+.5*math.sin(.55*t)
            error=1.5
            length=gap+55.+rng.uniform(-.45,.45)*error
            ranges.append((t,length))
            estimated=bird-ground
            if len(ranges)>4:
                mid=(ranges[0][0]+ranges[-1][0])*.5
                estimated=sum((x-mid)*y for x,y in ranges)/sum((x-mid)**2 for x,_ in ranges)
            fix=local.g.Fix(t,(0.,length,100.),length,error,self.track,1)
            g=length-55. if abs(length-55.)>error else 0.
            ask,_=air.airspeed(p,(0.,length,0.),(0.,ground+estimated,0.),g,error,55.,0.,
                               previous=previous,fix=fix,limits=lim)
            if g<=0:
                ask=min(ask,previous.eas,speed)
            if ask>previous.eas:
                ask=previous.eas+(ask-previous.eas)*(-math.expm1(-.1/.16))
            ask=d.bounded(ask,local.g.reference_floor(previous.eas,lim),lim.max_eas)
            ask=d.bounded(ask,previous.eas-lim.slew*.1,previous.eas+lim.slew*.1)
            previous=replace(previous,eas=ask)
            queue.append(ask)
            speed+=(queue.popleft()-loss-speed)*(-math.expm1(-.1))
            if not lim.min_eas<=speed<=lim.max_eas:
                raise ValueError('Measured speed outside test envelope')
            gap+=(bird-ground)*.1
            self.assertGreater(55.+gap-error,local.cfg().minimum)
            errors.append(abs(gap))
        return mean(errors)

    def test_paired_distance_error_under_variable_ground_drift(self):
        # Independent noise realizations, same disturbance in both arms.
        def error(enabled):
            return mean(self.run_wind(wind,seed,enabled)
                        for wind in WINDS for seed in SEEDS)
        self.assertLess(error(True),error(False))


def comparison(loss):
    """Report out-of-envelope cases separately from paired error."""
    trial=WindResponse()
    trial.setUp()
    report=[]
    for wind in WINDS:
        errors=[[],[]]
        failures=[[],[]]
        for seed in SEEDS:
            pair=[]
            for arm in (0,1):
                try:
                    pair.append(trial.run_wind(wind,seed,bool(arm),loss))
                except ValueError as exc:
                    if str(exc)!='Measured speed outside test envelope':
                        raise
                    failures[arm].append(seed)
            if len(pair)==2:
                for values,entry in zip(errors,pair):
                    values.append(entry)
        report.append(dict(speed_loss=loss,wind=wind,paired=len(errors[0]),
                           before_after_error_m=[round(mean(a),5) if a else None for a in errors],
                           before_after_failed_seeds=failures))
    return report


if __name__=='__main__':
    import sys
    if sys.argv[1:]==['--compare']:
        import json
        print(json.dumps(comparison(.7)+comparison(.8),indent=2))
    else:
        unittest.main()
