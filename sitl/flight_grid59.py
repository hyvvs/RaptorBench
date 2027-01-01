"""Seeded offline component checks. No transport, wall-clock changes or aircraft."""
from dataclasses import replace
import math
from pathlib import Path
import random
import struct
import sys
from types import SimpleNamespace

if __package__:
    from . import physics55 as physics
else:
    import physics55 as physics

APP = str(Path(__file__).resolve().parents[1]/'app')
if APP not in sys.path:
    sys.path.insert(0, APP)
import flight_health
import hand_launch


LAUNCH = ('profile', 'timing_mismatch', 'detector_disabled', 'disarm_window',
          'aborted_takeoff', 'belly_slide', 'descending_ground', 'wing_clear', 'wing_contact')
BATTERY = ('ample_charge', 'low_charge', 'short_time', 'rapid_drain', 'sample_gap',
           'cold_pack', 'capacity_history', 'out_of_history')


def _result(scenario, expected, actual, **metrics):
    return dict(passed=bool(expected == actual), scenario=scenario,
                detail=f'Expected {expected}, observed {actual}.', **metrics)


def _float32(x):
    return struct.unpack('<f', struct.pack('<f', x))[0]


def _release(rng, scene):
    # Synthetic readback only, using the same numeric representation as PX4.
    site = SimpleNamespace(trigger_mps2=rng.uniform(12., 50.), trigger_s=rng.uniform(.05, .5),
                           motor_delay_s=rng.uniform(.15, 2.), preflight_disarm_s=rng.uniform(7., 18.),
                           launch_timeout_s=rng.uniform(24., 30.))
    params = dict(FW_LAUN_DETCN_ON=1, COM_THROW_EN=0, FW_THR_IDLE=0., FW_THR_MIN=0.,
                  FW_LAUN_AC_THLD=_float32(site.trigger_mps2), FW_LAUN_AC_T=_float32(site.trigger_s),
                  FW_LAUN_MOT_DEL=_float32(site.motor_delay_s),
                  COM_DISARM_PRFLT=_float32(site.preflight_disarm_s),
                  COM_SPOOLUP_TIME=_float32(rng.uniform(.5, 3.)))
    expected = 'valid profile'
    if scene == 'timing_mismatch':
        params['FW_LAUN_MOT_DEL'] += .125
        expected = 'motor delay mismatch'
    elif scene == 'detector_disabled':
        params['FW_LAUN_DETCN_ON'] = 0
        expected = 'detector mismatch'
    elif scene == 'disarm_window':
        site.launch_timeout_s = site.preflight_disarm_s
        expected = 'invalid launch window'
    elif scene == 'aborted_takeoff':
        expected = 'ground after takeoff'
    monitor = hand_launch.Monitor(site)
    try:
        monitor.configure(params)
        if monitor.window != params['COM_SPOOLUP_TIME']+params['COM_DISARM_PRFLT']:
            return _result(scene, expected, 'wrong launch window')
        monitor.landed_state(hand_launch.c.MAV_LANDED_STATE_TAKEOFF)
        state = (hand_launch.c.MAV_LANDED_STATE_ON_GROUND if scene == 'aborted_takeoff'
                 else hand_launch.c.MAV_LANDED_STATE_IN_AIR)
        monitor.landed_state(state)
        actual = 'valid profile' if monitor.air_transition else 'unconfirmed takeoff'
    except ValueError as exc:
        # A different guard rejecting the input cannot satisfy this check.
        errors = {'FW_LAUN_MOT_DEL ': 'motor delay mismatch', 'FW_LAUN_DETCN_ON ': 'detector mismatch',
                  'Check PX4 spool': 'invalid launch window', 'Returned to ground': 'ground after takeoff'}
        actual = next((name for prefix, name in errors.items() if str(exc).startswith(prefix)),
                      'unexpected rejection')
    return _result(scene, expected, actual, reviewed_delay_s=round(site.motor_delay_s, 4))


def _belly(rng, scene):
    if scene in ('wing_clear', 'wing_contact'):
        frame = physics.Airframe(span_m=rng.uniform(.6, 1.6), wing_height_m=rng.uniform(.05, .12))
        # Angle at which the lower tip first reaches the horizontal plane.
        edge = math.atan2(frame.wing_height_m, frame.span_m/2)
        contact = scene == 'wing_contact'
        roll = rng.choice((-1, 1))*edge*(rng.uniform(1.05, 1.5) if contact else rng.uniform(.1, .95))
        clearance = physics.clearance(frame, [math.cos(roll/2), math.sin(roll/2), 0., 0.])
        return _result(scene, 'overlap' if contact else 'clear',
                       'overlap' if clearance['wing_m'] < 0 else 'clear',
                       wing_clearance_m=round(clearance['wing_m'], 5), roll_deg=round(math.degrees(roll), 3))
    speed, mass = rng.uniform(6., 14.), rng.uniform(1.5, 3.5)
    surface = rng.choice(tuple(physics.SURFACES))
    if scene == 'descending_ground':
        slope = -rng.uniform(4., 15.)
        down = -speed*math.tan(math.radians(slope))*rng.uniform(.1, .9)
        expected = 'no_forward_intercept'
    else:
        slope, down = rng.uniform(0., 3.), rng.uniform(.15, 1.5)
        expected = 'model_stop'
    result = physics.surface_replay(speed, down, mass, surface=surface, slope_deg=slope,
                                    seed=rng.getrandbits(32))
    actual, stop = result['status'], result['stop_distance_m']
    if actual == 'model_stop':
        # The dissipated friction cannot exceed starting energy on this uphill path.
        if (stop is None or not 0 < stop < math.inf or not 0 < result['stop_s'] <= 30.01
                or not 0 < result['friction_work_j'] <= .5*mass*(speed**2+down**2)+1e-6):
            actual = 'invalid stop evidence'
    elif stop is not None:
        actual = 'unsupported stop estimate'
    return _result(scene, expected, actual, surface=surface, slope_deg=round(slope, 3),
                   stop_m=None if stop is None else round(stop, 4))


def _pack(rng, scene):
    fresh = rng.uniform(45., 100.)
    cycles = rng.randint(40, 250)
    pack = replace(physics.Battery(), nominal_wh=fresh)
    if scene == 'cold_pack':
        temp = rng.uniform(-12., 10.)
        cold = physics.capacity(pack, cycles, temp)
        warm = physics.capacity(pack, cycles, 20.)
        actual = 'reduced capacity' if 0 < cold < warm < fresh else 'invalid capacity'
        return _result(scene, 'reduced capacity', actual, cycles=cycles,
                       ambient_c=round(temp, 2), capacity_wh=round(cold, 3))
    aged = fresh*rng.uniform(.65, .95)
    pack = replace(pack, capacity_history=((0, fresh), (2*cycles, aged)))
    outside = scene == 'out_of_history'
    age = 2*cycles+rng.randint(1, 100) if outside else cycles
    try:
        calculated = physics.capacity(pack, age, 20.)
        actual = 'interpolated' if math.isclose(calculated, .5*(fresh+aged)) else 'incorrect capacity'
    except ValueError as exc:
        actual = 'extrapolation rejected' if 'extrapolation' in str(exc) else 'unexpected rejection'
    return _result(scene, 'extrapolation rejected' if outside else 'interpolated', actual, cycles=age)


def _charge(rng, scene):
    reserve = rng.randint(8, 24)
    floor = reserve+rng.randint(5, 15)
    recovery = rng.uniform(190., 420.)
    start = rng.uniform(75., 100.)
    budget = flight_health.Budget()
    expected = scene in ('low_charge', 'short_time', 'rapid_drain')
    if budget.update(0., start, reserve, floor, recovery):
        return _result(scene, 'initial hold clear', 'premature return')
    if scene == 'sample_gap':
        # A long telemetry break must not become a measured draw rate.
        due = budget.update(rng.uniform(21., 29.), start-20., reserve, floor, recovery)
        if budget.report['draw_pct_min'] is not None:
            return _result(scene, 'draw unknown after gap', 'stale draw carried forward')
    elif scene == 'rapid_drain':
        drop = rng.uniform(.55, .9)
        for t in range(1, 21):
            due = budget.update(float(t), start-t*drop, reserve, floor, recovery)
        if budget.report['draw_pct_min'] is None:
            return _result(scene, 'measured draw', 'missing draw')
    else:
        charge = floor-rng.uniform(0., 3.) if scene == 'low_charge' else start
        # Convert a known time-to-reserve into reported time-to-empty.
        ratio = rng.uniform(.35, .9) if scene == 'short_time' else rng.uniform(1.2, 2.2)
        reported_s = recovery*ratio*charge/(charge-reserve)
        due = budget.update(1., charge, reserve, floor, recovery, reported_s)
    observed = 'return due' if due else 'continue'
    if due and not budget.update(35., 100., reserve, floor, recovery, reported_s=3600.):
        observed = 'return latch lost'
    return _result(scene, 'return due' if expected else 'continue', observed,
                   reserve_pct=reserve, floor_pct=floor, recovery_s=round(recovery, 2))


def run(group: str, seed: int) -> dict:
    if type(seed) is not int or group not in ('launch', 'battery'):
        raise ValueError('Specify launch or battery and an integer seed')
    rng = random.Random(seed)
    if group == 'launch':
        scene = rng.choice(LAUNCH)
        return _release(rng, scene) if scene in LAUNCH[:5] else _belly(rng, scene)
    scene = rng.choice(BATTERY)
    return _charge(rng, scene) if scene in BATTERY[:5] else _pack(rng, scene)
