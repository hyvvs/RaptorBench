"""Parameterized SIH experiments and independent ground and energy replays.

Only sih_params() and selected friction coefficients supply simulator inputs.
All dimensions, contact curves and energy curves are uncalibrated hypotheses.
The replay follows the *logged* flight. Changing a replay input cannot change
its path, turn a rejected flight into a pass, or certify an operating limit.
See PHYSICS55.md for units, equations and exclusions.
"""
import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import random
import struct

import numpy as np

if __package__:
    from .ulog_timeline import TopicView
else:
    from ulog_timeline import TopicView


G = 9.80665
TOPICS = ('vehicle_status', 'vehicle_local_position_groundtruth', 'vehicle_attitude_groundtruth',
          'actuator_motors', 'actuator_servos', 'actuator_outputs_sim', 'battery_status',
          'position_setpoint_triplet', 'airspeed')
SIH_DEFAULTS = dict(SIH_MASS=.3, SIH_T_MAX=6., SIH_T_TAU=.05, SIH_KDV=.2,
                    SIH_IXX=.00402, SIH_IYY=.0144, SIH_IZZ=.0177, SIH_IXZ=.00046)


def _require(ok, message):
    if not ok:
        raise ValueError(message)


def sih_params(seed):
    """Slight, deterministic variations on PX4 10041, a conventional SIH plane."""
    _require(type(seed) is int, 'Use an integer scenario seed')
    rng = random.Random(seed)
    mass = rng.uniform(.98, 1.02)
    out = dict(SIH_MASS=.3*mass, SIH_T_MAX=6*rng.uniform(.98, 1.02),
               SIH_T_TAU=rng.uniform(.045, .055), SIH_KDV=rng.uniform(.196, .204))
    # Scale the whole tensor together to preserve the products of inertia
    # and positive definiteness for a fixed mass distribution.
    for key in ('SIH_IXX', 'SIH_IYY', 'SIH_IZZ', 'SIH_IXZ'):
        out[key] = SIH_DEFAULTS[key] * mass
    return {key: round(value, 8) for key, value in out.items()}


@dataclass(frozen=True)
class Surface:
    friction: float
    restitution: float
    stroke_m: float
    drag_per_s: float
    snag_factor: float


SURFACES = {
    'short_grass': Surface(.33, .18, .018, .22, .2),
    'long_grass': Surface(.42, .08, .045, .44, 1.8),
    'wet_grass': Surface(.18, .12, .02, .16, .15),
    'dry_soil': Surface(.47, .24, .012, .12, .12),
    'sand': Surface(.56, .06, .038, .36, 1.0),
    'gravel': Surface(.53, .28, .008, .22, .55),
}


@dataclass(frozen=True)
class Airframe:
    """Dimensions relative to a nominal belly contact in body axes, SI units."""
    length_m: float = .90
    span_m: float = .70
    chord_m: float = .21
    empty_kg: float = 1.65  # excludes the battery and research payload
    battery_kg: float = .42
    battery_x_m: float = -.03
    wing_height_m: float = .09
    wing_x_m: float = .025
    tail_x_m: float = -.40
    tail_half_span_m: float = .12
    tail_cant_deg: float = 40.
    prop_hub_x_m: float = -.32
    prop_hub_height_m: float = .15
    prop_radius_m: float = .095
    camera_x_m: float = .27
    lidar_x_m: float = -.055
    computer_x_m: float = .02
    camera_fraction: float = .3
    lidar_fraction: float = .5
    computer_fraction: float = .2
    servo_tau_s: float = .08
    servo_rate_per_s: float = 5.


@dataclass(frozen=True)
class Battery:
    """Unmeasured 4S example, for sensitivity tests only."""
    nominal_wh: float = 59.2
    nominal_v: float = 14.8
    start_fraction: float = 1.
    reserve_fraction: float = .20
    resistance_ohm: float = .052
    thermal_mass_j_per_c: float = 380.
    cooling_w_per_c: float = 1.7
    loss_per_cycle: float = .00045
    cold_loss_per_c: float = .006
    # Usable capacity in Wh from comparable room-temperature discharge tests.
    # Each entry is a (cycle number, measured nominal Wh) pair.
    capacity_history: tuple = ()


@dataclass(frozen=True)
class Loads:
    controller_w: float = 1.6
    computer_base_w: float = 4.
    inference_w: float = 7.
    cameras_w: float = 3.5
    lidar_w: float = 6.5
    navigation_radio_w: float = 1.1
    storage_w: float = .9
    servos_idle_w: float = .4
    servos_dynamic_w: float = 4.
    motor_efficiency: float = .68
    density_kg_m3: float = 1.17


def _check_profile(airframe, pack, loads, payload_kg, ambient_c, cycles):
    _require(isinstance(airframe, Airframe) and isinstance(pack, Battery)
             and isinstance(loads, Loads), 'Expected Airframe, Battery and Loads')
    _require(all(math.isfinite(v) and (k.endswith('_x_m') or v > 0 or (v==0 and k.endswith('_fraction')))
                 for k, v in asdict(airframe).items()), 'Invalid airframe dimensions')
    _require(math.isclose(airframe.camera_fraction+airframe.lidar_fraction+airframe.computer_fraction, 1.),
             'Payload fractions must sum to one')
    _require(0 < airframe.tail_cant_deg < 90 and 0 <= payload_kg <= 10,
             'Invalid tail angle or payload')
    _require(all(math.isfinite(v) and v >= 0 for v in asdict(loads).values())
             and 0 < loads.motor_efficiency <= 1 and loads.density_kg_m3 > 0, 'Invalid load assumptions')
    _require(type(cycles) is int and cycles >= 0 and -50 <= ambient_c <= 60,
             'Invalid battery age or ambient temperature')
    _require(all(math.isfinite(v) and v >= 0 for k, v in asdict(pack).items() if k != 'capacity_history')
             and pack.nominal_wh > 0 and pack.nominal_v > 0 and pack.thermal_mass_j_per_c > 0
             and 0 <= pack.reserve_fraction < 1 and 0 < pack.start_fraction <= 1,
             'Invalid battery parameters')


def capacity(pack, cycles, ambient_c):
    """Measured history, where supplied, replaces the illustrative age curve."""
    history = pack.capacity_history
    if history:
        _require(all(type(i) is int and i >= 0 and 0 < wh < math.inf for i, wh in history)
                 and all(a[0] < b[0] for a, b in zip(history, history[1:])),
                 'Capacity history must be positive and ordered by increasing cycle')
        _require(history[0][0] <= cycles <= history[-1][0], 'No extrapolation beyond measured history')
        aged = float(np.interp(cycles, *zip(*history)))
    else:
        aged = pack.nominal_wh * (1.-pack.loss_per_cycle*cycles)
    usable = aged * (1.-pack.cold_loss_per_c*max(0., 20.-ambient_c))
    _require(0 < usable < math.inf, 'Selected battery case is outside the capacity model')
    return usable


def describe(airframe, payload_kg, density):
    """Geometry only. PX4 still flies its own 10041 aerodynamic model."""
    a = airframe
    mass = a.empty_kg + a.battery_kg + payload_kg
    area = a.span_m*a.chord_m
    # Allocations are sensitivity assumptions, change mounting data as built.
    parts = [(a.empty_kg, 0.), (a.battery_kg, a.battery_x_m), (a.camera_fraction*payload_kg, a.camera_x_m),
             (a.lidar_fraction*payload_kg, a.lidar_x_m), (a.computer_fraction*payload_kg, a.computer_x_m)]
    cg = sum(m*x for m, x in parts) / mass
    return dict(shape='provisional V-tail pusher, rectangular wing', dimensions=asdict(a),
                payload_kg=payload_kg, mass_kg=mass, cg_x_m=cg, wing_area_m2=area,
                aspect_ratio=a.span_m**2/area, wing_loading_n_m2=mass*G/area,
                mounted_pitch_inertia_kg_m2=sum(m*(x-cg)**2 for m, x in parts),
                # Relationship only. No assumed CLmax or predicted stall speed.
                required_lift_coefficient_at_15mps=2*mass*G/(density*area*15**2))


def surface_replay(horizontal_mps, down_mps, mass_kg, *, surface='short_grass',
                   slope_deg=0., seed=0):
    """Post-contact sensitivity on an inclined plane rising along travel.

    Geometry is local to the contact point. Negative normal velocity means
    this plane recedes faster than the incoming path and cannot be scored.
    """
    _require(surface in SURFACES and type(seed) is int and -20 <= slope_deg <= 20,
             'Unknown surface, invalid seed or slope')
    _require(0 <= horizontal_mps < 150 and 0 <= down_mps < 100 and 0 < mass_kg < 1000,
             'Invalid speed or mass')
    s = SURFACES[surface]
    theta = math.radians(slope_deg)
    normal = horizontal_mps*math.sin(theta) + down_mps*math.cos(theta)
    u = horizontal_mps*math.cos(theta) - down_mps*math.sin(theta)
    rng = random.Random(seed)
    mu = s.friction*rng.uniform(.90, 1.10)
    patch = rng.uniform(.25, 3.)
    result = dict(surface=surface, slope_deg=slope_deg, friction=mu, snag_patch_m=patch,
                  normal_speed_mps=normal, stop_distance_m=None)
    if normal <= 0 or u < 0:
        return dict(result, status='no_forward_intercept')
    g, slope_g = G*math.cos(theta), G*math.sin(theta)
    # Work-energy approximation assuming constant compression over stroke.
    # Never infer a measured peak force from a simulated flight trajectory.
    result.update(normal_energy_j=.5*mass_kg*normal**2,
                  mean_compression_force_n=mass_kg*(g+normal**2/(2*s.stroke_m)))
    rebound = normal*s.restitution
    height = rebound**2/(2*g)
    hops, x, elapsed = 0, 0., 0.
    while rebound > .075:
        t = 2*rebound/g
        if u - slope_g*t < 0:
            return dict(result, status='direction_reversal')
        x += u*t-.5*slope_g*t*t
        elapsed += t
        u -= slope_g*t
        rebound *= s.restitution
        hops += 1
    result.update(hops=hops, first_rebound_m=height, airborne_after_contact_m=x)
    peak, work = 0., 0.
    if mu*g+slope_g <= 0:
        return dict(result, status='no_static_hold')
    while elapsed < 30 and u > .01:
        snag = s.snag_factor*math.exp(-((x-patch)/.14)**2)
        friction = mu*g*(1.+snag)
        decel = friction + slope_g + s.drag_per_s*u
        dt = min(.01, u/decel)
        distance = u*dt-.5*decel*dt*dt
        work += mass_kg*friction*distance
        x += distance
        peak = max(peak, decel)
        u -= decel*dt
        elapsed += dt
    if u > .01:
        return dict(result, status='stop_unresolved')
    return dict(result, status='model_stop', stop_distance_m=x, stop_s=elapsed,
                peak_slide_decel_mps2=peak, friction_work_j=work)


def _rotation(q):
    """Body forward/right/down to north/east/down."""
    q = np.asarray(q, dtype=float)
    _require(q.shape == (4,) and .98 < np.linalg.norm(q) < 1.02, 'Invalid truth quaternion')
    w, x, y, z = q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def clearance(airframe, q, course_rad=0., slope_deg=0.):
    """Signed clearances above a plane through the belly, in metres."""
    theta = math.radians(slope_deg)
    up = np.array([-math.sin(theta)*math.cos(course_rad),
                   -math.sin(theta)*math.sin(course_rad), -math.cos(theta)])
    x, y, z = up @ _rotation(q)
    a = airframe
    wing = x*a.wing_x_m - z*a.wing_height_m - abs(y)*a.span_m/2
    tail = (x*a.tail_x_m - z*(a.wing_height_m+a.tail_half_span_m*math.tan(math.radians(a.tail_cant_deg)))
            - abs(y)*a.tail_half_span_m)
    # Use the entire disk as an envelope, with unknown blade orientation.
    prop = x*a.prop_hub_x_m - z*a.prop_hub_height_m - a.prop_radius_m*math.hypot(y, z)
    return dict(wing_m=float(wing), tail_m=float(tail), prop_disk_m=float(prop))


def _angles(q):
    R = _rotation(q)
    return dict(roll_deg=math.degrees(math.atan2(R[2, 1], R[2, 2])),
                pitch_deg=math.degrees(math.asin(float(np.clip(-R[2, 0], -1, 1)))),
                yaw_deg=math.degrees(math.atan2(R[1, 0], R[0, 0])))


def _stream(log, name, *fields):
    try:
        data = log.read(name)
        t = np.asarray(data['timestamp'], dtype=float)*1.e-6
        series = [np.asarray(data[k], dtype=float) for k in fields]
    except (KeyError, IndexError, StopIteration, AttributeError) as exc:
        raise ValueError(f'Missing {name} field {exc}') from exc
    _require(t.ndim == 1 and len(t) and np.isfinite(t).all() and (np.diff(t)>0).all()
             and all(v.shape == t.shape for v in series), f'Invalid {name} timeline')
    return (t, *series)


def _samples(log, name, grid, max_gap_s, *fields):
    t, *data = _stream(log, name, *fields)
    i = max(0, int(np.searchsorted(t, grid[0], side='right'))-1)
    j = int(np.searchsorted(t, grid[-1]))+1
    window = t[i:j]
    _require(len(window)>1 and abs(window[0]-grid[0]) <= max_gap_s
             and abs(window[-1]-grid[-1]) <= max_gap_s
             and max(np.diff(window)) <= max_gap_s+1.e-6,
             f'Missing {name} coverage')
    # In ActuatorMotors.msg, NaN explicitly means the motor is disarmed.
    # Account for that during launch delay and motor cutoff, and nowhere
    # else. Keep the bit separately so its use is visible in the report.
    if name == 'actuator_motors':
        missing = np.isnan(data[0])
        data[0] = np.where(missing, 0., data[0])
        data.append(missing.astype(float))
    _require(all(np.isfinite(v[i:j]).all() for v in data), f'Non-finite {name}')
    return [np.interp(grid, window, v[i:j]) for v in data]


def _land(log, twin, frame, surface, slope_deg, seed):
    triplet, valid, kind = _stream(log, 'position_setpoint_triplet', 'current.valid', 'current.type')
    land = triplet[(valid==1)&(kind==4)]
    _require(len(land), 'No LAND segment')
    name = 'vehicle_local_position_groundtruth'
    stream = _stream(log, name, 'x', 'y', 'z', 'vx', 'vy', 'vz')
    start = int(np.searchsorted(stream[0], land[0]))
    t, x, y, z, vx, vy, vz = [v[start:] for v in stream]
    _require(len(t)>2 and t[0]-land[0]<.1 and np.diff(t).max()<.1 and z[0]<-1
             and all(np.isfinite(v).all() for v in (x, y, z, vx, vy, vz)), 'Missing LAND trajectory')
    crossing = np.flatnonzero(z >= 0.)
    _require(len(crossing), 'No crossing of SIH ground plane')
    i = int(crossing[0])
    touchdown = t[i-1]+(t[i]-t[i-1])*-z[i-1]/(z[i]-z[i-1])
    near = np.flatnonzero(z[:i] <= -.1)
    _require(len(near) and near[-1]+1 < i and t[i]-t[near[-1]] < 1., 'Missing airborne 10 cm sample')
    k = int(near[-1])
    f = (-.1-z[k])/(z[k+1]-z[k])
    north, east, down = [v[k]+f*(v[k+1]-v[k]) for v in (vx, vy, vz)]
    speed = math.hypot(north, east)
    tail = t >= t[-1]-.5
    _require(t[-1]-touchdown>.5 and np.ptp(z[tail])<.01 and -z[tail].min()<.01
             and np.max(np.hypot(vx[tail], vy[tail]))<.5, 'Stop not observed')
    # Estimate translational deceleration over a 100 ms window to avoid
    # interpreting the one-frame contact constraint as a measured force.
    ts = np.arange(touchdown, t[-1], .05)
    speeds = np.interp(ts, t, np.hypot(vx, vy))
    decel = np.max((speeds[:-2]-speeds[2:])/.1)
    at = [np.interp(touchdown, t, v) for v in (x, y)]
    slide = math.dist(at, (x[i], y[i])) + np.hypot(np.diff(x[i:]), np.diff(y[i:])).sum()
    raised = z[i:] < -.03
    moving = np.flatnonzero((t>=touchdown) & (np.hypot(vx, vy)>.5))
    settled = t[moving[-1]+1] if len(moving) else t[i]
    observed = dict(contact_s=touchdown, speed_10cm_mps=speed, down_10cm_mps=down,
                    slide_m=slide, time_to_below_half_mps_s=settled-touchdown,
                    peak_slide_decel_100ms_mps2=max(0., decel),
                    bounce_count=int(np.sum(raised[1:] & ~raised[:-1])))
    surface_result = surface_replay(speed, down, twin['mass_kg'], surface=surface,
                                    slope_deg=slope_deg, seed=seed)
    # Interpolate the quaternion using the shorter arc around each query.
    tm, *qs = _stream(log, 'vehicle_attitude_groundtruth', *[f'q[{j}]' for j in range(4)])
    Q = np.column_stack(qs)
    def attitude(s):
        j = int(np.searchsorted(tm, s))
        _require(0 < j < len(tm) and tm[j]-tm[j-1] <= .1, 'Missing landing attitude')
        b = Q[j] if Q[j]@Q[j-1] >= 0 else -Q[j]
        return Q[j-1] + (b-Q[j-1])*(s-tm[j-1])/(tm[j]-tm[j-1])
    q, final = attitude(touchdown), attitude(t[-1]-.1)
    observed.update(contact_attitude=_angles(q), stop_attitude=_angles(final))
    course = math.atan2(east, north)
    envelope = clearance(frame, q, course, slope_deg)
    return dict(observed=observed, model=surface_result, contact_clearance=envelope,
                overlap=[key for key, value in envelope.items() if value <= 0])


def _phase(nav):
    if 23 <= nav <= 30:
        return 'survey'
    return {3: 'mission', 5: 'return', 18: 'landing', 17: 'launch'}.get(int(nav), 'other')


def _actuators(log, mid):
    """Use normalized simulator outputs when logged, otherwise allocator setpoints."""
    if log.has('actuator_outputs_sim'):
        *servos, motor = _samples(log, 'actuator_outputs_sim', mid, .35,
                                  *[f'output[{i}]' for i in range(4)])
        source = 'actuator_outputs_sim'
        disarmed = None
    else:
        servos = _samples(log, 'actuator_servos', mid, .35, 'control[0]', 'control[1]', 'control[2]')
        motor, disarmed = _samples(log, 'actuator_motors', mid, .35, 'control[0]')
        source = 'actuator_motors + actuator_servos'
    _require(np.min(motor) >= 0 and np.max(motor) <= 1.001
             and np.max(np.abs(servos)) <= 1.001, 'Invalid normalized control input')
    return np.minimum(motor, 1.), np.array(servos), source, disarmed


def _response(motor, servos, dt, tau, frame):
    """Model bench sensitivity to V-tail mixing and servo travel lag."""
    aileron, pitch, yaw = servos
    # Test the travel needed for a unit-magnitude pitch and yaw request
    # projected onto each hypothetical tail panel. Record any clipping.
    angle = math.radians(frame.tail_cant_deg)
    symmetric = pitch*math.cos(angle)
    differential = yaw*math.sin(angle)
    demand = np.column_stack((aileron, symmetric+differential, symmetric-differential))
    limited = np.clip(demand, -1., 1.)
    actual = np.zeros_like(limited)
    throttle = np.zeros_like(motor)
    motor_gain = 1.-math.exp(-dt/tau)
    gain = 1.-math.exp(-dt/frame.servo_tau_s)
    step = frame.servo_rate_per_s*dt
    for i, request in enumerate(motor):
        # The previous state for i == 0 is the initialized zero row.
        throttle[i] = throttle[i-1]+motor_gain*(request-throttle[i-1])
        delta = gain*(limited[i]-actual[i-1])
        actual[i] = actual[i-1] + np.maximum(-step, np.minimum(step, delta))
    movement = np.abs(np.diff(actual, axis=0, prepend=np.zeros((1, 3))))
    fraction = movement.mean(axis=1)/step
    return throttle, fraction, dict(
        clipped_tail_s=dt*int(np.sum((np.abs(demand[:, 1:])>1).any(axis=1))),
        rms_normalized_tail_lag=float(np.mean((limited[:, 1:]-actual[:, 1:])**2)**.5),
        normalized_servo_travel=float(movement.sum()))


def _battery_history(power, dt, pack, available, ambient_c):
    """Nominal-voltage loss and single thermal mass model. No PX4 commands."""
    current = power/pack.nominal_v
    watts_loss = pack.resistance_ohm*current**2
    consumed = np.cumsum((power+watts_loss)*dt/3600.)
    remaining = available*pack.start_fraction-consumed
    hit = np.flatnonzero(remaining < available*pack.reserve_fraction)
    c, h = pack.thermal_mass_j_per_c, pack.cooling_w_per_c
    cooling = math.exp(-dt*h/c)
    warming = (1.-cooling)/h if h else dt/c
    temperature, peak = ambient_c, ambient_c
    for q in watts_loss:
        temperature = ambient_c + cooling*(temperature-ambient_c) + warming*q
        peak = max(temperature, peak)
    return watts_loss, dict(remaining_wh=max(0., remaining[-1]), unmet_wh=max(0., -remaining[-1]),
                            peak_temperature_c=peak, end_temperature_c=temperature,
                            avg_current_a=float(np.mean(current)), peak_current_a=float(np.max(current)),
                            reserve_crossed_s=(int(hit[0])+1)*dt if len(hit) else None)


def _energy(log, frame, pack, loads, sih, cycles, ambient_c, usable_s, return_s):
    t, armed, nav = _stream(log, 'vehicle_status', 'arming_state', 'nav_state')
    indices = np.flatnonzero(armed == 2)
    _require(len(indices) and indices[-1] > indices[0], 'No sustained arm interval')
    i, j = int(indices[0]), int(indices[-1])
    _require(np.all(armed[i:j+1] == 2), 'Multiple arm intervals')
    final = min(j+1, len(t)-1)
    _require(np.diff(t[i:final+1]).max() < 1 and np.isfinite(nav[i:final+1]).all(),
             'Missing vehicle status while armed')
    duration = t[final]-t[i]
    n = math.ceil(duration*10)
    dt = duration/n
    mid = t[i]+(np.arange(n)+.5)*dt
    selected = nav[np.searchsorted(t, mid, side='right')-1]
    phase = np.array([_phase(int(s)) for s in selected], dtype='U8')
    try:
        triplet, valid, kind = _stream(log, 'position_setpoint_triplet', 'current.valid', 'current.type')
        land = triplet[(valid==1)&(kind==4)&(triplet>=t[i])]
        if len(land):
            phase[mid>=land[0]] = 'landing'
    except ValueError:
        # Keep energy for a partial flight without a recorded landing.
        pass
    motor, servo, source, disarmed = _actuators(log, mid)
    speed, = _samples(log, 'airspeed', mid, 1.2, 'true_airspeed_m_s')
    _require(speed.min()>=0 and sih.get('SIH_T_TAU', 0)>0 and sih.get('SIH_T_MAX', 0)>0,
             'Missing SIH thrust, lag or valid airspeed')
    throttle, movement, response = _response(motor, servo, dt, sih['SIH_T_TAU'], frame)
    thrust = sih['SIH_T_MAX']*throttle
    disk = math.pi*frame.prop_radius_m**2
    induced = .5*(speed+np.sqrt(speed**2+2*thrust/(loads.density_kg_m3*disk)))
    observing = phase=='survey'
    components = dict(
        propulsion=thrust*induced/loads.motor_efficiency,
        controller=np.full(n, loads.controller_w),
        computer=loads.computer_base_w + observing*loads.inference_w,
        cameras=np.full(n, loads.cameras_w), lidar=np.full(n, loads.lidar_w),
        navigation_radio=np.full(n, loads.navigation_radio_w),
        storage=observing*loads.storage_w,
        servos=loads.servos_idle_w+movement*loads.servos_dynamic_w)
    power = np.sum(list(components.values()), axis=0)
    available = capacity(pack, cycles, ambient_c)
    losses, thermal = _battery_history(power, dt, pack, available, ambient_c)
    components['battery_loss'] = losses
    total = power+losses
    by_part = {k: float(v.sum()*dt/3600.) for k,v in components.items()}
    segments = {}
    for key in np.unique(phase):
        watts = total[phase==key]
        segments[str(key)] = dict(s=len(watts)*dt, wh=float(watts.sum()*dt/3600.), avg_w=float(watts.mean()))
    survey_s = int(observing.sum())*dt
    _require(usable_s is None or usable_s <= survey_s + .5, 'Usable time exceeds recorded survey')
    # Scenario budget at the end of the survey. Use only samples then
    # available. Do not infer the future return cost from later telemetry.
    budget = None
    if observing.any():
        stop = np.flatnonzero(observing)[-1]+1
        left = available*(pack.start_fraction-pack.reserve_fraction)-total[:stop].sum()*dt/3600.
        p = float(np.percentile(total[:stop], 95))
        budget = dict(recovery_allowance_s=return_s, assumed_return_w=p,
                      remaining_above_reserve_wh=left, return_budget_wh=p*return_s/3600.,
                      survey_time_after_return_allowance_s=max(0., left*3600.-p*return_s)/p if p else None,
                      below_return_allowance=bool(left*3600. < p*return_s))
    used = float(total.sum()*dt/3600.)
    return dict(control_source=source, duration_s=duration, sample_interval_s=dt,
                motor_disarm_signal_s=disarmed.sum()*dt if disarmed is not None else None,
                through_disarm=bool(armed[final]==1), response=response,
                components_wh=by_part, phases=segments, total_wh=used,
                instantaneous_peak_w=float(total.max()), battery=thermal,
                capacity_wh=available, avg_w=float(total.mean()),
                observation_budget_at_survey_end=budget,
                scenario_remaining_to_reserve_s=max(0., thermal['remaining_wh']-available*pack.reserve_fraction)
                                                *3600./total.mean() if used else None,
                usable_s=usable_s, mission_wh_per_usable_minute=used*60./usable_s if usable_s else None)


def _battery_observations(log):
    t, voltage, remaining = _stream(log, 'battery_status', 'voltage_v', 'remaining')
    _require(len(t)>=2 and np.isfinite(voltage).all() and np.min(voltage)>0
             and np.isfinite(remaining).all() and np.min(remaining)>=0 and np.max(remaining)<=1,
             'Invalid simulated battery samples')
    return dict(samples=len(t), min_voltage_v=voltage.min(), min_remaining_fraction=remaining.min(),
                max_gap_s=np.diff(t).max())


def _plain(obj):
    """Round report output, preserving the original values in all calculations."""
    if isinstance(obj, dict):
        return {k: _plain(v) for k,v in obj.items()}
    if isinstance(obj, (tuple, list)):
        return [_plain(item) for item in obj]
    if isinstance(obj, (float, np.floating)):
        _require(math.isfinite(obj), 'Non-finite diagnostic')
        return round(float(obj), 8)
    return obj


def analyse(source, *, seed=0, surface='short_grass', slope_deg=0., ambient_c=20.,
            cycles=0, payload_kg=0., usable_s=None, airframe=Airframe(), battery=Battery(),
            loads=Loads(), return_s=240., expected_params=None):
    """Audit a pyulog.ULog instance, a .ulg file, or a single SIH trial directory.

    Surface, shape and energy diagnostics are independent replays. A report's
    evidence status describes input completeness only, never flight success.
    """
    _check_profile(airframe, battery, loads, payload_kg, ambient_c, cycles)
    _require(type(seed) is int and surface in SURFACES and -20 <= slope_deg <= 20,
             'Choose a known surface, integer seed and valid slope')
    _require((usable_s is None or 0 <= usable_s < math.inf) and 0 <= return_s < math.inf,
             'Invalid observation or recovery duration')
    twin = describe(airframe, payload_kg, loads.density_kg_m3)
    missing = []
    result = dict(scope='SIH telemetry with uncalibrated sensitivity replays',
                  evidence='missing', missing=missing, sih={}, energy=None, landing=None,
                  twin=twin, inputs=dict(seed=seed, surface=surface, slope_deg=slope_deg,
                                         cycles=cycles, ambient_c=ambient_c, battery=asdict(battery),
                                         loads=asdict(loads), return_s=return_s, usable_s=usable_s))
    if isinstance(source, (str, Path)):
        import pyulog
        parse_error = getattr(pyulog, 'ULogException', ValueError)
        path = Path(source)
        if path.is_dir():
            paths = list(path.glob('log/*/*.ulg'))
            if len(paths)!=1:
                missing.append('Expected one ULog in trial')
                return _plain(result)
            path = paths[0]
        try:
            with path.open('rb') as stream:
                digest = hashlib.sha256()
                for chunk in iter(lambda: stream.read(1024*1024), b''):
                    digest.update(chunk)
                result['ulog_sha256'] = digest.hexdigest()
                stream.seek(0)
                log = pyulog.ULog(stream, message_name_filter_list=list(TOPICS))
        except (OSError, ValueError, IndexError, KeyError, TypeError, struct.error, parse_error) as exc:
            missing.append('ULog unavailable: '+type(exc).__name__)
            return _plain(result)
    else:
        log = source
    if not hasattr(log, 'initial_parameters'):
        missing.append('No ULog metadata')
        return _plain(result)
    if getattr(log, 'file_corruption', False) or getattr(log, 'dropouts', None):
        missing.append('PX4 log corruption or dropout')
    sih = result['sih']
    for k in SIH_DEFAULTS:
        v = log.initial_parameters.get(k)
        if v is not None and math.isfinite(v):
            sih[k] = float(v)
        else:
            missing.append('Missing '+k)
    if expected_params is not None:
        _require(set(expected_params).issubset(SIH_DEFAULTS), 'Only SIH replay inputs can be verified')
        mismatch = [k for k, v in expected_params.items()
                    if k not in sih or not math.isclose(v, sih[k], rel_tol=1.e-5, abs_tol=1.e-8)]
        result['parameter_mismatches'] = mismatch
        if mismatch:
            missing.append('Unexpected SIH settings')
    # ULog can repeat the initial, nondefault SIH values on the first
    # parameter update. Reject any different value, even a transient one.
    if any(name in SIH_DEFAULTS and value != log.initial_parameters.get(name)
           for _, name, value in getattr(log, 'changed_parameters', [])):
        missing.append('SIH parameters changed in flight')
    topics = TopicView(log)
    result['identical_repeats_removed'] = topics.removed
    try:
        sih['battery'] = _battery_observations(topics)
    except ValueError as exc:
        missing.append(str(exc))
    try:
        result['energy'] = _energy(topics, airframe, battery, loads, sih, cycles, ambient_c, usable_s, return_s)
        if not result['energy']['through_disarm']:
            missing.append('Energy interval ended before disarm')
    except ValueError as exc:
        missing.append('Energy: '+str(exc))
    try:
        result['landing'] = _land(topics, twin, airframe, surface, slope_deg, seed)
    except ValueError as exc:
        missing.append('Landing: '+str(exc))
    if sih or result['energy'] or result['landing']:
        result['evidence'] = 'partial' if missing else 'complete'
    return _plain(result)


def read_profile(profile):
    """Load optional replay overrides, including parts55's selected payload."""
    data = json.loads(Path(profile).read_text(encoding='utf-8'))
    models = {'airframe': Airframe, 'battery': Battery, 'loads': Loads}
    _require(isinstance(data, dict) and set(data) <= {*models, 'payload_kg', 'ambient_c', 'cycles'},
             'Unknown profile group')
    return {k: models[k](**v) if k in models else v for k, v in data.items()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='An isolated PX4 SIH trial directory or ULog')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--surface', choices=SURFACES, default='short_grass')
    parser.add_argument('--slope-deg', type=float, default=0.)
    parser.add_argument('--ambient-c', type=float, default=argparse.SUPPRESS)
    parser.add_argument('--cycles', type=int, default=argparse.SUPPRESS)
    parser.add_argument('--payload-kg', type=float, default=argparse.SUPPRESS)
    parser.add_argument('--usable-s', type=float)
    parser.add_argument('--return-s', type=float, default=240.)
    parser.add_argument('--profile', type=Path, help='JSON with study overrides or a parts55 selection')
    args = vars(parser.parse_args())
    profile = args.pop('profile')
    if profile:
        args = {**read_profile(profile), **args}
    report = analyse(**args)
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(0 if report['evidence']=='complete' else 1)
