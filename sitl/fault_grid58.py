"""Seeded software fault challenges. No PX4 process, address, device or actuator.

The actual scanner, motion fit, timing guard and Return checks receive synthetic
evidence. Every scenario has an explicit expected disposition. An unrelated
exception can never satisfy a required veto.
"""
from dataclasses import replace
import math
from pathlib import Path
import random
import sys
from types import SimpleNamespace as NS

import numpy as np

_APP = str(Path(__file__).resolve().parents[1]/'app')
if _APP not in sys.path:
    sys.path.insert(0, _APP)
import bird_stream
import field_area
import flight_health
import flight_input
import horizon_scan as scan
import livox_input
import local_guidance as guidance
import px4_bridge
import route_recovery


CASES = {
    'sensor': ('clear_sector', 'tagged_contact', 'blind_sector', 'null_returns',
               'scan_gap', 'scan_replay', 'scan_stale', 'scan_restarted',
               'clear_fit', 'stereo_uncertain', 'camera_ambiguous', 'camera_switched',
               'camera_stale', 'camera_replay', 'pose_desync'),
    'recovery': ('reviewed_route', 'new_search_frame', 'retained_contact',
                 'ambiguous_bird', 'crossing_bird', 'lost_bird', 'superseded_scan',
                 'new_detection', 'late_review', 'altitude_shortfall',
                 'changed_course', 'pilot_takeover', 'bridge_loss'),
    'telemetry': ('steady', 'transient_delay', 'queued_attitude', 'queued_position',
                  'source_freeze', 'lost_topic', 'receipt_expiry', 'request_gap',
                  'bridge_gap', 'output_sequence', 'lost_evidence', 'clock_jump')
}


def _outcome(case, expected, actual, **metrics):
    return dict(passed=bool(expected == actual), scenario=case,
                detail=f'Expected {expected}, observed {actual}.', **metrics)


def _verdict(action, reason, accepted='accepted'):
    try:
        action()
    except ValueError as exc:
        return 'veto' if reason and reason in str(exc) else 'different error'
    return accepted


def _cfg():
    return NS(selection=NS(digest='b'*64, class_id=1, label='bird'), desired=55., minimum=12.)


def _pose(t, x=0., y=0.):
    return flight_input.Pose(t, x, y, 100., 0., 9., 0., 9., 0., 0., 0.)


def _camera(i, t, distance=None, state='searching'):
    base = bird_stream.Sample(i, t, state, 1, 'b'*64, 1, 'bird')
    if distance is None:
        return base
    return replace(base, state='tracking', identity=(1, 2), ray_frd=(1., 0., 0.),
                   xyz_frd=(distance, 0., 0.), range_m=distance, near_m=distance-.5,
                   far_m=distance+.5, confidence=.95, encounter=1)


def _fit(track, start, distance, x=0., y=0.):
    for i in range(6):
        t = start+i*.1
        track.update(_pose(t, x, y+9.*(t-start)), _camera(i, t, distance), t)
    return track.velocity is not None and abs(track.velocity[1]-9.) < 1.e-6


def _visual(rng, case):
    start, distance = rng.uniform(100., 1000.), rng.uniform(45., 75.)
    track = guidance.Track(_cfg())
    if not _fit(track, start, distance):
        return _outcome(case, 'initial velocity', 'no fit')
    t = start+.6
    frame = _camera(6, t, distance)
    pose = _pose(t, 0., 5.4)
    if case == 'camera_ambiguous':
        frame = _camera(6, t, state='ambiguous')
    elif case == 'camera_switched':
        frame = replace(frame, identity=(1, rng.randint(3, 500)))
    elif case == 'camera_replay':
        frame = replace(frame, frame=rng.randrange(6))
    elif case == 'camera_stale':
        t += rng.uniform(.36, 1.)
    elif case == 'pose_desync':
        pose = replace(pose, stamp=t-rng.uniform(.17, .3))
    elif case == 'stereo_uncertain':
        # Feed the production stereo quality check a detection with a
        # plausible midpoint but a wider interval than it can support.
        row = dict(detector_sha256='b'*64, detector_class_id=1, detector_label='bird',
                   frame=6, state='tracking', segment=1, track_id=2, count=1,
                   detection_score=.95, x1=270, x2=350, y1=120, y2=160,
                   range_m=distance, near_m=.82*distance, far_m=1.18*distance,
                   disparity_px=6., stereo_matches=7, stereo_score=.96)
        rig = NS(width=640, height=480, min_disparity_px=1., max_disparity_px=20.,
                 error_px=.1, focal_px=240.)
        frame = bird_stream.measure(_cfg(), rig, row, t, 1)
        if frame.state != 'uncertain' or frame.xyz_frd is not None:
            return _outcome(case, 'no depth', 'invalid association')
    expected = dict(camera_replay='frame index reversed', camera_stale='Stale camera',
                    pose_desync='Cannot align').get(case)
    verdict = _verdict(lambda: track.update(pose, frame, t), expected)
    if expected or verdict != 'accepted':
        return _outcome(case, 'veto' if expected else 'accepted', verdict)
    if case == 'clear_fit':
        return _outcome(case, 'velocity', 'velocity' if track.velocity else 'no velocity')
    if track.velocity is not None or track.linear_velocity is not None:
        return _outcome(case, 'reset', 'prior fit retained')
    # A switched individual must not inherit speed from its predecessor.
    for i in range(1, 6):
        fresh = _camera(6+i, t+i*.1, distance)
        if case == 'camera_switched':
            fresh = replace(fresh, identity=frame.identity)
        track.update(_pose(t+i*.1, 0., 5.4+.9*i), fresh, t+i*.1)
        if i<4 and track.velocity is not None:
            return _outcome(case, 'new evidence', 'premature fit')
    return _outcome(case, 'reset and refit', 'reset and refit' if track.velocity else 'no refit')


def _cloud(rng, sector, received):
    # Positive witnesses on each side of the sector centre and throughout
    # the height band. Negative controls deliberately remove that support.
    r = rng.uniform(42., 48.)
    angle = np.deg2rad(5.*sector + np.repeat([-1.65, -.55, .55, 1.65], 41))
    points = r*np.column_stack((np.cos(angle), -np.sin(angle), np.tile(np.linspace(-.2,.2,41),4)))
    return livox_input.Cloud(points, np.zeros(len(points), np.uint8), received,
                             1_000_000_000, .095, 1, 0, .003, 1)


def _observe(cloud, now):
    return scan.evidence(cloud, roll=0., pitch=0., now=now, max_m=39., half_height_m=1.,
                         cell_m=2., uncertainty_m=.25, start_m=12.)


def _sensor(rng, case):
    if case.startswith('camera_') or case in ('clear_fit', 'pose_desync', 'stereo_uncertain'):
        return _visual(rng, case)
    k = rng.randrange(72)
    t = rng.uniform(100., 1000.)
    old = _cloud(rng, k, t-.1)
    control = _observe(old, t-.09)
    if control.ranges[k] <= 25.:
        return _outcome(case, 'supported initial sector', 'invalid control')
    new = replace(old, stamp_ns=old.stamp_ns+100_000_000, received=t, ordinal=2, sequence=2)
    if case == 'scan_replay':
        new = replace(new, stamp_ns=old.stamp_ns)
    elif case == 'scan_gap':
        new = replace(new, sequence=rng.randint(3, 50))
    elif case == 'scan_restarted':
        new = replace(new, generation=rng.randint(1, 50))
    elif case == 'scan_stale':
        t += rng.uniform(.36, .9)
    elif case == 'null_returns':
        new = replace(new, points=np.zeros_like(new.points))
    elif case == 'blind_sector':
        new = replace(new, tags=np.ones_like(new.tags))
    elif case == 'tagged_contact':
        a, radius = math.radians(k*5.), rng.uniform(16., 23.)
        obstacle = (radius*math.cos(a), -radius*math.sin(a), rng.uniform(-.45, .45))
        new = replace(new, points=np.vstack([new.points, obstacle]),
                      tags=np.append(new.tags, np.uint8(rng.randint(1, 255))))
    expected = ('Stale Livox' if case == 'scan_stale' else
                'Interrupted Livox' if case.startswith('scan_') else None)
    def observe():
        scan.continuity(old, new)
        return _observe(new, t+.01)
    if expected:
        return _outcome(case, 'veto', _verdict(observe, expected), sector=k)
    reading = observe()
    bound = reading.ranges[k]
    if case == 'clear_sector':
        wanted, actual = 'supported', 'supported' if bound>25. else 'missing'
    elif case == 'tagged_contact':
        wanted = 'restricted'
        actual = 'restricted' if bound<radius and reading.hits[k] is not None else 'open'
    else:
        wanted, actual = 'unknown', 'unknown' if bound==0. and reading.known==0 else 'open'
    return _outcome(case, wanted, actual, sector=k, supported_m=round(bound, 3))


class _Reports:
    """In-memory bridge replies. No file descriptors or transmit API."""
    def __init__(self, packets):
        self.packets = list(packets)

    def setblocking(self, value):
        pass

    def recvmsg(self, size):
        if not self.packets:
            raise BlockingIOError
        return self.packets.pop(0), [], 0, None


def _takeover(case):
    reports = _Reports([b'PRIMING 23 1'])
    channel = px4_bridge.Channel(reports)
    channel.poll()
    channel.seq = 1
    reports.packets.extend([b'READY 23 1', b'ACTIVE 23 1'])
    channel.poll()
    if not channel.active:
        return 'no active bridge'
    override = case == 'pilot_takeover'
    reports.packets.append(b'STOP pilot_override' if override else b'')
    expected = 'pilot_override' if override else 'disconnected'
    if _verdict(channel.poll, expected) != 'veto':
        return 'stop missed'
    reports.packets.append(b'ACTIVE 23 1')
    return 'latched' if _verdict(channel.poll, expected)=='veto' else 'stop cleared'


def _recovery(rng, case):
    # A sampled rear sector allows Return screening but leaves no forward
    # local path. First require genuine exhaustion of the route search.
    t = rng.uniform(100., 1000.)
    area = field_area.Area((field_area.Shape(True, ((41., 2.),), 500.),))
    limits = guidance.Limits(7, 9, 11, 13, 1.5, 50, 2, 70, 100, 130, 13, .4, 2, 1,
                            29, 39, 12, 2, .25, 180, 25)
    plan = NS(approach=(41.001, 2.), land=(41., 2.), reserve_m=24.,
              approach_radius_m=25., return_amsl=101.)
    pilot = NS(area=area, limits=limits, plan=plan, site=NS(height_error_m=2.),
               params={'NAV_FW_ALT_RAD': 3.})
    planner = guidance.Planner(area, limits, _cfg(), return_margin=plan.reserve_m)
    x, y = rng.uniform(-5., 5.), rng.uniform(-5., 5.)
    p = _pose(t, x, y)
    raw = _cloud(rng, rng.randint(30, 42), t-.01)
    sweep = _observe(raw, t)
    camera = _camera(6, t)
    if case == 'retained_contact':
        planner.contacts[rng.randrange(-4, 5), rng.randrange(10, 40)] = rng.uniform(1., 4.)
    elif case == 'ambiguous_bird':
        camera = replace(camera, state='ambiguous')
    elif case in ('crossing_bird', 'lost_bird'):
        d = rng.uniform(50., 70.)
        if not _fit(planner.track, t-.6, d, x, y-5.4):
            return _outcome(case, 'initial velocity', 'no fit')
        camera = (_camera(6, t, d) if case == 'crossing_bird'
                  else _camera(6, t, state='lost'))
    try:
        planner.step(p, sweep, camera, t)
    except guidance.NoLocalRoute as exc:
        failure = exc
        failure.scan, failure.camera = sweep, camera
        failure.pose, failure.cloud = p, raw
    else:
        return _outcome(case, 'no local route', 'local route found')
    reason = {'retained_contact': 'Retained obstacle', 'ambiguous_bird': 'bird observation',
              'crossing_bird': 'Bird separation', 'lost_bird': 'bird observation'}.get(case)
    actual = _verdict(lambda: route_recovery.screen(planner, plan, failure), reason)
    if reason or actual!='accepted':
        return _outcome(case, 'veto' if reason else 'accepted', actual)
    # After the first review, simulate a change before dispatch. The
    # harness deliberately ends at the gate and cannot request Return.
    latest, now = p, t+rng.uniform(.015, .07)
    if case in ('pilot_takeover', 'bridge_loss'):
        return _outcome(case, 'latched', _takeover(case))
    if case == 'new_search_frame':
        camera = _camera(7, now)
    elif case == 'new_detection':
        camera = _camera(7, now, rng.uniform(35., 70.))
    elif case == 'superseded_scan':
        raw = replace(raw, ordinal=2, received=now, stamp_ns=1_100_000_000)
    elif case == 'late_review':
        now = t+rng.uniform(.36, 1.2)
    elif case == 'altitude_shortfall':
        latest = replace(p, alt=rng.uniform(126., 129.))
    elif case == 'changed_course':
        latest = replace(p, yaw=rng.uniform(.1, .6))
    reason = {'new_detection': 'Evidence changed', 'superseded_scan': 'Evidence changed',
              'late_review': 'expired', 'altitude_shortfall': 'Insufficient altitude',
              'changed_course': 'Aircraft moved'}.get(case)
    actual = _verdict(lambda: route_recovery.recheck(failure, pilot, latest, camera, raw, now), reason)
    return _outcome(case, 'veto' if reason else 'accepted', actual,
                    review_ms=round((now-t)*1000, 3))


def _telemetry(rng, case):
    start = rng.uniform(100., 1000.)
    dt_ms = rng.randint(90, 118)
    base_delay_ms = rng.uniform(3., 25.)
    clock_ms = rng.randint(5_000, 10_000_000)
    n = rng.randint(5, 14)
    name = rng.choice(tuple(flight_input._TIMES))
    if case in ('queued_attitude', 'queued_position', 'source_freeze'):
        name = 'GLOBAL_POSITION_INT' if case == 'queued_position' else 'ATTITUDE'
    watch = flight_health.LinkWatch(flight_input._TIMES)
    pilot = NS(link=NS(seen={}))
    channel = NS()
    lagged = case in ('queued_attitude', 'queued_position')
    final = n+6 if lagged else n
    dt = dt_ms/1000.
    # Freeze the last good sample. The expected timeout is the first
    # update strictly outside the applicable age limit.
    if case=='receipt_expiry':
        final += math.floor((flight_input._TIMES[name]-base_delay_ms/1000.)/dt)
    if case=='bridge_gap':
        final += math.floor(.325/dt)
    if case=='lost_evidence':
        final += math.floor(.25/dt)
    reason = {'queued_attitude':'ATTITUDE age', 'queued_position':'GLOBAL_POSITION_INT age',
              'source_freeze':'source clock', 'lost_topic':'observation missing',
              'receipt_expiry':name+' age', 'request_gap':'guidance age', 'bridge_gap':'bridge age',
              'output_sequence':'guidance transmission', 'lost_evidence':'evidence age',
              'clock_jump':'companion clock'}.get(case)
    for i in range(final+1):
        now = start+i*dt_ms/1000.
        if case=='request_gap' and i==n:
            now += rng.uniform(.26, .4)
        channel.seq = i
        if case!='bridge_gap' or i<n:
            channel.received = now-.025
        channel.sent = start+(i-1)*dt_ms/1000. if i else None
        if case!='lost_evidence' or i<n:
            oldest = now-.1
        for index, kind in enumerate(flight_input._TIMES, 1):
            received = now-base_delay_ms/1000.
            boot = clock_ms+i*dt_ms
            if kind==name and i>=n:
                if lagged:
                    # An apparent new packet every tick, while the
                    # information inside it falls progressively behind.
                    boot -= (i-n+1)*50
                elif case=='source_freeze':
                    boot -= dt_ms
                elif case=='receipt_expiry':
                    continue
                elif case=='transient_delay':
                    received -= .035
            pilot.link.seen[kind] = (received, i*10+index, NS(time_boot_ms=boot))
        if i==n:
            if case=='lost_topic':
                del pilot.link.seen[name]
            elif case=='output_sequence':
                channel.seq = i+1
            elif case=='clock_jump':
                now -= rng.uniform(.25, .6)
        try:
            watch.check(pilot, channel, now, oldest, .35)
        except ValueError as exc:
            if i!=final or not reason or reason not in str(exc):
                return _outcome(case, 'designated response', 'different or premature veto', tick=i)
            # A second check with corrected inputs still must stop for
            # exactly the same latched reason.
            fresh = start+i*dt_ms/1000.
            channel.seq, channel.sent, channel.received = i, fresh-dt_ms/1000., fresh
            for index, kind in enumerate(flight_input._TIMES, 1):
                pilot.link.seen[kind] = (fresh, i*10+index, NS(time_boot_ms=clock_ms+i*dt_ms))
            try:
                watch.check(pilot, channel, fresh, fresh-.1, .35)
            except ValueError as repeat:
                return _outcome(case, 'latched', 'latched' if str(repeat)==str(exc) else 'changed',
                                tick=i, stream=name if reason.startswith(name) else None)
            return _outcome(case, 'latched', 'resumed', tick=i)
    return _outcome(case, 'latched' if reason else 'accepted', 'accepted', tick=final)


_HANDLERS = {'sensor': _sensor, 'recovery': _recovery, 'telemetry': _telemetry}


def run(group: str, seed: int) -> dict:
    """The same integer seed selects the same scene and parameter draws."""
    if group not in CASES or type(seed) is not int:
        raise ValueError('Expected sensor, recovery or telemetry and an integer seed.')
    rng = random.Random(seed)
    case = rng.choice(CASES[group])
    try:
        return _HANDLERS[group](rng, case)
    except Exception as exc:
        # Keep a failed attempt in the campaign without publishing tracebacks.
        return _outcome(case, 'scenario completed', f'unexpected {type(exc).__name__}')
