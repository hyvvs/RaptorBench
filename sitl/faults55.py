"""Private, ground-only negative tests for the PX4 SIH campaign.

One case per Python process. Like mission.py, these tests use a private clock
and require a fresh directory, a simulator build and an isolated PX4 instance.
"""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import random
import threading
from unittest.mock import patch

import numpy as np

import sensor_dropout
import startup_health
from ulog_timeline import TopicView

# These names are a closed list of streams in the private SIH startup file.
STREAM_LIMITS = {'HEARTBEAT': 1.5, 'EXTENDED_SYS_STATE': 1.5, 'SYS_STATUS': 1.5,
                 'BATTERY_STATUS': 3., 'HOME_POSITION': 3.}
BATTERY = 'PX4 battery fault, low charge or unknown remaining energy.'
STATUS = 'Battery estimate unavailable, unhealthy or at reserve.'
# Name, MAVLink message, field, inclusive value range, expected controller verdict.
POWER = (
    ('low_charge', 'BATTERY_STATUS', 'battery_remaining', (1, 20), BATTERY),
    ('battery_fault', 'BATTERY_STATUS', 'fault_bitmask', (0, 7), BATTERY),
    ('unknown_voltage', 'SYS_STATUS', 'voltage_battery', (0, 0), STATUS),
    ('return_floor', 'SYS_STATUS', 'battery_remaining', (21, 40),
     'Health, battery or control state changed before launch.'),
    ('insufficient_time', 'BATTERY_STATUS', 'time_remaining', (30, 360),
     'Reported battery time cannot cover launch, return and reserve.'),
)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def plan(case):
    group, i, seed = (case[k] for k in ('group', 'index', 'seed'))
    require(group in ('sensor', 'power', 'link') and type(i) is int
            and 1 <= i <= (75 if group == 'sensor' else 50)
            and type(seed) is int and seed >= 0, 'Unknown ground fault case')
    rng = random.Random(seed)
    if group == 'sensor':
        slot, unit = divmod(i-1, len(sensor_dropout.FAULTS))
        name = tuple(sensor_dropout.FAULTS)[unit]
        delay = round(.08*slot + rng.uniform(.005, .075), 3)
        return dict(fault=name+'_dropout', sensor=name, delay_s=delay)
    # Reserve time for detection before the normal five-second countdown ends.
    delay = round(.12*((i-1)//5) + rng.uniform(.015, .110), 3)
    if group == 'link':
        name = tuple(STREAM_LIMITS)[(i-1) % 5]
        return dict(fault=name.lower()+'_outage', stream=name, delay_s=delay,
                    expected=f'Missing or stale {name}. Check the dedicated MAVLink stream.')
    fault, name, field, bounds, expected = POWER[(i-1) % len(POWER)]
    value = rng.randint(*bounds)
    if field == 'fault_bitmask':
        value = 1 << value
    return dict(fault=fault, stream=name, delay_s=delay, field=field,
                injected_value=value, expected=expected)


def _ground_log(log, injected_s, veto_s):
    """Independently confirm preflight health, no command, and no movement."""
    require(not log.dropouts and 0 < injected_s <= veto_s, 'Incomplete veto evidence')
    require(not any('RB_SIH_RELEASE' in r.message for r in log.logged_messages),
            'Release check unexpectedly reached')
    topics = TopicView(log)
    try:
        status = topics.read('vehicle_status')
        land = topics.read('vehicle_land_detected')
        truth = topics.read('vehicle_local_position_groundtruth')
    except ValueError as exc:
        raise ValueError(f'Missing ground evidence: {exc}') from exc
    for data, max_gap in ((status, .65), (land, 1.5), (truth, .1)):
        times = np.asarray(data['timestamp'], dtype=np.int64) / 1e6
        require(len(times) >= 2 and times[0] < injected_s and times[-1] >= veto_s
                and np.all((np.diff(times) > 0) & (np.diff(times) <= max_gap)),
                'Missing ground evidence before or after rejection')
    prior = np.asarray(status['timestamp']) <= injected_s*1e6
    require(np.all(np.asarray(status['arming_state']) == 1) and not any(status['takeoff_time'])
            and np.asarray(status['pre_flight_checks_pass'])[prior][-1] == 1
            and np.all(np.asarray(land['landed']) == 1), 'PX4 did not remain disarmed on the ground')
    for topic in log.data_list:
        if topic.name == 'vehicle_command':
            require(not np.isin(topic.data['command'], [22, 176, 300, 400]).any(),
                    'Unexpected takeoff, mode, mission start or arm command')
    peak = float(np.max(np.linalg.norm([truth[k] for k in ('vx', 'vy', 'vz')], axis=0)))
    height = float(np.max(np.abs(truth['z'])))
    require(peak < .1 and height < .01, 'Movement during prelaunch veto')
    return dict(armed=False, takeoff=False, identical_repeats_removed=topics.removed,
                max_speed_mps=round(peak, 6), max_abs_height_m=round(height, 6))


def _veto(m, pilot, channel, port, work, site, config, record):
    """Run the real countdown. Reaching the launch call is always a failure."""
    require(isinstance(port, m.Loopback) and port.child.poll() is None
            and pilot.link.port is port and not pilot.armed and pilot.phase == 'GROUND',
            'Expected the isolated SIH participant before countdown')
    now = m.time.monotonic
    start = now()
    record['countdown_s'] = start
    name = record['stream']
    due = start + record['delay_s']
    job = m.Exercise(pilot, channel, site, config)
    observer = pilot._observe
    guard = job._guard

    def power(packet):
        # Alter one decoded message at the companion input only. Never send
        # altered traffic or modify the battery inside PX4 or its recorder.
        if (packet.get_type() == name and 'injected_s' not in record and now() >= due
                and packet.get_srcSystem() == 1 and packet.get_srcComponent() == 1):
            pilot._validate_packet(packet, False)
            original = getattr(packet, record['field'])
            require(original != record['injected_value'], 'Power injection had no effect')
            record.update(original_value=original, injected_s=now())
            setattr(packet, record['field'], record['injected_value'])
        observer(packet)

    def outage():
        guard()
        if 'injected_s' not in record and now() >= due:
            pilot.link.fresh(name, STREAM_LIMITS[name])
            record['injected_s'] = now()
            # Address only this local child's existing loopback stream.
            port.child.stdin.write(f'mavlink stream -r 0 -s {name} -u {port.peer}\n'.encode())
            port.child.stdin.flush()

    is_link = record['group'] == 'link'
    if is_link:
        job._guard = outage
    else:
        pilot.link.codec.set_callback(power)
    with (work / 'sortie.jsonl').open('w') as stream, patch.object(
            pilot, 'launch', side_effect=AssertionError('Expected veto before launch call')):
        sortie = m.runway_session.Sortie(job, pilot, channel, stream,
                                         m.integrated_session.Driver, m.integrated_session._write)
        try:
            sortie.execute()
        except ValueError as exc:
            if 'injected_s' not in record or str(exc) != record['expected']:
                raise
            record.update(veto_s=now(), veto=str(exc))
        else:
            raise ValueError('Missing prelaunch veto')
    require(start <= due <= record['injected_s'] <= record['veto_s'] < start+5
            and pilot.phase == 'GROUND' and not pilot.armed and pilot.pending is None,
            'Wrong phase for prelaunch rejection')
    if is_link:
        last = pilot.link.seen[name][0]
        age = record['veto_s']-last
        witness = pilot.link.seen['GLOBAL_POSITION_INT'][0]
        require(age > STREAM_LIMITS[name] and 0 <= record['veto_s']-witness <= .35
                and witness > record['injected_s'], 'Unconfirmed stream outage')
        record.update(last_rx_s=last, packet_age_s=round(age, 4), position_rx_s=witness)
    # Observe without re-entering the controller, to cover the veto in the
    # lower rate vehicle status and landed-state ULog streams.
    while now() < record['veto_s']+1.6:
        port.read(65535)


def _preflight(build, work, instance, record):
    import mission as m
    from pyulog import ULog
    doc, site, config = m.plan(True), replace(m.profile(), terrain_glide=True), m.limits()
    path = work / 'fixture.plan'
    path.write_text(json.dumps(doc))
    m.field_plan.load(path, m.field_area.load_area(path), config, site)
    with m.clock() as clock, m.simulator(build, work, 'tight', instance, True, 'calm', .3, .4,
                                         sim_speed=record['sim_speed']) as (port, channel):
        port.upload(doc)
        pilot = m.runway_link.AutomaticPilot(port, 1, threading.Event(), path, config, site, channel)
        start = clock.monotonic()
        while channel.vehicle != 'GROUND' or clock.monotonic() < start+3:
            pilot.pump()
            channel.poll()
            require(clock.monotonic() <= start+35, 'No PX4 ground state')
        startup_health.await_standby(pilot, channel, clock.monotonic, start+35)
        pilot.inspect()
        record['startup'] = startup_health.prepare(work, pilot, channel, clock.monotonic)
        _veto(m, pilot, channel, port, work, site, config, record)
    log_path, = work.glob('log/*/*.ulg')
    record.update(_ground_log(ULog(str(log_path)), record['injected_s'], record['veto_s']))
    record.update(ulog_sha256=hashlib.sha256(log_path.read_bytes()).hexdigest(),
                  validation='PASS', release='NOT_REQUESTED')
    (work / 'veto.json').write_text(json.dumps(record, indent=2, allow_nan=False)+'\n')
    return record


def run(build: Path, work: Path, case: dict, instance: int) -> dict:
    """One local PX4 instance and one negative test. Raise on any unexpected outcome."""
    spec = plan(case)
    speed = case['sim_speed']
    require(type(instance) is int and 1 <= instance <= 90 and type(speed) in (float, int)
            and 0 < speed <= 10, 'Invalid simulator instance or pace')
    build, work = Path(build).resolve(), Path(work).resolve()
    work.mkdir(parents=True, exist_ok=True)
    require(not any((work / f).exists() for f in ('etc', 'log', 'fixture.plan')),
            'Choose a new ground test directory')
    record = dict(spec, group=case['group'], index=case['index'], seed=case['seed'], sim_speed=speed)
    if case['group'] == 'sensor':
        sensor_dropout.run(build, work, spec['sensor'], instance, delay_s=spec['delay_s'],
                           sim_speed=speed, campaign=True)
        result = sensor_dropout.audit(work)
        delay = result['injected_s'] - result['first_armed_heartbeat_s']
        require(spec['delay_s'] <= delay <= spec['delay_s']+.15 and result['sensor'] == spec['sensor'],
                'Injected a different sensor case')
        for k in ('validation', 'release', 'ulog_sha256', 'identical_repeats_removed',
                  'injected_s', 'arm_s', 'release_check_s',
                  'stale_at_release_s', 'disarm_s', 'disarm_reason', 'takeoff', 'first_failsafe_s',
                  'first_armed_heartbeat_s', 'disarmed_heartbeat_s', 'max_speed_mps', 'max_abs_height_m'):
            record[k] = result[k]
    else:
        _preflight(build, work, instance, record)
        for k in ('expected', 'startup'):
            record.pop(k)
    return record
