"""Ground-only SIH regression for a lag between GROUND and STANDBY.

Inject UNINIT into one cached heartbeat before review, leaving the timestamp
and all of PX4's own messages and logs unchanged. Require a later, genuine
standby heartbeat. Stop after review, without arming.
"""
import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import tempfile
import threading
from copy import copy


def probe(build, work, instance):
    import mission as m
    from pyulog import ULog
    doc = m.plan(True)
    plan = work / 'fixture.plan'
    plan.write_text(json.dumps(doc))
    site = replace(m.profile(), terrain_glide=True)
    with m.clock() as clock, m.simulator(
            build, work, 'tight', instance, True, 'tail', .3, .4) as (port, link):
        port.upload(doc)
        pilot = m.runway_link.AutomaticPilot(port, 1, threading.Event(), plan, m.limits(), site, link)
        start = clock.monotonic()
        deadline = start + 35
        while link.vehicle != 'GROUND' or clock.monotonic() < start + 3:
            pilot.pump()
            link.poll()
            if clock.monotonic() > deadline:
                raise TimeoutError('No SIH ground state')
        # The launch review must refuse the injected pending state.
        # This isolated process never sends an arm request.
        received, sequence, hb = pilot.link.seen['HEARTBEAT']
        if hb.base_mode & m.c.MAV_MODE_FLAG_SAFETY_ARMED:
            raise ValueError('Unexpected arming in ground probe')
        if hb.system_status != m.c.MAV_STATE_STANDBY:
            raise ValueError('No initial standby for the injection')
        pending = copy(hb)
        pending.system_status = m.c.MAV_STATE_UNINIT
        pilot.link.seen['HEARTBEAT'] = (received, sequence, pending)
        try:
            pilot._validate_packet(pending, False)
        except ValueError as exc:
            if 'arming, state or mode' not in str(exc):
                raise
        else:
            raise ValueError('Preflight accepted the injected pending heartbeat')
        injected_stamp = received
        ground = clock.monotonic()
        wait = m.startup_health.await_standby(pilot, link, clock.monotonic, deadline)
        received, seq, hb = pilot.link.seen['HEARTBEAT']
        if seq <= sequence or received < ground or hb.system_status != m.c.MAV_STATE_STANDBY:
            raise ValueError('Review preceded the new heartbeat')
        pilot.inspect()
        health = m.startup_health.prepare(work, pilot, link, clock.monotonic)
    path, = work.glob('log/*/*.ulg')
    log = ULog(str(path), message_name_filter_list=['vehicle_status'])
    data = log.get_dataset('vehicle_status').data
    if log.dropouts or any(data['arming_state'] != 1) or not any(data['pre_flight_checks_pass']):
        raise ValueError('Missing disarmed startup evidence')
    return dict(scope='SIH boot with one injected UNINIT status, no countdown or arm request',
                injected_heartbeat_s=injected_stamp,
                ground_s=ground, standby_received_s=received, wait_s=wait,
                startup=health, armed=False, review='PASS',
                px4_sha256=hashlib.sha256((build / 'bin/px4').read_bytes()).hexdigest(),
                ulog_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path)
    parser.add_argument('--instance', type=int, choices=range(100), default=0)
    args = parser.parse_args()
    folder = Path(tempfile.mkdtemp(prefix='standby', dir='.')).resolve()
    print(folder, flush=True)
    result = probe(args.build.resolve(), folder, args.instance)
    (folder / 'standby.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(result)
