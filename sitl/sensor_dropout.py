"""Negative test for a simulated sensor loss between arming and hand release.

Only the test's own PX4 SIH subprocess is addressable. This script uses the
normal launch review, then stops one simulated sensor in that child. It never
issues a disarm command or retries a failed command.
"""
import argparse
from contextlib import contextmanager
import hashlib
import json
import mmap
from pathlib import Path
import tempfile
from unittest.mock import patch

import numpy as np

from startup_health import STREAMS, _check_stream
from ulog_timeline import TopicView


FAULTS={'baro':(b'sensor_baro_sim stop\n','vehicle_air_data'),
        'mag':(b'sensor_mag_sim stop\n','vehicle_magnetometer'),
        'airspeed':(b'airspeed_selector stop\n','airspeed_validated'),
        'gps':(b'sensor_gps_sim stop\n','vehicle_gps_position')}


def _require(test,reason):
    if not test:
        raise ValueError(reason)


def observe(port,clock,until,mav):
    """Continue local reads and GCS heartbeats even if the controller stopped."""
    decoder=mav.MAVLink(None)
    decoder.robust_parsing=True
    disarmed=None
    while clock()<until:
        for msg in decoder.parse_buffer(port.read(65535)) or ():
            if (msg.get_type()!='HEARTBEAT' or msg.get_srcSystem()!=1 or msg.get_srcComponent()!=1):
                continue
            if msg.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED:
                _require(disarmed is None,'Unexpected rearm after failed launch')
            elif disarmed is None:
                disarmed=clock()
        if disarmed is not None and clock()-disarmed>1.:
            break
    return disarmed


def run(build,work,sensor,instance,*,delay_s=0.,sim_speed=1.25,campaign=False):
    import mission
    _require(type(instance) is int and instance in (range(1,91) if campaign is True else (81,82))
             and sensor in FAULTS,'Use a reserved SIH test instance')
    _require(0.<=delay_s<=1.65 and 0.<sim_speed<=10.,'Invalid SIH injection delay or simulation pace')
    with (build/'bin/px4').open('rb') as binary,mmap.mmap(binary.fileno(),0,access=mmap.ACCESS_READ) as image:
        _require(image.find(b'RB_SIH_RELEASE %s')>=0,'Build the SIH release check before testing')
    simulator=mission.simulator
    guard=mission.Exercise._guard
    record={'sensor':sensor,'instance':instance}
    if campaign or delay_s:
        record.update(delay_s=delay_s,sim_speed=sim_speed)

    @contextmanager
    def child(*args,**kwargs):
        with simulator(*args,**kwargs) as (port,link):
            def inject(job):
                guard(job)
                p=job.pilot
                if p.armed and 'injected_s' not in record:
                    _require(p.phase=='TAKEOFF' and not p.in_air and p.link.port is port
                             and isinstance(port,mission.Loopback) and port.child.poll() is None,
                             'Missing local armed standby before sensor test')
                    now=mission.time.monotonic()
                    if campaign or delay_s:
                        first=record.setdefault('first_armed_heartbeat_s',now)
                        if now-first<delay_s:
                            return
                        _require(now-first<=delay_s+.15,'Missed requested sensor injection window')
                    record['injected_s']=now
                    port.child.stdin.write(FAULTS[sensor][0])
                    port.child.stdin.flush()
            with patch.object(mission.Exercise,'_guard',inject):
                try:
                    yield port,link
                except ValueError as exc:
                    # Preserve unrelated test failures. An expected health
                    # rejection still needs independent evidence of disarm.
                    if 'injected_s' not in record or str(exc) not in (
                            'PX4 bridge stopped. px4_unhealthy',
                            'GPS, airspeed and independent RC must report present, active and healthy.'):
                        raise
                    record['companion_error']=str(exc)
                finally:
                    if 'injected_s' in record:
                        until=record['injected_s']+mission.PARAMS['COM_DISARM_PRFLT']+5.
                        record['disarmed_heartbeat_s']=observe(port,mission.time.monotonic,until,mission.c)
                        (work/'injection.json').write_text(json.dumps(record,indent=2)+'\n')

    with patch.object(mission,'simulator',child):
        mission.fly(build,work,descent_test='tight',higher_approach=True,
                    instance=instance,precision=True,wind='calm',sim_speed=sim_speed)
    return record


def verify(log,record):
    """Prove the injected stream stopped, release was refused and PX4 disarmed."""
    topics=TopicView(log)
    status=topics.read('vehicle_status')
    states=np.asarray(status['arming_state'])
    times=np.asarray(status['timestamp'],dtype=np.int64)
    changes=np.flatnonzero(np.diff(states)!=0)+1
    _require(not log.dropouts and len(changes)==2 and states[0]==1
             and list(states[changes])==[2,1] and np.all(np.diff(times)>0),
             'Missing single arm and disarm cycle or incomplete PX4 log')
    i,j=changes
    armed,disarmed=int(times[i]),int(times[j])
    timeout=float(log.initial_parameters['COM_DISARM_PRFLT'])
    _require(timeout==12 and timeout<=(disarmed-armed)/1e6<timeout+3
             and status['latest_arming_reason'][i]==5 and status['latest_disarming_reason'][j]==7,
             'Expected mission arming and automatic preflight timeout disarm')
    _require(record.get('disarmed_heartbeat_s') is not None and
             0<=record['disarmed_heartbeat_s']-disarmed/1e6<2.,
             'Missing independent disarmed heartbeat')
    injected=round(record['injected_s']*1e6)
    marks=[m for m in log.logged_messages if 'RB_SIH_RELEASE' in m.message]
    _require(len(marks)==1 and marks[0].message.strip()=='[simulator_sih] RB_SIH_RELEASE WITHHELD',
             'Missing single withheld release')
    gate=int(marks[0].timestamp)
    _require(armed<=injected<gate<disarmed and 3.<=(gate-armed)/1e6<3.2,
             'Sensor failure outside the armed release interval')
    failsafe=times[np.asarray(status['failsafe'],dtype=bool)]
    _require(not len(failsafe) or failsafe[0]>gate,'Failsafe already active at release check')
    selected=FAULTS[record['sensor']][1]
    before=_check_stream(log,selected,STREAMS[selected],armed-2_000_000,injected)
    last=int(log.get_dataset(selected).data['timestamp'][-1])
    _require(abs(last-injected)<=350_000 and gate-last>350_000,
             'Expected the injected stream to stop before release and remain stopped')
    others={name:_check_stream(log,name,fields,armed-2_000_000,gate+500_000)
            for name,fields in STREAMS.items() if name!=selected}
    land=topics.read('vehicle_land_detected')
    land_t=np.asarray(land['timestamp'],dtype=np.int64)
    _require(not any(status['takeoff_time']) and all(land['landed'])
             and np.all((np.diff(land_t)>0)&(np.diff(land_t)<1_500_000))
             and land['timestamp'][0]<armed and land['timestamp'][-1]>=disarmed-1_000_000,
             'Missing ground evidence or takeoff observed')
    position=topics.read('vehicle_local_position_groundtruth')
    stamps=np.asarray(position['timestamp'],dtype=np.int64)
    _require(stamps[0]<armed and stamps[-1]>=disarmed and
             np.all((np.diff(stamps)>0)&(np.diff(stamps)<100_000)),
             'Incomplete ground-truth stream')
    speed=np.linalg.norm([position[k] for k in ('vx','vy','vz')],axis=0)
    peak=float(np.max(speed))
    altitude=float(np.max(np.abs(position['z'])))
    _require(peak<.1 and altitude<.01,'Aircraft moved during withheld release')
    return dict(validation='PASS',scope='PX4 SIH post-arm dropout, no release or flight',
                identical_repeats_removed=topics.removed,
                **record,arm_s=armed/1e6,release='WITHHELD',release_check_s=gate/1e6,
                missing_topic=selected,last_publication_s=last/1e6,
                stale_at_release_s=(gate-last)/1e6,before_loss=before,other_streams=others,
                disarm_s=disarmed/1e6,armed_duration_s=(disarmed-armed)/1e6,
                first_failsafe_s=int(failsafe[0])/1e6 if len(failsafe) else None,
                disarm_reason='auto_disarm_preflight',takeoff=False,
                max_speed_mps=peak,max_abs_height_m=altitude)


def audit(work):
    from pyulog import ULog
    files=list(work.glob('log/*/*.ulg'))
    _require(len(files)==1,'Expected one isolated PX4 log')
    console=(work/'px4.log').read_text(errors='replace')
    _require(console.count('RB_SIH_RELEASE')==1 and 'RB_SIH_RELEASE WITHHELD' in console,
             'Release marker missing from PX4 console')
    record=json.loads((work/'injection.json').read_text())
    report=verify(ULog(str(files[0])),record)
    report['ulog_sha256']=hashlib.sha256(files[0].read_bytes()).hexdigest()
    (work/'dropout.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build',type=Path)
    parser.add_argument('--sensor',required=True,choices=FAULTS)
    parser.add_argument('--instance',required=True,choices=(81,82),type=int)
    args=parser.parse_args()
    work=Path(tempfile.mkdtemp(dir='.',prefix='dropout')).resolve()
    print(work,flush=True)
    run(args.build.resolve(),work,args.sensor,args.instance)
    print(json.dumps(audit(work),indent=2))


if __name__=='__main__':
    main()
