"""Verify that the local SIH logger and sensor streams survive arming.

The fixture starts PX4 logging during boot. Keep all normal ground checks
running while proving that the log is growing. Never arm, retry or write
parameters from this module. The recorded ULog is checked separately.
"""
import math
import numpy as np
if __package__:
    from .ulog_timeline import TopicView
else:
    from ulog_timeline import TopicView


def _require(test,reason):
    if not test:
        raise ValueError(reason)


def await_standby(pilot,link,monotonic,deadline):
    """Wait only for a disarmed SIH boot heartbeat to become STANDBY.

    The private uORB link can report GROUND before PX4 preflight checks
    pass. Do not start the one-shot launch review in that interval.
    """
    from pymavlink.dialects.v20 import common as c
    start=monotonic()
    initial=None
    while True:
        now=monotonic()
        _require(start<=now<=min(deadline,start+5.),'PX4 still initializing before launch review')
        _require(link.vehicle=='GROUND','PX4 left ground before launch review')
        hb=pilot.link.fresh('HEARTBEAT',1.5)
        received,seq,_=pilot.link.seen['HEARTBEAT']
        _require(0<=now-received<=1.5 and hb.get_msgbuf()[0]==0xfd and
                 hb.base_mode & c.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED and
                 not hb.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED and
                 (hb.custom_mode >> 16 & 255) in (1,2,3,7),
                 'Unexpected PX4 mode or arming before launch review')
        _require(initial is None or (hb.custom_mode==initial[1] and seq>=initial[0]),
                 'PX4 mode or sequence changed during initialization')
        if hb.system_status==c.MAV_STATE_STANDBY:
            _require(initial is None or (seq>initial[0] and received>=start),
                     'Missing fresh PX4 standby heartbeat')
            return round(now-start,4)
        _require(hb.system_status==c.MAV_STATE_UNINIT,
                 'Unexpected PX4 state before launch review')
        if initial is None:
            initial=(seq,hb.custom_mode)
        pilot.pump()
        link.poll()


def prepare(work,pilot,link,monotonic):
    """Require one live ULog and multiple fresh health reports before countdown."""
    start=monotonic()
    logs=list(work.glob('log/*/*.ulg'))
    _require(len(logs)==1,'Expected a single PX4 boot log before launch review')
    first=logs[0].stat().st_size
    seq=pilot.link.seen['SYS_STATUS'][1]
    samples=0
    while True:
        pilot.pump()
        link.poll()
        pilot._ground()
        now=monotonic()
        _require(0<=now-start<=5.,'PX4 logging or ground health did not stabilize')
        received,new_seq,_=pilot.link.seen['SYS_STATUS']
        _require(0<=now-received<=1. and new_seq>=seq,'Stale PX4 ground health')
        if new_seq>seq:
            samples+=1
            seq=new_seq
        if now-start>=1. and samples>=3:
            growth=logs[0].stat().st_size-first
            if growth>0:
                return dict(health_samples=samples,window_s=round(now-start,4),
                            ready_s=round(now,4),logged_bytes=growth)


# Use processed streams. Several raw sensor topics are logged only at 1 Hz.
# Bound gaps at both ends of the window as well as inside it.
STREAMS={
    'vehicle_air_data':('baro_pressure_pa',),
    'vehicle_magnetometer':tuple(f'magnetometer_ga[{i}]' for i in range(3)),
    'vehicle_gps_position':('latitude_deg','longitude_deg','altitude_msl_m'),
    'airspeed_validated':('calibrated_airspeed_m_s',),
    'manual_control_setpoint':('throttle',)
}


def _check_stream(log,name,fields,begin,end):
    # Match the replay's all-field equality rule, including samples on
    # both interval endpoints. A copied row is never evidence of coverage.
    view=TopicView(log,window_us=(begin,end))
    data=view.read(name)
    t=np.asarray(data['timestamp'],dtype=np.int64)
    dt=np.diff(np.r_[begin,t,end])
    _require(len(t)>=2 and np.all(np.diff(t)>0) and dt.max()<=350_000,
             f'Missing or interrupted PX4 {name} across arming, '
             f'{len(t)} distinct samples, maximum gap {int(dt.max())} us')
    def values(field):
        return data[field]
    _require(all(np.isfinite(values(k)).all() for k in fields),f'Invalid {name} value')
    if 'timestamp_sample' in data:
        source=values('timestamp_sample').astype(np.int64)
        age=t-source
        _require(np.all(np.diff(source)>0) and np.all((age>=0)&(age<=350_000)),
                 f'Stale PX4 {name} source')
    if name=='vehicle_gps_position':
        _require(np.all(values('fix_type')>=3),'Missing GPS fix at launch')
    if name=='airspeed_validated':
        _require(np.all(values('airspeed_source')==1),'Unexpected simulated airspeed source')
    if name=='manual_control_setpoint':
        _require(np.all((values('valid')==1)&(values('data_source')==1)),
                 'Missing simulated RC at launch')
    result=dict(samples=len(t),max_gap_ms=int(dt.max())/1000)
    if view.removed:
        result['identical_repeats_removed']=view.removed[name]
    return result


def verify(log,startup):
    """Audit the final two seconds before arm through simulated release and climb."""
    _require(startup['health_samples']>=3 and 1<=startup['window_s']<=5
             and startup['logged_bytes']>0 and math.isfinite(startup['ready_s']),
             'Missing prelaunch logger or health evidence')
    status=log.get_dataset('vehicle_status').data
    states=np.asarray(status['arming_state'])
    times=np.asarray(status['timestamp'],dtype=np.int64)
    transitions=np.flatnonzero((states[:-1]==1)&(states[1:]==2))+1
    _require(len(transitions)==1 and states[0]==1,'Missing unique logged arming transition')
    armed=int(times[transitions[0]])
    begin,end=armed-2_000_000,armed+5_000_000
    _require(0<times[0]<=startup['ready_s']*1e6<=begin and times[-1]>=end and not log.dropouts,
             'Incomplete PX4 startup recording')
    return dict(arm_s=armed/1e6,from_arm_s=[-2,5],
                streams={name:_check_stream(log,name,fields,begin,end)
                         for name,fields in STREAMS.items()})
