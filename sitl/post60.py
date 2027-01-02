"""Reconstruct fixed-post motion and failed wind checks from retained PX4 flight logs."""
import math
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import campaign60 as main
from campaign60 import read, digest, check
import lateral_exercise as lateral
import vertical_report as vertical
import turn_room59


def post(work,record):
    from pyulog import ULog
    import json
    topic='vehicle_global_position_groundtruth'
    course='fixed_wing_lateral_setpoint'
    point=read(work/'lateral.json')
    log,=(work/'log').glob('*/*.ulg')
    check(digest(log)==record['ulog_sha256'],'Wrong log')
    data=ULog(str(log),message_name_filter_list=[topic,course])
    start=point['monotonic_s']
    x,y=point['east_m'],point['north_m']
    ve,vn=point['origin_en_velocity_en'][2:]
    track=math.atan2(ve,vn)
    fixes=vertical._series(data,topic,('lat','lon'),start,start+6.3)
    truth=[(t,*vertical._PROJECT((lat,lon),'SIH truth')) for t,lat,lon in fixes]
    clearance,closest=min((d,t) for a,b in zip(truth,truth[1:])
                          for d,t in [lateral._closest(a,b,x,y)] if start<=t<=start+6)
    xp,yp=lateral._position(truth,closest)
    def left(t):
        east,north=lateral._position(truth,t)
        return round(((yp-north)*ve-(xp-east)*vn)/math.hypot(ve,vn),4)
    sp=vertical._series(data,course,('course',),start,closest+.3)
    before=next(v for t,v in reversed(sp) if t<start)
    changes=[]
    first_echo={}
    with (work/'sortie.jsonl').open() as fp:
        for line in fp:
            r=json.loads(line)
            if (r.get('bridge')!='ACTIVE' or not start<=r['sent_s']<closest or r['nearest_m']>=45):
                continue
            dt=round(r['sent_s']-start,4)
            if turn_room59.echo_in_band(r,[x,y]):
                first_echo.setdefault('in_band_s',dt)
            if not lateral._echo(r,x,y):
                continue
            first_echo.setdefault('scored_s',dt)
            if (r['command']['state']!='AVOID' or r['feedback']['candidates_checked']<=1
                    or r['feedback']['vertical_action']):
                continue
            for t,v in sp:
                if r['sent_s']<=t<=min(closest,r['sent_s']+.15) and abs(math.remainder(v-r['command']['course'],math.tau))<1e-4:
                    if math.remainder(before-v,math.tau)>1e-4 and 1e-4<math.remainder(track-v,math.tau)<math.pi/2:
                        changes.append((t,math.degrees(math.remainder(track-v,math.tau))))
                    break
    result=dict(first_echo=first_echo,closest_s=round(closest-start,4),distance_m=round(clearance,4),left_m=left(start),
                matched=len(changes),left_after_m=left(changes[0][0]) if changes else None,
                first_command_s=round(changes[0][0]-start,4) if changes else None,
                peak_left_deg=round(max((v for t,v in changes),default=0),4))
    if 'No measured distinction' in str(record.get('problem')):
        import validate
        import wind_report as weather
        topics=[topic,'position_setpoint_triplet','airspeed','vehicle_local_position_groundtruth']
        ulog=ULog(str(log),message_name_filter_list=topics)
        events=[json.loads(line) for line in (work/'sortie.jsonl').read_text().splitlines()]
        phases=[r for r in events if 'phase' in r and r['phase']!='LAUNCH EVENT']
        check(tuple(r['phase'] for r in phases)==validate.PHASES,'Missing phases')
        profile=read(work/'scenario.json')['wind']
        contact=validate.contact(ulog,phases[0])['first_ground_sample_us']/1e6
        f=ulog.get_dataset('position_setpoint_triplet').data
        land=next(int(t)/1e6 for t,v,k in zip(f['timestamp'],f['current.valid'],f['current.type']) if v and k==4)
        result['wind']={'survey':weather.measure(ulog,profile,phases[5]['monotonic_s'],phases[6]['monotonic_s']),
                        'landing':weather.measure(ulog,profile,land+1.,contact-.15)}
    return result


if __name__=='__main__':
    import argparse
    import json
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root',type=Path,help='Campaign directory with retained failed flights')
    args=cli.parse_args()
    base=args.root
    reg=read(base/'regression/report.json')['attempt_records']
    runs={}
    for i,rec in enumerate(reg,1):
        if rec['outcome']!='PASS':
            runs[i]=(next((base/'regression'/f'case-{i:02d}').glob('trial*')),rec)
    for path in sorted((base/'expanded').glob('case-*/record.json')):
        rec=read(path)
        if rec['outcome']!='PASS' and rec['case']['group'] not in main.GROUND:
            runs[rec['case']['id']]=(path.parent/'trial',rec)
    results={}
    for i,(work,rec) in runs.items():
        p=work/'lateral.json'
        if not (p.exists() and 'monotonic_s' in read(p)):
            continue
        try:
            row=post(work,rec)
        except (ValueError,KeyError) as err:
            if str(err)=='Wrong log':
                raise
            row=dict(unavailable=str(err))
        results[i]=dict(ulog_sha256=rec['ulog_sha256'],**row)
    print(json.dumps(results,indent=2,allow_nan=False))
