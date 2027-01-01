"""Recover first failed path checks in the five retained case 767 rejections.

Use only measured, time-matched positions from the synthetic camera. The
aircraft poses stay fixed to the old trace. This cannot predict a new flight.
"""
import argparse
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

HERE=Path(__file__).resolve().parent
for d in (HERE,HERE.parent/'app'):
    if str(d) not in sys.path:
        sys.path.insert(0,str(d))
import bird_stream, field_area, flight_input, horizon_scan, local_guidance as g
import camera_loop55, long_survey, mission


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def require(x,why):
    if not x:
        raise ValueError(why)


def read(path):
    return json.loads(path.read_text())


def inputs(root):
    sources=read(HERE/'qualification57.json')['trials']
    runs={}
    for name in sorted(sources):
        attempt=next((x for x in sources[name] if x.get('id')==767 and 'interruption' in x),None)
        if not attempt:
            continue
        folder=root/name/'case-767'
        record=read(folder/'record.json')
        work=folder/'trial'
        trace=work/'sortie.jsonl'
        views=work/'views.json'
        require(digest(trace)==record['sortie.jsonl_sha256']==attempt['sortie.jsonl_sha256']
                and digest(views)==record['views.json_sha256'],'Source changed')
        origin=read(work/'target.json')['activated_s']
        samples={round(t+origin,6):(t,v) for t,v in read(views)}
        rows=[r for r in map(json.loads,trace.read_text().splitlines()) if 'vision' in r]
        require('rejected' in rows[-1] and record['case']['seed']==attempt['seed'],'Wrong failure')
        chunk=[]
        for r in rows[-33:]:
            a=r['environment']
            require(not (a['samples_fru_cm_tag'] or a['span_veto']) and
                    a['ranges_cm']==[4100]*72 and r['sampled_sectors']==72 and
                    r['nearest_m']>45,'Unexpected scene')
            t,v=samples[round(r['capture_s'],6)]
            chunk.append([r['monotonic_s'],r['scan_mid_s'],r['capture_s'],r['pose'],
                          r['vision'],r.get('generation'),t,v,r.get('command')])
        runs[name]=dict(source=attempt['sortie.jsonl_sha256'],views=record['views.json_sha256'],
                        seed=attempt['seed'],rows=chunk)
    require(len(runs)==5,'Incomplete failure set')
    return runs


def observation(index,row,prior,seed):
    _,_,capture,_,state,gen,t,v,cmd=row
    ambiguous=long_survey.ambiguous(t)
    require(state==('ambiguous' if ambiguous else 'tracking'),'Unexpected image state')
    sample=bird_stream.Sample(index,capture,state,gen or prior,'f'*64,1,'synthetic bird')
    if ambiguous:
        return sample
    s=camera_loop55.measured(replace(sample,xyz_frd=tuple(v),identity=(1,1),
                                     confidence=.96,encounter=1),seed,t)
    if cmd:
        require(abs(s.range_m-cmd['distance'])<1e-8,'Camera reproduction mismatch')
    return s


def replay(record):
    area=field_area.Area((field_area.Shape(True,((mission.LAT,mission.LON),),1500.),))
    cfg=NS(selection=NS(digest='f'*64,class_id=1,label='synthetic bird'),desired=55.,minimum=12.)
    planner=g.Planner(area,mission.limits(),cfg,return_margin=147.05)
    rows=record['rows']
    prior=1
    for i,r in enumerate(rows):
        now,mid,_,pose,_,_,_,_,cmd=r
        p=flight_input.Pose(**pose)
        s=observation(i,r,prior,record['seed'])
        prior=s.generation
        # The surviving 41 m bounds are truncated in the old diagnostic
        # log. They still contain the entire 34 m horizon plus margin.
        scan=horizon_scan.Evidence((41.,)*72,56.,72,(None,)*72,midpoint=mid,echoes=())
        if i:
            planner.last=g.Command(**rows[i-1][-1])
            if planner.last.track:
                planner.last=replace(planner.last,track=tuple(planner.last.track))
        try:
            planner.step(p,scan,s,now)
        except g.NoLocalRoute:
            require(i==len(rows)-1 and cmd is None,'Early rejection')
            f=planner.feedback
            require(sum(f['turn_vetoes'].values())==len(f['rejected_turns'])==f['candidates_checked'],
                    'Missing rejected candidate')
            return dict(checked=f['candidates_checked'],reasons=f['turn_vetoes'],
                        rejected_turns=f['rejected_turns'],
                        last_fix_age_s=round(now-planner.pending[-1].fix.t,4),
                        held=len(planner.pending),restored_samples=len(planner.track.history))
    raise ValueError('Refusal did not reproduce')


def summarize(data):
    trials=read(HERE/'qualification57.json')['trials']
    expect={name:r for name,rows in trials.items() for r in rows
            if r.get('id')==767 and 'interruption' in r}
    require(data.keys()==expect.keys(),'Wrong trial list')
    result={}
    for name,record in data.items():
        require(record['source']==expect[name]['sortie.jsonl_sha256'],'Unrecognized trial')
        result[name]=replay(record)
        require(result[name]['last_fix_age_s']==expect[name]['interruption']['pre_loss_age_s'],
                'Age mismatch')
    return result


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root',type=Path)
    args=cli.parse_args()
    if args.root:
        traces=inputs(args.root)
        print(json.dumps(dict(traces=traces,summary=summarize(traces)),allow_nan=False))
    else:
        data=read(HERE/'replay58.json')
        result=summarize(data['traces'])
        require(json.loads(json.dumps(result))==data['summary'],'Outdated results')
        print(json.dumps({k:{a:b for a,b in v.items() if a!='rejected_turns'}
                          for k,v in result.items()},indent=2))
