"""Render three repetitions of the 15 SIH wind scenarios from campaign.py."""
import argparse
from html import escape
import json
from pathlib import Path
from statistics import mean

WINDS={'calm':'Calm','head':'Headwind','cross':'Crosswind','tail':'Tailwind','gust':'Varying'}
MISSIONS={'weak_track':'Tracking','vertical':'Vertical avoidance','blocked_return':'Blocked route'}


def matrix(report):
    records=report['attempt_records']
    lookup={(r['wind'],r['mode'],r['repetition']):r for r in records}
    expected={(w,m,i) for w in WINDS for m in MISSIONS for i in (1,2,3)}
    if len(records)!=45 or report['attempts']!=45 or set(lookup)!=expected:
        raise ValueError('Expected exactly three distinct repetitions of each mission and wind')
    if sum(r['outcome']=='PASS' for r in records)!=report['mission_passes']:
        raise ValueError('Mission count differs from the records')
    return [(wind,mode,[lookup[wind,mode,i] for i in (1,2,3)]) for wind in WINDS for mode in MISSIONS]


def render(report):
    rows=matrix(report)
    ink='#172e3b'
    muted='#465e6a'
    green='#006453'
    red='#953617'
    out=['<svg xmlns="http://www.w3.org/2000/svg" width="1090" height="920" viewBox="0 0 1090 920" role="img" aria-labelledby="title detail">',
         '<title id="title">PX4 mission checks and landing measurements by wind</title>',
         '<desc id="detail">Each row shows three independent flights and mean measurements over all recorded landings for that combination.</desc>',
         '<rect width="1090" height="920" fill="#ffffff"/><g font-family="DejaVu Sans, sans-serif">']
    def text(x,y,value,size=16,color=ink,weight=400,anchor='start'):
        out.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" fill="{color}" font-weight="{weight}">{escape(str(value))}</text>')
    def rect(x,y,w,h,fill,r=0):
        out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}"/>')
    rect(0,0,1090,118,ink)
    version=report['attempt_records'][0].get('version','5.4')
    text(32,34,f'RAPTOR BENCH   /   {version}       •       PX4 SIH AIRPLANE',15,'#99dacf',700)
    text(32,77,'Wind and landing results',32,'#ffffff',700)
    text(1056,55,f"{report['mission_passes']} / 45 passed",28,'#ffffff',700,'end')
    text(1056,85,f"{report['reported_landed_and_disarmed']} landed and disarmed",17,'#bfe5dd',400,'end')
    text(32,150,'Wind on final',15,muted,700)
    text(184,150,'Mission',15,muted,700)
    for i,x in enumerate((393,474,555),1):
        text(x,150,f'Run {i}',15,muted,700,'middle')
    for x,label in zip((705,808,917,1051),('Contact','Slide','Stop','Down')):
        text(x,150,label,15,muted,700,'end')
    for i,(wind,mode,cases) in enumerate(rows):
        y=165+40*i
        if i//3%2==0:
            rect(18,y,1054,40,'#f1f6f7')
        if i%3==0:
            rect(18,y,1054,1,'#c7d7dc')
            text(32,y+66,WINDS[wind],17,ink,700)
        text(184,y+26,MISSIONS[mode])
        landings=[]
        for x,case in zip((393,474,555),cases):
            landing=case.get('landing') or case.get('landing_only')
            if landing:
                landings.append(landing)
            status=case['outcome']
            label='Pass' if status=='PASS' else 'Audit' if status=='AUDIT_FAILED' else 'Stop'
            if status=='PASS' and not landing['within_precision']:
                label='Goal'
            passed=label=='Pass'
            rect(x-33,y+6,66,28,'#d7f0e9' if passed else '#ffe3d7',6)
            text(x,y+26,label,15,green if passed else red,700,'middle')
        for x,key in zip((705,808,917),('contact_error_m','slide_m','stop_error_m')):
            v=f'{mean(r[key] for r in landings):.2f} m' if landings else '—'
            text(x,y+26,v,16,ink,700 if key=='slide_m' else 400,'end')
        sink=mean(r['speed_before_contact']['down_mps'] for r in landings) if landings else None
        text(1051,y+26,'—' if sink is None else f'{sink:.2f} m/s',16,ink,400,'end')
    rect(18,765,1054,1,'#c7d7dc')
    text(32,798,'Columns show means for measured landings. Contact and stop are distances from the same aim point.',16,ink,700)
    text(32,827,'Slide measures travel after contact. Down is vertical speed at 10 cm. Wind directions refer to final approach.',16,muted)
    text(32,856,'Audit = failed check     •     Stop = incomplete or failed process     •     Goal = contact beyond 10 m',15,muted)
    text(32,888,'Synthetic observations and a level ground model. Actual airframe, sensor and surface performance remain untested.',15,muted)
    out.append('</g></svg>')
    return '\n'.join(out)+'\n'


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report',type=Path)
    args=parser.parse_args()
    print(render(json.loads(args.report.read_text())),end='')
