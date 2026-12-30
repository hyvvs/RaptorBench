"""Generate a static, auditable comparison of horizontal error and descent rate."""
import argparse
from html import escape
import json
from pathlib import Path
import math
from statistics import mean

WINDS={'calm':'Calm','head':'Headwind','cross':'Crosswind','tail':'Tailwind','gust':'Gusts'}
TASKS={'weak_track':'Tracking','vertical':'Vertical avoidance','blocked_return':'Blocked route'}


def render(report,baseline):
    rows=sorted(report['attempt_records'],key=lambda r:(list(WINDS).index(r['wind']),list(TASKS).index(r['mode'])))
    if not rows or len(rows)!=report['attempts']:
        raise ValueError('Missing campaign rows')
    ok=[r['landing'] for r in rows if r['outcome']=='PASS']
    if not ok or len(ok)!=report['mission_passes']:
        raise ValueError('Check passing flights')
    measured=ok+[r['landing_only'] for r in rows if r.get('landing_only') is not None]
    for land in measured:
        if not math.isfinite(land['contact_error_m']) or not math.isfinite(land['speed_before_contact']['down_mps']):
            raise ValueError('Missing landing measurement')
    h=230+len(rows)*40
    ink,dim,blue,green,warning='#132f3d','#445f70','#16569c','#007359','#ac460b'
    out=[f'<svg xmlns="http://www.w3.org/2000/svg" width="1030" height="{h}" viewBox="0 0 1030 {h}">',
         '<title>Raptor Bench airborne wind tests in PX4 SIH</title>',
         '<desc>Contact error is distance from the unchanged aim point. Descent speed is sampled at ten centimetres above the ground. Dashed lines mark previous means.</desc>',
         '<rect width="100%" height="100%" fill="white"/><g font-family="system-ui, sans-serif">']
    def text(x,y,value,colour=ink,size=15,weight=450,align='start'):
        out.append(f'<text x="{x}" y="{y}" text-anchor="{align}" font-size="{size}" font-weight="{weight}" fill="{colour}">{escape(str(value))}</text>')
    def line(x,y,end,height,col,width=1,extra=''):
        out.append(f'<path d="M{x} {y}L{end} {height}" stroke="{col}" stroke-width="{width}" {extra}/>')
    text(28,44,'Landing performance across wind conditions',ink,29,730)
    text(29,76,f"PX4 SIH     /     Full missions passed   {len(ok)} of {len(rows)} attempts     /     Wind direction relative to final approach",dim,16)
    text(30,119,'WIND',dim,13,710)
    text(172,119,'SURVEY',dim,13,710)
    text(368,119,'TOUCHDOWN ERROR   (m)',blue,13,710)
    text(705,119,'DESCENT AT 10 cm   (m/s)',green,13,710)
    top=140
    base_speed=mean(r['speed_before_contact']['down_mps'] for r in baseline['runs'])
    base_dist=baseline['contact']['mean_m']
    limit=max(4.,math.ceil(max(r['contact_error_m'] for r in measured)))
    speed_limit=max(1.,math.ceil(10*max(r['speed_before_contact']['down_mps'] for r in measured))/10)
    bottom=top+len(rows)*40
    for i,r in enumerate(rows):
        if i%2==0:
            out.append(f'<rect x="16" y="{top+i*40}" width="998" height="40" fill="#eff5f5"/>')
    for x,ref,scale,colour in ((368,base_dist,limit,blue),(705,base_speed,speed_limit,green)):
        mark=x+225*ref/scale
        line(mark,top,mark,bottom,colour,1.3,'stroke-dasharray="4 4"')
    for i,r in enumerate(rows):
        y=top+i*40+20
        if not i or rows[i-1]['wind']!=r['wind']:
            line(17,y-20,1013,y-20,'#bfcecf')
            text(29,y+5,WINDS[r['wind']],ink,16,650)
        text(172,y+5,TASKS[r['mode']])
        passed=r['outcome']=='PASS'
        if not passed and not r.get('landing_only'):
            text(540,y+5,r['outcome'].replace('_',' ').capitalize(),warning,15,650)
            continue
        land=r['landing'] if passed else r['landing_only']
        for left,value,scale,col in [(368,land['contact_error_m'],limit,blue),
                                     (705,land['speed_before_contact']['down_mps'],speed_limit,green)]:
            if value<0:
                raise ValueError('Expected positive distance and downward motion')
            if not passed:
                col=warning
            end=left+225*value/scale
            line(left,y,end,y,col,4)
            out.append(f'<circle cx="{end}" cy="{y}" r="5" fill="{col}"/>')
            text(left+287,y+5,f'{value:.3f}',col,15,640,'end')
    text(29,bottom+36,f"Dashed lines show 5.2 means over 12 calm flights     /     {base_dist:.2f} m error     /     {base_speed:.2f} m/s down",ink,15,600)
    text(29,bottom+63,'Orange bars show measured landings that failed a mission check. Both scales start at zero. Shorter bars are better.',dim,15)
    return '\n'.join(out+['</g></svg>'])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report',type=Path)
    args=parser.parse_args()
    base=Path(__file__).with_name('landings52.json')
    print(render(json.loads(args.report.read_text()),json.loads(base.read_text())))
