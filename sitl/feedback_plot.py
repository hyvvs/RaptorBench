"""Publish a coordinate-free view of one survey and a set of landing audits."""
import argparse
import json
import math
from pathlib import Path
from xml.sax.saxutils import escape

COLOURS={'SEARCH':'#4e7598','ACQUIRE':'#7650a1','FOLLOW':'#087568','LOST':'#b73c35','AVOID':'#ac6908'}
INK='#173844'
MUTED='#465f6a'
LINE='#d2dddb'


def extract(path):
    samples=[]
    with path.open(encoding='utf-8') as stream:
        for record in stream:
            event=json.loads(record)
            if event.get('bridge')!='ACTIVE':
                continue
            c=event['command']
            if not samples:
                t0=event['sent_s']
            d=c['distance']
            samples.append([round(event['sent_s']-t0,3),c['state'],None if d is None else round(d,3),
                            round(c['eas'],3),round(event['pose']['eas'],3)])
    if not samples:
        raise ValueError('Missing active survey')
    return dict(columns=['elapsed_s','state','range_m','requested_eas_mps','observed_eas_proxy_mps'],
                samples=samples)


def render(samples,results):
    if not samples or not results:
        raise ValueError("Provide survey and landing records.")
    if any(b[0]<=a[0] for a,b in zip(samples,samples[1:])):
        raise ValueError("Invalid survey clock.")
    if any(s not in COLOURS or not all(math.isfinite(x) for x in (t,a,b))
           or (d is not None and (not math.isfinite(d) or d<=0)) or (s=='LOST' and d is not None)
           for t,s,d,a,b in samples):
        raise ValueError("Unrecognised state or missing evidence.")
    if any(r['requested_range_m']!=results[-1]['requested_range_m'] or
           r['touchdown']['allowed_radius_m']!=results[-1]['touchdown']['allowed_radius_m']
           for r in results):
        raise ValueError('Do not compare different goals or touchdown limits.')
    if len(samples)!=sum(results[-1]['active_requests'].values()):
        raise ValueError('Request count mismatch.')
    goal=results[-1]['requested_range_m']
    limit=results[-1]['touchdown']['allowed_radius_m']
    lines=668+len(results)*43
    svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="{lines}" viewBox="0 0 1000 {lines}" font-family="DejaVu Sans, sans-serif">',
         '<title>Raptor Bench fixed-wing simulation. Range and airspeed over time, plus touchdown errors.</title>',
         '<rect width="100%" height="100%" fill="#f7faf8"/>']
    def text(x,y,value,size=15,colour=INK,anchor='start',bold=False):
        svg.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-weight="{700 if bold else 400}" font-size="{size}" fill="{colour}">{escape(str(value))}</text>')
    def rect(x,y,w,h,colour):
        svg.append(f'<rect x="{x:.2f}" y="{y}" width="{w:.2f}" height="{h}" fill="{colour}"/>')
    rect(0,0,1000,96,'#103942')
    text(40,33,'RAPTOR BENCH   /   5.0      •      PX4 SIH AIRPLANE   /   SYNTHETIC INPUTS',15,'#99e1c4',bold=True)
    text(40,72,f'Flight {len(results)}   ·   Survey feedback',30,'white',bold=True)
    for i,(name,colour) in enumerate(COLOURS.items()):
        x=95+i*174
        rect(x,120,14,14,colour)
        text(x+22,132,name.title(),16,colour,bold=True)
    span=max(1,math.ceil(samples[-1][0]))
    x=lambda t:95+848*t/span
    for i,row in enumerate(samples):
        end=samples[i+1][0] if i+1<len(samples) else min(span,row[0]+.1)
        rect(x(row[0]),147,max(1,x(min(row[0]+.35,end))-x(row[0])+.25),14,COLOURS[row[1]])
    def graph(top,title,series,reference=None):
        values=[r[key] for r in samples for key,colour in series if r[key] is not None]
        if reference is not None:
            values.append(reference)
        low=math.floor(min(values)-.2)
        high=math.ceil(max(values)+.2)
        y=lambda v:top+110-110*(v-low)/(high-low)
        text(40,top-19,title,18,bold=True)
        for value in (low,(low+high)*.5,high):
            rect(95,round(y(value),2),848,1,LINE)
            text(82,round(y(value)+5,2),f'{value:g}',14,MUTED,'end')
        if reference is not None:
            svg.append(f'<path d="M95 {y(reference):.1f}h848" stroke="{INK}" stroke-width="2" stroke-dasharray="6 6"/>')
        for field,colour in series:
            points=[]
            prev=None
            for row in samples:
                if row[field] is None:
                    prev=None
                    continue
                op='M' if prev is None or row[0]-prev>.35 else 'L'
                points.append(f'{op}{x(row[0]):.1f},{y(row[field]):.1f}')
                prev=row[0]
            svg.append(f'<path d="{" ".join(points)}" fill="none" stroke="{colour}" stroke-width="3" stroke-linejoin="round"/>')
    graph(219,'Bird distance   /   m',[(2,COLOURS['FOLLOW'])],goal)
    text(944,200,f'Dashed goal at {goal:g} m   ·   Gaps have no range estimate',15,MUTED,'end')
    graph(388,'Equivalent airspeed   /   m/s',[(3,COLOURS['ACQUIRE']),(4,COLOURS['FOLLOW'])])
    text(766,369,'Requested',15,COLOURS['ACQUIRE'],'end',True)
    text(945,369,'Reported proxy',15,COLOURS['FOLLOW'],'end',True)
    for i in range(7):
        text(round(x(span*i/6),2),525,f'{span*i/6:g} s',14,MUTED,'middle')
    rect(40,550,920,1,LINE)
    text(40,587,'First ground contact   /   radial error',21,bold=True)
    text(942,587,f'Dashed limit at {limit:g} m',15,MUTED,'end')
    scale=596/max(2*limit,max(r['touchdown']['radial_error_m'] for r in results))
    for j,r in enumerate(results):
        y=612+43*j
        t=r['touchdown']
        error=t['radial_error_m']
        colour=COLOURS['FOLLOW'] if t['inside_touchdown_radius'] else COLOURS['LOST']
        text(42,y+14,f'Flight {j+1}',16,INK,bold=True)
        rect(160,y,596,16,'#e1eae6')
        rect(160,y,error*scale,16,colour)
        text(780,y+14,f'{error:.2f} m',16,colour,bold=True)
        text(943,y+14,'Inside' if t['inside_touchdown_radius'] else 'Outside',15,colour,'end')
    svg.append(f'<path d="M{160+limit*scale:.1f} 604v{len(results)*43-9}" stroke="{INK}" stroke-width="2" stroke-dasharray="4 4"/>')
    text(40,lines-24,'Different simulator configurations. Ground contact is measured separately from the final stop.',15,MUTED)
    return '\n'.join(svg+['</svg>'])+'\n'


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('survey',type=Path,help='sortie.jsonl or a reduced survey JSON')
    parser.add_argument('results',type=Path,nargs='+',help='Results in order, chart shows the last survey')
    parser.add_argument('--extract',type=Path,help='Also save only the plotted columns')
    args=parser.parse_args()
    survey=extract(args.survey) if args.survey.suffix=='.jsonl' else json.loads(args.survey.read_text())
    svg=render(survey['samples'],[json.loads(p.read_text()) for p in args.results])
    if args.extract:
        with args.extract.open('x') as out:
            json.dump(survey,out,allow_nan=False)
            out.write('\n')
    print(svg,end='')
