"""Generate the three-flight plot from 120 s SIH exercise directories."""
import argparse
import json
import math
from pathlib import Path


def load(directory):
    audit=json.loads((directory/'result.json').read_text())
    rows=[r for r in map(json.loads,(directory/'sortie.jsonl').read_text().splitlines())
          if r.get('bridge')=='ACTIVE']
    if (audit['scenario']['survey_seconds']!=120 or audit['requested_range_m']!=55
            or len(rows)!=audit['range_report']['active_requests']
            or not 119<rows[-1]['sent_s']-rows[0]['sent_s']<=120.3):
        raise ValueError('Expected the complete 120 s reference exercise')
    return audit,rows


def render(before,after,vertical):
    out=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1060 824" width="1060" height="824">',
         '<title>Raptor Bench · three 120-second PX4 surveys</title>',
         '<desc>Estimated bird range for the old and new controllers. '
         'Altitude requests and responses for separate obstacle tests.</desc>',
         '<rect width="1060" height="824" fill="#f3f6f5"/>',
         '<g font-family="system-ui, sans-serif" fill="#163a3c">']
    def text(x,y,value,size=14,weight=450,anchor='start',colour='#163a3c'):
        out.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-weight="{weight}" '
                   f'font-size="{size}" fill="{colour}">{value}</text>')
    def line(x1,y1,x2,y2,stroke='#cfdbd9',dash=''):
        out.append(f'<path d="M{x1} {y1}L{x2} {y2}" stroke="{stroke}" {dash}/>')
    text(32,42,'How closely did the aircraft hold 55 m?',29,700)
    text(32,71,'PX4 SIH   /   Synthetic observations   /   Same turning bird model   /   Three separate flights',16)
    def x(t):
        return 84+7.75*t
    for i,(audit,rows) in enumerate((before,after,vertical)):
        first=rows[0]['sent_s']
        top=152+216*i
        out.append(f'<rect x="28" y="{top-56}" width="1004" height="206" fill="white" rx="14"/>')
        if i<2:
            title=['5.0 baseline','5.1 distance control'][i]+'   ·   Estimated range (m)'
            label=f"Mean absolute error while following    {audit['mean_absolute_follow_error_m']:.3f} m"
            series=[(lambda r:r['command']['distance'],['#596d87','#007b68'][i])]
            ticks=(52.5,55,57.5,60)
        else:
            title='5.1 vertical avoidance   ·   Height change (m)'
            label=''
            text(612,top-23,'Altitude request',15,650,colour='#7751a8')
            text(792,top-23,'Reported by aircraft',15,650,colour='#007b68')
            initial=rows[0]['pose']['alt']
            series=[(lambda r:r['command']['altitude']-initial,'#7751a8'),
                    (lambda r:r['pose']['alt']-initial,'#007b68')]
            envelope=math.ceil(max(abs(fn(r)) for fn,_ in series for r in rows))
            ticks=(-envelope,0,envelope)
        text(45,top-23,title,19,650)
        text(1012,top-23,label,16,600,'end')
        def y(v):
            if not ticks[0]<=v<=ticks[-1]:
                raise ValueError('Unexpected plot bounds')
            return top+112*(ticks[-1]-v)/(ticks[-1]-ticks[0])
        for tick in ticks:
            yy=round(y(tick),1)
            text(74,yy+5,f'{tick:g}',13,500,'end')
            line(84,yy,1014,yy)
        for t in range(0,121,20):
            xx=x(t)
            line(xx,top,xx,top+112,'#dfebe8')
            text(xx,top+134,str(t)+' s',13,450,'middle')
        if i<2:
            line(84,y(55),1014,y(55),'#007b68','stroke-dasharray="6 4"')
            for g in audit['range_report']['interruptions']:
                xx=x(g['start_s'])
                line(xx,top,xx,top+112,'#c74c2d','stroke-dasharray="3 3"')
        else:
            for a in audit['vertical_avoidance']['encounters']:
                xx=x(a['appearance_s'])
                width=x(a['seconds_to_pass'])-x(0)
                out.append(f'<rect x="{xx:.1f}" y="{top}" width="{width:.1f}" height="112" fill="#f9dfae"/>')
                text(xx+width+4,top-4,'Low point' if a['action']=='CLIMB' else 'High point',12,600)
        for fn,colour in series:
            path=[]
            move=True
            for r in rows:
                v=fn(r)
                if v is None:
                    move=True
                    continue
                path.append(('M' if move else 'L')+f"{x(r['sent_s']-first):.1f} {y(v):.1f}")
                move=False
            out.append(f'<path d="{"".join(path)}" fill="none" stroke="{colour}" stroke-width="2" stroke-linejoin="round"/>')
    text(32,768,'Red lines mark ambiguous observations. Range curves include every measured state. Error uses FOLLOW only.',15)
    text(32,794,'Gold bands run from first sight to closest horizontal approach. Height is relative to the start of the survey.',15)
    return '\n'.join(out+['</g></svg>'])


if __name__=='__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('trials',type=Path,nargs=3,metavar='TRIAL')
    print(render(*map(load,args.parse_args().trials)))
