"""Draw the repeated landing comparison from two audited series, without maps."""
import argparse
import json
import math
from pathlib import Path


LABELS = {'weak_track':'Tracking', 'vertical':'Vertical avoidance',
          'blocked_return':'Blocked route', 'standard':'Standard'}


def render(baseline, candidate):
    runs = baseline['runs'] + candidate['runs']
    if (len(runs) != len({r['ulog_sha256'] for r in runs})
            or baseline['precision_m'] != candidate['precision_m']):
        raise ValueError('Require different flights and a common precision target')
    values = [r[point+'_offset_m_east_north'][0] for r in runs for point in ['contact','stop']]
    left = min(-10,math.floor(min(values)/5)*5)
    right = max(45,math.ceil(max(values)/5)*5)
    axis = lambda x: 227+(x-left)/(right-left)*604
    missed = any(r.get('mission_validation','PASS')!='PASS' for r in runs)
    height = 328 + len(runs)*38 + (26 if missed else 0)
    ink,green,grey,orange = '#163a40','#007664','#627483','#b35516'
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1060" height="{height}" viewBox="0 0 1060 {height}">',
           '<title>First contact and stop, by simulated flight</title>',
           '<desc>The horizontal axis shows displacement east of the aim point. Values at right include lateral error.</desc>',
           f'<rect width="1060" height="{height}" fill="#f3f6f5"/>',
           '<g font-family="system-ui, sans-serif">']
    def text(x,y,label,size=14,weight=450,colour=ink,anchor='start'):
        out.append(f'<text x="{x:.2f}" y="{y}" text-anchor="{anchor}" font-size="{size}" '
                   f'font-weight="{weight}" fill="{colour}">{label}</text>')
    def line(x1,y1,x2,y2,stroke,width=1):
        out.append(f'<path d="M{x1:.2f} {y1}L{x2:.2f} {y2}" stroke="{stroke}" stroke-width="{width}"/>')
    def dot(x,y,colour,fill):
        out.append(f'<circle cx="{x:.2f}" cy="{y}" r="5" stroke="{colour}" stroke-width="2.5" fill="{fill}"/>')
    text(32,45,'Where did the aircraft land?',30,700)
    text(32,76,'PX4 SIH    /    Same aim point and approach    /    Distances in metres',16)
    dot(686,64,ink,ink)
    text(701,69,'First contact',15,600)
    dot(862,64,grey,'white')
    text(877,69,'Stopped',15,600)
    text(32,121,'FLIGHT',13,700,grey)
    text(227,121,'ALONG THE APPROACH',13,700,grey)
    text(922,121,'CONTACT',13,700,grey,'end')
    text(1024,121,'STOP',13,700,grey,'end')
    y = 140
    for series,version,colour in [(baseline,'5.1',orange),(candidate,'5.2',green)]:
        end=y+40+38*len(series['runs'])
        out.append(f'<rect x="22" y="{y}" width="1016" height="{end-y}" rx="14" fill="white"/>')
        summary=series['contact']
        text(36,y+25,f"{version}     /     {series['trials']} flights",16,700,colour)
        text(227,y+25,f"Mean touchdown error  {summary['mean_m']:.2f} m      ·      Worst  {summary['worst_m']:.2f} m",16,650,colour)
        for v in range(left,right+1,5):
            line(axis(v),y+35,axis(v),end-5,ink if v==0 else '#e1e9e9',1.8 if v==0 else 1)
        for i,row in enumerate(series['runs']):
            yy=y+55+i*38
            text(36,yy+5,str(row['run']).zfill(2),13,600,grey)
            failed=row.get('mission_validation','PASS')!='PASS'
            text(67,yy+5,LABELS[row['scenario']]+(' *' if failed else ''),colour=orange if failed else ink)
            start,stop=(axis(row[key+'_offset_m_east_north'][0]) for key in ('contact','stop'))
            line(start,yy,stop,yy,'#a4b8b8',2.5)
            dot(stop,yy,grey,'white')
            dot(start,yy,colour,colour)
            text(922,yy+5,f"{row['contact_error_m']:.3f}",16,650,colour,'end')
            text(1024,yy+5,f"{row['stop_error_m']:.3f}",16,500,ink,'end')
        y=end+14
    for v in range(left,right+1,5):
        text(axis(v),y+9,'Aim' if v==0 else f'{v:+d}',13,650 if v==0 else 450,ink,'middle')
    text(32,y+47,'Positive values indicate travel past the aim point. The two columns show radial distance, including lateral error.',15)
    if missed:
        text(32,y+73,'* Landed and disarmed. The survey missed a required avoidance demonstration.',15,600,orange)
    return '\n'.join(out+['</g></svg>'])


if __name__=='__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('baseline',type=Path)
    args.add_argument('candidate',type=Path)
    p=args.parse_args()
    print(render(json.loads(p.baseline.read_text()),json.loads(p.candidate.read_text())))
