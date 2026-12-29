"""Render the lateral ULog comparison with the same scale on both axes."""
import csv
import json
from pathlib import Path
import sys
import math

def load(folder):
    result=json.loads((folder/'result.json').read_text())
    with (folder/'approach.csv').open() as source:
        points=[(float(row['along_m']),-float(row['cross_m'])) for row in csv.DictReader(source)]
    if not points or not all(math.isfinite(x) and math.isfinite(y) for x,y in points):
        raise ValueError('Missing or invalid positions')
    return result,points

def render(standard,comparison,descent=None):
    (base,a),(alt,b)=map(load,(standard,comparison))
    limit=base['approach']['lateral_limit_after_margin_m']
    if (limit!=alt['approach']['lateral_limit_after_margin_m'] or
            not base['navigator'].startswith('unmodified') or not alt['navigator'].startswith('SIH-only')):
        raise ValueError("Choose baseline then experiment with identical corridor limits.")
    if not all(-580<x<80 and -100<y<240 for x,y in a+b):
        raise ValueError("Change the plot extents to include the whole flight.")
    h=1.35
    def X(x): return 78+(x+580)*h
    def Y(y): return 130+(240-y)*h
    height=974 if descent else 680
    out=[f'<svg xmlns="http://www.w3.org/2000/svg" width="1024" height="{height}" viewBox="0 0 1024 {height}" role="img">',
         '<title>PX4 simulator final approach and landing checks from autopilot logs.</title>',
         f'<rect width="1024" height="{height}" rx="14" fill="#f8fafc"/>',
         '<g font-family="system-ui,sans-serif" fill="#183149">',
         '<text x="40" y="46" font-size="26" font-weight="700">Final approach in PX4 simulation</text>',
         '<text x="40" y="76" font-size="16">Top view from LAND selection through disarm. Both axes are in metres.</text>']
    def text(x,y,value,size=14,anchor='start'):
        out.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}">{value}</text>')
    def line(x1,y1,x2,y2,stroke,w=1):
        out.append(f'<path d="M{x1} {y1}L{x2} {y2}" stroke="{stroke}" stroke-width="{w}"/>')
    out.append(f'<rect fill="#d9e7f2" x="{X(-505)}" y="{Y(limit)}" width="{585*h}" height="{2*limit*h}"/>')
    for x in range(-500,1,100):
        line(X(x),Y(240),X(x),Y(-100),'#c4d2de')
        text(X(x),Y(-100)+22,str(x),14,'middle')
    for y in range(-100,201,50):
        line(X(-580),Y(y),X(80),Y(y),'#c4d2de')
        text(X(-580)-12,Y(y)+5,str(y),14,'end')
    line(X(-505),Y(0),X(80),Y(0),'#6b8195',2)
    for i,(flight,pts,colour,label) in enumerate(((base,a,'#b24219','PX4 v1.17.0'),(alt,b,'#006c66','Revised approach'))):
        x=45+477*i
        line(x,107,x+30,107,colour,4)
        peak=flight['approach']['peak_abs_cross_track_m']
        text(x+40,112,f'{label}   ·   {peak:g} m peak deviation',16)
        # Downsample only the display. The audit uses every recorded fix.
        samples=pts[::max(1,len(pts)//360)]+[pts[-1]]
        data=' '.join(f'{X(x):.1f},{Y(y):.1f}' for x,y in samples)
        out.append(f'<polyline points="{data}" fill="none" stroke="{colour}" stroke-width="4" stroke-linejoin="round"/>')
    out.append(f'<circle cx="{X(0)}" cy="{Y(0)}" r="6" fill="white" stroke="#142d45" stroke-width="2.5"/>')
    text(X(-490),Y(-39),f'Blue band · ±{limit:g} m lateral allowance',15)
    text(X(-137),Y(-39),'Planned contact',15)
    line(X(-34),Y(-27),X(-4),Y(-5),'#183149')
    text(515,646,'Distance along the planned approach relative to contact (m)',16,'middle')
    if descent:
        final,_=load(descent)
        if not final['sih_descent_experiment']:
            raise ValueError("Expected the descent experiment as the third input.")
        cases=[base,alt,final]
        radius=base['touchdown']['allowed_radius_m']
        if not all(c['touchdown']['allowed_radius_m']==radius for c in cases):
            raise ValueError("Inconsistent touchdown bounds.")
        scale=610/max(2*radius,max(c['touchdown']['radial_error_m'] for c in cases))
        line(40,676,984,676,'#c4d2de')
        text(40,717,'Touchdown distance from target',24)
        text(40,747,'The first ground sample is measured separately from the final stop.',16)
        axis=290
        x=axis+scale*radius
        text(x,789,f'{radius:g} m test limit',15,'middle')
        for i,(f,name) in enumerate(zip(cases,('PX4 v1.17.0','Revised approach','Approach + descent'))):
            y=818+54*i
            d=f['touchdown']['radial_error_m']
            colour='#006c66' if f['touchdown']['inside_touchdown_radius'] else '#b24219'
            text(40,y+6,name,17)
            line(axis,y,axis+610,y,'#e1e9ef',18)
            line(axis,y,axis+scale*d,y,colour,18)
            text(980,y+6,f'{d:g} m',16,'end')
        line(x,797,x,948,'#183149',2)
    out.append('</g></svg>')
    return '\n'.join(out)+'\n'

if __name__=='__main__':
    print(render(*[Path(p) for p in sys.argv[1:]]),end='')
