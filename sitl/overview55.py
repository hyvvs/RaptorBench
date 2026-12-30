"""A static, accessible index of every recorded campaign attempt."""
from html import escape

from sweep55 import GROUPS,GROUND


LABELS=dict(regression='Original missions',weather='Weather',surface='Landing surfaces',
            camera='Stereo camera',sensor='Sensor loss',power='Battery and power',
            link='Telemetry loss',airframe='Aircraft settings',extended='Longer survey',mixed='Combined')


def render(summary,rows):
    if [r['id'] for r in rows]!=list(range(1,901)) or sum(r['outcome']=='PASS' for r in rows)!=summary['passed']:
        raise ValueError('Need 900 ordered outcomes')
    ink,muted,teal,blue,rust='#103438','#436061','#006758','#2f5894','#ad3516'
    out=['<svg xmlns="http://www.w3.org/2000/svg" width="1160" height="1050" viewBox="0 0 1160 1050" role="img" aria-labelledby="title description">',
         '<title id="title">Raptor Bench 5.5 simulation results</title>',
         '<desc id="description">Each row shows the number of cases meeting the checks. Each square represents one test, ordered by ID from left to right. A diagonal mark means a failed check.</desc>',
         '<rect width="1160" height="1050" fill="#f3f6f1"/><g font-family="DejaVu Sans, sans-serif">']
    def text(x,y,s,size=16,colour=ink,bold=400,anchor='start'):
        out.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}" font-size="{size}" fill="{colour}" font-weight="{bold}">{escape(str(s))}</text>')
    def rect(x,y,w,h,colour,radius=2):
        out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{radius}" fill="{colour}"/>')
    rect(0,0,1160,210,ink,0)
    text(44,40,'RAPTOR BENCH   /   5.5      •      PX4 SIH AIRPLANE   /   10041',16,'#a1e2d0',700)
    text(44,92,'900 simulated cases',40,'white',700)
    for x,k,n,label in ((44,'flight_passes',725,'Flight checks passed'),(410,'landed',725,'Landed and disarmed'),
                        (793,'ground_passes',175,'Ground challenges passed')):
        text(x,151,f'{summary[k]} / {n}',30,'white',700)
        text(x,179,label,17,'#d7eae6')
    text(44,250,'Test group',16,muted,700)
    text(349,250,'Passed',16,muted,700,'end')
    text(390,250,'One square per case   /   up to 50 per line',16,muted,700)
    text(1112,250,'Case IDs',16,muted,700,'end')
    y=268
    for group,n in GROUPS.items():
        subset=[r for r in rows if r['group']==group]
        if len(subset)!=n:
            raise ValueError('Missing case')
        count=sum(r['outcome']=='PASS' for r in subset)
        if count!=summary['groups'][group]['passed']:
            raise ValueError('Count mismatch')
        height=62 if n<=100 else 97
        colour=blue if group in GROUND else teal
        rect(30,y,1100,height-5,'white',8)
        text(44,y+35,LABELS[group],17,ink,700)
        text(349,y+35,f'{count} / {n}',17,colour,700,'end')
        text(1112,y+35,f"{subset[0]['id']}–{subset[-1]['id']}",15,muted,400,'end')
        top=y+int((height-5-12*((n+49)//50))/2)
        for i,row in enumerate(subset):
            x,t=390+(i%50)*12,top+(i//50)*12
            failed=row['outcome']!='PASS'
            rect(x,t,10,10,rust if failed else colour,1)
            if failed:
                out.append(f'<path d="M{x+2} {t+8}l6 -6" stroke="white" stroke-width="1.6"/>')
        y+=height
    for x,label,colour in ((44,'Flight passed',teal),(250,'Ground response verified',blue),
                           (575,'Failed or incomplete',rust)):
        rect(x,947,13,13,colour)
        text(x+21,959,label,16,ink,700)
    text(44,997,'Landing is counted separately from verification. Ground cases test launch refusal or withheld release.',16,muted)
    text(44,1024,'Generic fixed-wing simulation with synthetic sensing. Image inference and scanner replays are separate.',16,muted)
    return '\n'.join(out+['</g></svg>',''])
