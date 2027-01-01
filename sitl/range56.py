"""Rebuild the accessible paired-flight chart from comparison56.json."""
import argparse
import math
from pathlib import Path

if __package__:
    from . import review56 as review
else:
    import review56 as review


def draw(data):
    summary = review.summarize(data)['paired']
    runs = data['trials']
    def index(name):
        return {r['id']: r for r in runs[name]}
    old, new = index('baseline56'), index('follow56d')
    ids = sorted(summary['ids'], key=lambda i: new[i]['mae_m'])
    if not ids:
        raise ValueError('No common passing flights')
    top = 233
    height = top+len(ids)*29+75
    ink, faint, green = '#132e3b', '#51667a', '#006f66'
    extent = max(5, 5*math.ceil(max(r[i]['mae_m'] for r in (old,new) for i in ids)/5))
    def x(v):
        return round(192+475*v/extent, 2)
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="968" height="{height}" '
         f'viewBox="0 0 968 {height}" role="img" aria-labelledby="title description">',
         '<title id="title">Error in distance from the simulated bird</title>',
         f'<desc id="description">Mean absolute error by flight, sorted by 5.6 error. '
         f'Of {len(ids)} cases passing both revisions, {summary["improved"]} had lower error.</desc>',
         f'<rect width="968" height="{height}" fill="#ffffff"/>',
         '<g font-family="DejaVu Sans, sans-serif">']
    def label(a,b,txt,size=14,color=ink,weight=400,anchor='start'):
        s.append(f'<text x="{a}" y="{b}" font-size="{size}" fill="{color}" '
                 f'font-weight="{weight}" text-anchor="{anchor}">{txt}</text>')
    def line(a,b,c,d,fill='#dce5ec',w=1):
        s.append(f'<line x1="{a}" y1="{b}" x2="{c}" y2="{d}" stroke="{fill}" stroke-width="{w}"/>')
    label(26,32,'RAPTOR BENCH    /    PX4 SIMULATION',13,green,700)
    label(26,68,'How close did the aircraft stay to the 55 m goal?',28,ink,700)
    label(26,96,f'Mean absolute distance error per flight. Only the {len(ids)} cases that passed both versions are shown.',16)
    label(26,130,'A smaller error is better',15,ink,700)
    for j,(version,color) in enumerate([('5.5', faint),('5.6',green)]):
        a = 315+j*190
        value = summary[('before','after')[j]]['mean_flight_mae_m']
        label(a,130,f'{version} mean    {value:.2f} m',15,color,700)
    label(942,130,f'{summary["improved"]} of {len(ids)} improved',15,ink,700,'end')
    line(26,151,942,151)
    label(25,190,'Case',13,faint,700)
    label(80,190,'Scenario',13,faint,700)
    label(192,174,'Absolute error (m)',13,faint,700)
    for a,title,color in [(753,'5.5 (m)',faint),(835,'5.6 (m)',green),(942,'Change (m)',ink)]:
        label(a,190,title,13,color,700,'end')
    for j in range(len(ids)):
        if j%2==0:
            s.append(f'<rect x="17" y="{top+j*29-15}" width="934" height="29" fill="#f3f7fa"/>')
    for n in range(0, extent+1, 5):
        label(x(n),201,n,12,faint,400,'middle')
        line(x(n),211,x(n),top+29*len(ids)-15)
    for j,i in enumerate(ids):
        a,b = old[i]['mae_m'], new[i]['mae_m']
        y = top+j*29
        label(25,y+5,i,14,ink,700)
        label(80,y+5,review.CASES[i]['group'].title(),13)
        line(x(a),y,x(b),y,'#8296a3',2)
        s.append(f'<circle cx="{x(a)}" cy="{y}" r="5.6" fill="white" stroke="{faint}" stroke-width="2"/>')
        s.append(f'<circle cx="{x(b)}" cy="{y}" r="3.9" fill="{green}"/>')
        label(753,y+5,f'{a:.2f}',14,faint,400,'end')
        label(835,y+5,f'{b:.2f}',14,green,700,'end')
        label(942,y+5,f'{b-a:+.2f}',14,green if b<a else '#98421f',400,'end')
    label(25,height-40,'Change is 5.6 minus 5.5, calculated before rounding. Circles show 5.5 in outline and 5.6 in green.',14,faint)
    label(25,height-16,'These selected flights used synthetic observations. Camera detection accuracy was not measured here.',14,faint)
    return '\n'.join([*s,'</g>','</svg>',''])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    output = draw(review.read(review.ARCHIVE))
    if args.check:
        if output != Path(__file__).with_suffix('.svg').read_text(encoding='utf-8'):
            raise SystemExit('Published chart differs from evidence')
        print('Paired range chart matches.')
    else:
        print(output, end='')
