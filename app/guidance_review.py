"""Offline flight review. Summarise active requests without exporting site data."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import webbrowser

if __package__:
    from . import observation_time, observation60
else:
    import observation_time, observation60

COLOURS = dict(FOLLOW='#147361', SEARCH='#577893', ACQUIRE='#8a6cba',
               LOST='#aa4033', AVOID='#bc7505')


def numeric(x):
    return type(x) in (float,int) and math.isfinite(x)


def read(path):
    rows=[]
    goal=None
    origin=None
    previous=None
    interrupted=False
    with Path(path).open(encoding='utf-8') as f:
        for i,line in enumerate(f,1):
            event=json.loads(line)
            if not isinstance(event,dict):
                raise ValueError(f'Invalid record at line {i}.')
            if event.get('bridge')!='ACTIVE':
                if previous is not None and ('bridge' in event or 'rejected' in event or 'watchdog_fault' in event):
                    interrupted=True
                if 'desired_m' in event:
                    goal=event['desired_m']
                continue
            t=event.get('sent_s')
            if not numeric(t) or (rows and t<=rows[-1]['t']):
                raise ValueError(f'Check the request clock at line {i}.')
            c=event['command']
            h=event.get('health',{})
            feedback=event.get('feedback',{})
            energy=h.get('energy') or {}
            state=c['state']
            if state not in COLOURS:
                raise ValueError(f'Unrecognised flight state at line {i}.')
            d=c['distance']
            if d is not None and (not numeric(d) or d<=0):
                raise ValueError(f'Invalid range at line {i}.')
            if d is not None and numeric(feedback.get('range_error_m')) and goal is None:
                goal=d-feedback['range_error_m']
            height=event['pose'].get('alt')
            if origin is None and numeric(height):
                origin=height
            def relative(z):
                return z-origin if numeric(z) and origin is not None else None
            vertical=feedback.get('vertical_action')
            if vertical not in (None,'CLIMB','DESCEND','HOLD'):
                raise ValueError(f'Unrecognised vertical action at line {i}.')
            continuity=observation60.continuity(previous,event)
            continuity['sample_gap'] |= interrupted
            previous=event
            interrupted=False
            watchdog=h.get('watchdog') or {}
            rows.append(dict(**continuity, speed_response_s=feedback.get('speed_response_s'),
                             response_weight=feedback.get('response_weight'),
                             measured_acceleration_mps2=feedback.get('measured_acceleration_mps2'),
                             watchdog_margin_ms=watchdog.get('margin_ms') if isinstance(watchdog,dict) else None,
                             vertical=vertical,height=relative(height),
                             requested_height=relative(c.get('altitude')),t=t,state=state,d=d,requested=c['eas'],actual=event['pose']['eas'],
                             battery=h.get('battery_pct'),budget=energy.get('survey_budget_s'),
                             age=h.get('camera_age_ms'),scan=h.get('scan_age_ms'),
                             bank=h.get('bank_deg'),spread=feedback.get('drift_spread_mps'),
                             held=feedback.get('last_positions_held',0),gps=h.get('gps_error_m'),
                             power=h.get('electrical_w'),temperature=h.get('battery_temperature_c'),
                             range_uncertainty=feedback.get('range_uncertainty_m'),
                             weak=event.get('vision') in ('uncertain','ambiguous','lost')))
    if not rows:
        raise ValueError('This file has no active flight requests.')
    if goal is not None and (not numeric(goal) or goal<=0):
        raise ValueError('Invalid distance goal.')
    for row in rows:
        if not all(numeric(row[k]) and row[k]>0 for k in ('requested','actual')):
            raise ValueError('Check measured and requested airspeeds.')
    return rows,goal


def plot(rows,series,ref=None):
    vals=[r.get(key) for key,_,_ in series for r in rows if numeric(r.get(key))]
    if not vals:
        return '<p>No observations available</p>'
    if ref is not None:
        vals.append(ref)
    lo,hi=min(vals),max(vals)
    pad=max(.1,(hi-lo)*.12)
    lo,hi=lo-pad,hi+pad
    start=rows[0]['t']
    span=max(.1,rows[-1]['t']-start)
    x=lambda t:65+848*(t-start)/span
    y=lambda v:145-120*(v-lo)/(hi-lo)
    legend=''.join(f'<b style="color:{color}">● {label}</b> ' for _,color,label in series)
    svg=[f'<p>{legend}</p><svg viewBox="0 0 935 180" role="img">']
    for i in range(3):
        v=lo+i*(hi-lo)/2
        svg.append(f'<path d="M65 {y(v)}h848" stroke="#d4dfe2"/><text x="58" y="{y(v)+4}" text-anchor="end">{v:.1f}</text>')
    for i in range(5):
        svg.append(f'<text x="{x(start+span*i/4)}" y="170" text-anchor="middle">{span*i/4:.1f}s</text>')
    if ref is not None:
        svg.append(f'<path d="M65 {y(ref)}h848" stroke="#333" stroke-width="2" stroke-dasharray="6 5"/>')
    for key,color,label in series:
        points=[]
        prev=None
        for r in rows:
            value=r[key]
            if not numeric(value):
                prev=None
                continue
            move=(prev is None or r['t']-prev>=.25-1.e-9 or r.get('sample_gap')
                  or key=='d' and r.get('identity_break'))
            points.append(f'{"M" if move else "L"}{x(r["t"]):.2f} {y(value):.2f}')
            if move:
                points.append('l.01 0')
            prev=r['t']
        svg.append(f'<path d="{" ".join(points)}" fill="none" stroke="{color}" stroke-linecap="round" stroke-width="2.5"/>')
    return ''.join(svg)+'</svg>'


def render(rows,goal,synthetic=False,tolerance=5.,minimum_s=5.):
    coverage=observation_time.measure(rows,goal,tolerance)
    def seconds(k):
        value=coverage[k]
        return 'Unavailable' if value is None else f'{value:.1f} s'
    cells=[('Range available','visible_s'),('Following','follow_s'),('Estimate in band','within_s'),
           ('Whole interval in band','supported_s'),('Longest continuous interval in band','longest_s'),
           ('Excluded timing gaps','unknown_gap_s'),
           ('Sustained speed shortfall','speed_shortfall_s')]
    intervals=''.join(f'<div>{label}<strong>{seconds(k)}</strong></div>' for label,k in cells)

    first=rows[0]['t']
    duration=rows[-1]['t']-first
    counts=Counter(r['state'] for r in rows)
    timeline=''.join(f'<span title="{r["t"]-first:.2f} seconds · {r["state"]}" style="background:{COLOURS[r["state"]]}"></span>' for r in rows)
    actions=Counter(r.get('vertical') for r in rows)
    legend=' '.join(f'<b style="color:{c}">{s.title()} {counts[s]}</b>' for s,c in COLOURS.items())
    distance=[r['d'] for r in rows if r['state']=='FOLLOW' and numeric(r['d'])]
    error='No matched follow samples'
    if distance and goal is not None:
        mae=sum(abs(v-goal) for v in distance)/len(distance)
        error=f'{mae:.2f} m mean absolute error across {len(distance)} follow requests'
    def stat(key,unit,fn=max):
        v=[r[key] for r in rows if numeric(r[key])]
        return f'{fn(v):.1f} {unit}' if v else 'Unavailable'
    metrics=[('Peak camera age',stat('age','ms')),('Peak scan age',stat('scan','ms')),
             ('Largest range uncertainty',stat('range_uncertainty','m')),
             ('Largest drift variation',stat('spread','m/s')),
             ('Lowest battery',stat('battery','%',min)),('Least survey time to reserve after recovery',stat('budget','s',min)),
             ('Largest reported GPS error',stat('gps','m')),('Peak electrical draw',stat('power','W')),
             ('Peak battery temperature',stat('temperature','°C'))]
    response=[]
    for key,title,unit,fn in (
            ('speed_response_s','Longest speed response window','s',max),
            ('response_weight','Peak response correction weight','',max),
            ('measured_acceleration_mps2','Lowest measured airspeed change','m/s²',min),
            ('measured_acceleration_mps2','Highest measured airspeed change','m/s²',max),
            ('watchdog_margin_ms','Smallest watchdog time margin','ms',min)):
        values=[r[key] for r in rows if numeric(r.get(key))]
        if values:
            response.append(f'<div>{title}<strong>{fn(values):.3f} {unit}</strong></div>')
    overview=('<section><h2>Aircraft response and timing</h2><article>'+''.join(response)+
              '</article><p>Speed response measures the recent window of observed airspeed lag. '
              'The weight ranges from zero to one. The watchdog margin is the time left before '
              'the tightest monitored deadline.</p></section>' if response else '')
    cards=''.join(f'<div>{k}<strong>{v}</strong></div>' for k,v in metrics)
    label='PX4 SIMULATION · SYNTHETIC SENSOR INPUTS' if synthetic else 'RECORDED REQUESTS · SENSOR ESTIMATES'
    goal_text='The distance goal was unavailable.' if goal is None else f'The dashed line shows the {goal:g} m goal.'
    return f"""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Flight review · Raptor Bench</title>
<style>
*{{box-sizing:border-box}}body{{margin:0 auto;padding:32px 4%;max-width:1080px;background:#f3f5f2;color:#173a3e;font:16px/1.48 system-ui,sans-serif}}
header,section{{border-radius:16px;background:white;padding:22px 4%;margin-bottom:16px;break-inside:avoid}}header{{background:#113d40;color:white}}
h1{{font-size:clamp(28px,5vw,44px);margin:10px 0}}h2,p{{margin:.4em 0}}small{{font-weight:700;letter-spacing:1px;color:#95efd4}}
b{{display:inline-block;margin-right:14px}}article{{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:16px;margin:15px 0}}
strong{{display:block;font-size:1.2em}}aside{{display:flex;height:24px;margin:16px 0;border-radius:6px;overflow:hidden}}
span{{flex:1}}svg{{display:block;width:100%;font-size:14px;fill:#3a525c}}@media print{{body{{padding:0}}*{{print-color-adjust:exact}}}}
table{{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}}
th,td{{padding:.5em;text-align:left;border-bottom:1px solid #d3e1dd;white-space:nowrap}}
th{{background:#e5f4ed}}tr{{break-inside:avoid}}
</style><header><small>RAPTOR BENCH · {label}</small><h1>Flight review</h1>
{len(rows)} active requests over {duration:.2f} seconds · {sum(r['weak'] for r in rows)} weak observations</header>
<section><h2>How guidance changed</h2><aside>{timeline}</aside>{legend}
<p>Each strip represents one request in order. A diversion can override another state. The charts below use seconds from the first active request.</p></section>
<section><h2>Bird distance · metres</h2><strong>{error}</strong>
{plot(rows,[('d','#147361','Available range estimates')],goal)}
<p>{goal_text} Gaps have no usable range. The error compares the controller’s measurements with the goal. It cannot verify stereo accuracy or individual identity.</p></section>
<section><h2>Observation time</h2><p>The review band extends {tolerance:g} m either side of the distance goal.
This setting changes only the report.</p><article>{intervals}</article>
<p>Time counts between consecutive readings less than 250 ms apart. Both must meet the condition.
Band times require following. The stricter measure also requires both reported uncertainty intervals
to fit in the band. Without uncertainty data that time stays at zero. Review footage separately for identity and behaviour.</p></section>
{observation60.section(rows,goal,tolerance,minimum_s)}
{overview}
<section><h2>Equivalent airspeed · m/s</h2>
{plot(rows,[('requested','#7d49a5','Requested'),('actual','#147361','Reported by aircraft')])}
<p>Measured airspeed can lag a request. The shortfall counter includes follow periods of at least two continuous seconds with the bird beyond the review band and reported airspeed at least 2 m/s below the request. It cannot diagnose the cause. This chart excludes the launch, return and landing phases.</p></section>
<section><h2>Height change · metres</h2>
<strong>{actions['CLIMB']} climb · {actions['DESCEND']} descent · {actions['HOLD']} hold requests for avoidance</strong>
{plot(rows,[('requested_height','#7d49a5','Requested'),('height','#147361','Reported by aircraft')])}
<p>Relative to the first reported survey height. A height request alone cannot establish obstacle clearance.</p></section>
<section><h2>Sensor timing · milliseconds</h2>
{plot(rows,[('age','#147361','Camera'),('scan','#7d49a5','Scanner')])}
<p>Camera age starts when the host read finishes. It excludes time buffered inside the camera.</p></section>
<section><h2>Sensor and battery checks</h2><article>{cards}</article>
<p>Drift variation includes sensor and aircraft motion effects. Energy estimates depend on recent draw and the recovery allowance. Missing values are left unavailable.</p></section></html>"""


def export(source,destination,synthetic=False,tolerance=5.,minimum_s=5.):
    data=render(*read(source),synthetic=synthetic,tolerance=tolerance,minimum_s=minimum_s)
    with Path(destination).open('x',encoding='utf-8') as out:
        out.write(data+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log',type=Path,nargs='?')
    parser.add_argument('output',type=Path,nargs='?')
    parser.add_argument('--synthetic',action='store_true')
    parser.add_argument('--tolerance',type=float,default=5.,help='Metres either side of the goal, for this report only')
    parser.add_argument('--minimum-seconds',type=float,default=5.,
                        help='Shortest continuous observation to count in the report (default 5 seconds)')
    args=parser.parse_args()
    if args.log:
        export(args.log,args.output or args.log.with_suffix('.review.html'),args.synthetic,args.tolerance,args.minimum_seconds)
        return
    from tkinter import Tk, filedialog, messagebox, simpledialog
    root=Tk()
    root.withdraw()
    try:
        log=filedialog.askopenfilename(title='Open guidance.jsonl or a simulator sortie.jsonl',filetypes=[('Flight logs','*.jsonl')])
        if not log:
            return
        tolerance=simpledialog.askfloat('Observation time','Metres either side of the distance goal for this report',
                                        initialvalue=args.tolerance,minvalue=.001,parent=root)
        if tolerance is None:
            return
        minimum=simpledialog.askfloat('Observation clips','Minimum continuous observation length in seconds',
                                      initialvalue=args.minimum_seconds,minvalue=0.,parent=root)
        if minimum is None:
            return
        dest=filedialog.asksaveasfilename(title='Save a new flight review',initialfile='Flight_review.html',defaultextension='.html')
        if dest:
            export(log,dest,Path(log).name=='sortie.jsonl',tolerance,minimum)
            webbrowser.open(Path(dest).resolve().as_uri())
    except (ValueError,OSError,KeyError,TypeError,AttributeError) as e:
        messagebox.showerror('Cannot build flight review',str(e))
    finally:
        root.destroy()


if __name__=='__main__':
    main()
