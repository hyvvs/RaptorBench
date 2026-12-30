"""Offline Raptor Bench session review. Run without arguments for the picker."""
from __future__ import annotations

import argparse
import base64
from bisect import bisect_left, bisect_right
import csv
from dataclasses import dataclass
from html import escape
from itertools import groupby
import json
import math
from pathlib import Path
import shutil
from statistics import median
import tempfile

if __package__:
    from . import behaviour, science_motion
    from .flight_review import identifier, number
    from .model_catalog import file_digest
else:
    import behaviour, science_motion
    from flight_review import identifier, number
    from model_catalog import file_digest


@dataclass(slots=True)
class Frame:
    index: int
    t: float
    count: int
    status: str
    segment: str = ""
    track: str = ""
    identity: tuple | None = None
    box: tuple | None = None
    distance: float | None = None
    near: float | None = None
    far: float | None = None
    delay: float | None = None
    decision: str = ""
    camera_shift: float | None = None
    contrast: float | None = None
    edge: float | None = None

    @property
    def clean(self):
        return self.status=="Single track"

    @property
    def key(self):
        return (self.status,self.segment,self.track,self.identity) if self.clean else (self.status,)


@dataclass(frozen=True)
class Event:
    kind: str
    start: int
    end: int
    summary: str
    detail: str


def _rows(path,required):
    with path.open(encoding="utf-8-sig",newline="") as stream:
        r=csv.DictReader(stream,strict=True)
        headers=r.fieldnames or []
        if not set(required.split()).issubset(headers) or len(set(headers))!=len(headers):
            raise ValueError(f"Check the original headings in {path.name}.")
        for row in r:
            if None in row or None in row.values():
                raise ValueError(f"Truncated data in {path.name}.")
            yield row


def _base(row,count):
    i=identifier(row["frame"],"frame")
    t=number(row["elapsed_s"],"camera time",low=0)
    n=identifier(row[count],"detection count")
    return Frame(i,t,n,"Multiple" if n>1 else "Uncertain" if n else "No detection")


def _attach(f,row,camera):
    if row["state"]!="tracking" or f.count!=1:
        return
    f.status="Single track"
    f.segment,f.track=row["segment"],row["track_id"]
    fields=("x1","y1","x2","y2") if camera else ("left","top","right","bottom")
    if all(row.get(k) for k in fields):
        box=tuple(identifier(row[k],"box coordinate") for k in fields)
        if box[2]>box[0] and box[3]>box[1]:
            f.box=box
    f.distance=number(row.get("range_m"),"distance",True,0) or None
    if f.distance and camera:
        f.near=number(row.get("near_m"),"near bound",True,0)
        f.far=number(row.get("far_m"),"far bound",True,0)
        if (f.near is None or f.near>f.distance or (f.far is not None and f.far<f.distance)):
            raise ValueError("Check the range interval in the original recording.")


def _association(path,frames):
    rows=_rows(path,"frame capture_s state encounter generation decision segment track_id")
    offset=None
    for f,row in zip(frames,rows,strict=True):
        clock=number(row["capture_s"],"camera timestamp",low=0)
        if offset is None:
            offset=clock-f.t
        if row["frame"]!=str(f.index) or abs(clock-f.t-offset)>.005:
            raise ValueError("The appearance log does not match the camera times.")
        if f.clean and (f.segment,f.track)!=(row["segment"],row["track_id"]):
            raise ValueError("The appearance log does not match the image track.")
        f.decision=row["decision"]
        dx=number(row.get("compensation_px_x"),"image correction",True)
        dy=number(row.get("compensation_px_y"),"image correction",True)
        if dx is not None and dy is not None:
            f.camera_shift=math.hypot(dx,dy)
        f.contrast=number(row.get("contrast"),"contrast",True,0)
        f.edge=number(row.get("edge_strength"),"edge strength",True,0)
        if f.decision=="minimum_crossing":
            f.status="Uncertain"
            continue
        if row["state"]=="tracking":
            if not f.clean or not row["encounter"] or f.decision not in {"matched","continuous","new"}:
                raise ValueError("Inconsistent visual encounter evidence.")
            f.identity=(row["generation"],row["encounter"])
        elif f.clean:
            f.status="Uncertain"


def _check_counts(path,frames):
    """Use sparse per-box records to verify group sizes when available."""
    sidecar=path.with_name("detections.csv")
    if sidecar.exists():
        present=set()
        groups=groupby(_rows(sidecar,"frame elapsed_s count"),lambda row:identifier(row["frame"],"frame"))
        for i,group in groups:
            if i>=len(frames) or i in present:
                raise ValueError("Invalid detection frame sequence.")
            present.add(i)
            n=0
            for row in group:
                if (number(row["elapsed_s"],"detection time")!=frames[i].t or
                        identifier(row["count"],"detection count")!=frames[i].count):
                    raise ValueError("The per-box detection archive disagrees with observations.csv.")
                n+=1
            if n!=frames[i].count:
                raise ValueError("Incomplete per-box detection archive.")
        if any(f.count and f.index not in present for f in frames):
            raise ValueError("Missing frames from the per-box detection archive.")
    stamps=path.with_name("timestamps.csv")
    if stamps.exists():
        for row,f in zip(_rows(stamps,"frame time_s"),frames,strict=True):
            if row["frame"]!=str(f.index) or number(row["time_s"],"capture time")!=f.t:
                raise ValueError("Camera timestamps do not match the recorded observations.")


def _read(path):
    camera=path.name=="observations.csv"
    if not camera and path.name!="birds.csv":
        raise ValueError("Choose observations.csv or birds.csv from a completed recording.")
    frames=[]
    goal=None
    if camera:
        for row in _rows(path,"frame elapsed_s count state segment track_id"):
            f=_base(row,"count")
            _attach(f,row,True)
            f.delay=number(row.get("processing_ms"),"processing delay",True,0)
            target=number(row.get("desired_m"),"requested distance",True,0)
            if frames and target!=goal:
                raise ValueError("Distance preferences changed within the camera recording.")
            goal=target
            frames.append(f)
    else:
        # birds.csv has one row per detection. frames.csv restores empty frames.
        frames=[_base(r,"detections") for r in _rows(path.with_name("frames.csv"),"frame elapsed_s detections")]
        detections=iter(_rows(path,"frame elapsed_s state segment track_id"))
        for f in frames:
            for _ in range(f.count):
                r=next(detections,None)
                if (r is None or r["frame"]!=str(f.index)
                        or number(r["elapsed_s"],"frame time")!=f.t):
                    raise ValueError("The frame counts do not match birds.csv.")
                _attach(f,r,False)
        if next(detections,None):
            raise ValueError("Extra detections after frames.csv ends.")
    if not frames:
        raise ValueError("No recorded frames.")
    if any(f.index!=i or i and f.t<=frames[i-1].t for i,f in enumerate(frames)):
        raise ValueError("Expected complete, ordered frames and increasing times.")
    evidence=path.with_name("association.csv")
    if camera:
        _check_counts(path,frames)
    if camera and evidence.exists():
        _association(evidence,frames)
    return frames,goal


def _runs(frames):
    start=0
    for i in range(1,len(frames)):
        if frames[i].key!=frames[i-1].key or frames[i].t-frames[i-1].t>.35:
            yield frames[start:i]
            start=i
    yield frames[start:]


def _turn(run):
    if len(run)<10 or run[-1].t-run[0].t<.75 or any(not f.box for f in run):
        return []
    track=[]
    sizes=[]
    for f in run:
        l,t,r,b=f.box
        track.append((f.t,((l+r)/2,(t+b)/2)))
        sizes.append(max(r-l,b-t))
    return science_motion._path(science_motion._windows(track),max(3.,.5*median(sizes)),"px","image")


def _motion_events(run):
    if len(run)<10 or run[-1].t-run[0].t<.75:
        return
    candidates=_turn(run)
    candidates.extend(science_motion._range([dict(t=f.t,range_m=f.distance,near_m=f.near) for f in run]))
    for c in candidates:
        yield Event("Movement",run[0].index,run[-1].index,c.label,c.evidence)


def _change(run,goal):
    """First clearly above-to-below transition in each continuous encounter.

    Keep uncertain readings in the interval but never let them qualify the
    two ends of the crossing. Compare adjacent, disjoint two-second windows.
    """
    if not goal:
        return
    above=None
    for i,f in enumerate(run):
        if f.near is not None and f.near>goal:
            above=f
        if not (above and f.far is not None and f.far<goal and f.t-above.t<=2):
            continue
        def label(rows):
            if (len(rows)<10 or rows[-1].t-rows[0].t<1.5 or
                    sum(bool(s.near and s.near>goal) if rows[-1].t<f.t else
                        bool(s.far and s.far<goal) for s in rows)<.7*len(rows)):
                return "insufficient evidence"
            turn=_turn(rows)
            return turn[0].label if turn else "unclear image motion"
        before=[x for x in run[:i] if x.t>=f.t-2.]
        after=[x for x in run[i:] if x.t<f.t+2.]
        start,end=label(before),label(after)
        yield Event("Proximity",f.index,f.index,"Range fell below the goal",
                    f"{above.distance:.1f} → {f.distance:.1f} m. Two seconds before · {start}. "
                    f"Two seconds after · {end}. Compare with observer notes and camera motion.")
        return


def analyse(frames,goal,entries=()):
    events=[]
    for f in frames:
        if f.decision=="minimum_crossing":
            events.append(Event("Proximity",f.index,f.index,"Minimum distance alert",
                                "The near estimate reached the recorded minimum. Check the original frame."))
    for a,b in zip(frames,frames[1:]):
        if b.t-a.t>.35:
            events.append(Event("Timing",a.index,b.index,"Frame interval over 350 ms",
                                f"{b.t-a.t:.3f} s between observations. Check recording cadence."))
    for run in _runs(frames):
        a,b=run[0],run[-1]
        if a.status=="Multiple":
            events.append(Event("Group",a.index,b.index,"Multiple detections",
                                f"Peak of {max(f.count for f in run)} selected-label boxes in a frame."))
        elif a.clean:
            for _,part in groupby(run,key=lambda f:int((f.t-a.t)/4.)):
                events.extend(_motion_events(list(part)))
            events.extend(_change(run,goal))
        elif a.status=="Uncertain":
            events.append(Event("Review",a.index,b.index,"Identity or range uncertain",
                                "Check the source frames before assigning an individual."))
        elif a.index and frames[a.index-1].clean:
            events.append(Event("Review",a.index,b.index,"Lost visual contact",
                                "No selected-label detection during this interval."))
    for e in entries:
        events.append(Event("Observed",e.start,e.end,e.behaviour,
                            f"Sighting {e.segment} · Observer confidence {e.confidence}"))
    return sorted(events,key=lambda e:(e.start,e.kind,e.end))


def sample_video(path,frames):
    """Optional read-only visual inspection of a recorded camera stream."""
    import cv2 as cv
    import numpy as np
    movie=path.with_name("capture.avi")
    if path.name!="observations.csv" or movie.is_symlink() or not movie.is_file():
        raise ValueError("Choose a recording with its original capture.avi for image checks.")
    cap=cv.VideoCapture(str(movie))
    result=[]
    try:
        if not cap.isOpened() or round(cap.get(cv.CAP_PROP_FRAME_COUNT))!=len(frames):
            raise ValueError("Camera video and log lengths disagree.")
        n=min(36,len(frames))
        for k in range(n):
            i=round(k*(len(frames)-1)/max(1,n-1))
            if cap.get(cv.CAP_PROP_POS_FRAMES)!=i:
                cap.set(cv.CAP_PROP_POS_FRAMES,i)
            ok,image=cap.read()
            if not ok or cap.get(cv.CAP_PROP_POS_FRAMES)!=i+1:
                raise ValueError("Could not verify the sampled frame number.")
            w=image.shape[1]
            small=cv.resize(image,(320,max(1,round(image.shape[0]*320/w))),interpolation=cv.INTER_AREA)
            grey=cv.cvtColor(small,cv.COLOR_BGR2GRAY)
            # Fixed review resolution makes *within-session* contrasts comparable.
            shadow=float(np.mean(grey<=5))*100
            highlight=float(np.mean(grey>=250))*100
            edge=float(cv.Laplacian(grey,cv.CV_32F).var())
            ok,buf=cv.imencode(".jpg",small,[cv.IMWRITE_JPEG_QUALITY,75])
            if not ok:
                raise ValueError("Could not encode a review thumbnail.")
            result.append((i,shadow,highlight,edge,base64.b64encode(buf).decode("ascii")))
    finally:
        cap.release()
    return result


def _highlights(events,frames):
    """Pick a spread of event types and avoid replaying overlapping windows."""
    times=[f.t for f in frames]
    choices=[]
    by_kind={k:[] for k in ("Observed","Proximity","Group","Movement","Review","Timing")}
    for e in events:
        by_kind[e.kind].append(e)
    for n in range(max(map(len,by_kind.values()))):
        for candidates in by_kind.values():
            if n>=len(candidates):
                continue
            e=candidates[n]
            t=times[e.start] if e.kind in ("Timing","Proximity","Review") else (times[e.start]+times[e.end])/2
            start,end=bisect_left(times,t-1.5),bisect_right(times,t+1.5)-1
            if start>=end or any(start<=b and end>=a for a,b,_ in choices):
                continue
            choices.append((start,end,e.kind))
            if len(choices)==8:
                return sorted(choices)
    return sorted(choices)


def _reel(path,out,frames,choices):
    """Full field of view, downscaled. Never alter original pixels or timing logs."""
    import cv2 as cv
    src=path.with_name("capture.avi")
    if path.name!="observations.csv" or src.is_symlink() or not src.is_file():
        raise ValueError("A review reel requires the original camera recording.")
    cap=cv.VideoCapture(str(src))
    writer=None
    count=0
    clip=out/"highlights.avi"
    try:
        rate=cap.get(cv.CAP_PROP_FPS)
        if not cap.isOpened() or round(cap.get(cv.CAP_PROP_FRAME_COUNT))!=len(frames) or not 0<rate<=1000:
            raise ValueError("The camera recording and detection log do not agree.")
        with (out/"highlight_frames.csv").open("x",encoding="utf-8",newline="") as stream:
            rows=csv.writer(stream)
            rows.writerow(("clip_frame","source_frame","time_s","event_type","excerpt"))
            for index,(start,end,kind) in enumerate(choices,1):
                if cap.get(cv.CAP_PROP_POS_FRAMES)!=start:
                    cap.set(cv.CAP_PROP_POS_FRAMES,start)
                for i in range(start,end+1):
                    ok,img=cap.read()
                    if not ok or cap.get(cv.CAP_PROP_POS_FRAMES)!=i+1:
                        raise ValueError("Could not verify the source frame number.")
                    if writer is None:
                        h,w=img.shape[:2]
                        scale=min(1.,960/w,720/h)
                        size=int(w*scale)//2*2,int(h*scale)//2*2
                        if min(size)<32:
                            raise ValueError("Unexpected video size.")
                        writer=cv.VideoWriter(str(clip),cv.VideoWriter_fourcc(*"MJPG"),rate,size)
                        if not writer.isOpened():
                            raise ValueError("The MJPEG video writer is unavailable.")
                    if img.shape[:2]!=(h,w):
                        raise ValueError("Camera resolution changed.")
                    writer.write(cv.resize(img,size,interpolation=cv.INTER_AREA))
                    rows.writerow((count,i,frames[i].t,kind,index))
                    count+=1
    finally:
        cap.release()
        if writer is not None:
            writer.release()
    check=cv.VideoCapture(str(clip))
    try:
        if not check.isOpened() or not all(check.read()[0] for _ in range(count)) or check.read()[0]:
            raise ValueError("Could not verify the exported highlights.")
    finally:
        check.release()


def _s(value):
    return escape(str(value),quote=True)


def _quant(values,p):
    return sorted(values)[math.ceil(p*len(values))-1] if values else None


COLOURS={"Single track":"#14766a","Multiple":"#6568bf","Uncertain":"#e6a14b","No detection":"#d2dcdd"}


def _plot(frames,goal):
    """Elapsed-time bins show availability and the spread of measured ranges."""
    bins=[[] for _ in range(min(160,len(frames)))]
    span=frames[-1].t-frames[0].t
    for f in frames:
        j=min(len(bins)-1,int((f.t-frames[0].t)*len(bins)/(span or 1.)))
        bins[j].append(f)
    ranges=[f.distance for f in frames if f.clean and f.distance]
    ceiling=max([goal or 1,*ranges])*1.1
    left=80 if ranges else 0
    w=(1000-left)/len(bins)
    out=['<svg viewBox="0 0 1000 180" role="img" aria-label="Timeline of camera quality and separation">']
    if ranges:
        for fraction in (0.,.5,1.):
            y=174-125*fraction
            out.append(f'<path d="M{left} {y:.2f} H1000" stroke="#cfddda"/>'
                       f'<text x="{left-8}" y="{y+4:.2f}" text-anchor="end" fill="#486069" '
                       f'font-size="14">{fraction*ceiling:.3g} m</text>')
    for i,chunk in enumerate(bins):
        if not chunk:
            continue
        x=left+i*w
        y=36.
        out.append(f'<g><title>{chunk[0].t:.2f}–{chunk[-1].t:.2f} s · {len(chunk)} frames</title>')
        for name,colour in COLOURS.items():
            height=36*sum(f.status==name for f in chunk)/len(chunk)
            y-=height
            if height:
                out.append(f'<rect fill="{colour}" x="{x:.2f}" y="{y:.2f}" width="{w+.04:.2f}" height="{height:.2f}"/>')
        distances=[f.distance for f in chunk if f.clean and f.distance]
        if distances:
            high=174-125*max(distances)/ceiling
            low=174-125*min(distances)/ceiling
            mid=174-125*median(distances)/ceiling
            out.append(f'<path d="M{x+w/2:.2f} {high:.2f} V{low:.2f}" stroke="#68b7ac" stroke-width="2"/>'
                       f'<circle cx="{x+w/2:.2f}" cy="{mid:.2f}" r="2.6" fill="#075a53">'
                       f'<title>Median {median(distances):.2f} m</title></circle>')
        out.append('</g>')
    if goal and ranges:
        out.append(f'<path d="M{left} {174-125*goal/ceiling:.2f} H1000" stroke="#975403" stroke-width="2" stroke-dasharray="6 6"/>')
    if not ranges:
        out.append('<text x="500" y="115" text-anchor="middle" fill="#486069" font-size="18">No distance measurements on single tracks</text>')
    out.append('</svg>')
    return ''.join(out)


def _card(title,value,note):
    return f'<div><small>{_s(title)}</small><b>{_s(value)}</b><span>{_s(note)}</span></div>'


def cards(frames,goal):
    dt=[1000*(b.t-a.t) for a,b in zip(frames,frames[1:])]
    delays=[f.delay for f in frames if f.delay is not None]
    ranges=[f.distance for f in frames if f.clean and f.distance]
    clean=sum(f.clean for f in frames)
    groups=sum(f.count>1 for f in frames)
    metrics=[
        ("Single track",f"{clean/len(frames):.1%}",f"{clean:,} of {len(frames):,} frames"),
        ("Multiple boxes",f"{groups:,} frames",f"Peak count {max(f.count for f in frames)}"),
        ("Measured range",f"{median(ranges):.1f} m" if ranges else "Unavailable",f"Median over {len(ranges):,} single frames"),
        ("Goal",f"{goal:g} m" if goal else "Unset",
         f"Median absolute gap {median(abs(r-goal) for r in ranges):.2f} m" if goal and ranges else "Distance review unavailable"),
        ("Median interval",f"{median(dt):.1f} ms" if dt else "Single frame",f"{sum(t>350 for t in dt):,} intervals over 350 ms"),
        ("Processing · 95th percentile",f"{_quant(delays,.95):.1f} ms" if delays else "Unavailable",f"{len(delays):,} delay measurements"),
        ("Continuity breaks",f"{sum(f.decision in ('motion_conflict','appearance_conflict') for f in frames):,}" if any(f.decision for f in frames) else "Unavailable","Motion or appearance conflict"),
        ("Longest single track",f"{max((r[-1].t-r[0].t for r in _runs(frames) if r[0].clean),default=0):.2f} s","Excludes long gaps and ambiguity")]
    return ''.join(_card(*m) for m in metrics)


def _album(pictures):
    if not pictures:
        return ""
    def thumb(row):
        i,shadow,highlight,edge,image=row
        return (f'<figure><img alt="Frame {i}" src="data:image/jpeg;base64,{image}"><figcaption>'
                f'Frame {i:,} · Edge score {edge:.1f}<br>{shadow:.1f}% dark · {highlight:.1f}% bright</figcaption></figure>')
    return (f'<section><h2>Camera check</h2><p>{len(pictures)} evenly spaced frames. Review the lowest edge scores '
            'for blur and the brightest or darkest frames for clipping. Scene content also affects every score.</p>'
            '<div class="album">'+''.join(map(thumb,pictures))+'</div></section>')


def _page(label,digest,frames,goal,events,pictures,notice,reel):
    controls='<option value="">All events</option>'+''.join(
        f'<option>{_s(kind)}</option>' for kind in sorted({e.kind for e in events}))
    # Keep one page responsive even when a long recording generates many markers.
    displayed=events[:2000]
    rows=''.join(f'<tr data-kind="{_s(e.kind)}"><td>{_s(e.kind)}</td>'
                 f'<td>{frames[e.start].t:.2f}–{frames[e.end].t:.2f}</td><td>{e.start}–{e.end}</td>'
                 f'<td><strong>{_s(e.summary)}</strong><br>{_s(e.detail)}</td></tr>' for e in displayed)
    legend=''.join(f'<span><i style="background:{c}"></i>{_s(s)}</span>' for s,c in COLOURS.items())
    goal_text=f" Dashed line at the selected goal of {goal:g} m." if goal and any(f.clean and f.distance for f in frames) else ""
    highlights=(f'<section><h2>{len(reel)} selected excerpts</h2>'
        '<p>Open highlights.avi in the report folder. These short excerpts are joined at the nominal frame rate. '
        'Use highlight_frames.csv for the original times. Each cut starts a different event.</p>'
        '<ol>'+''.join(f'<li>{k} · frames {a}–{b} · {frames[a].t:.2f}–{frames[b].t:.2f} s</li>'
        for a,b,k in reel)+'</ol></section>') if reel else ""
    return f'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:">
<title>Session review · Raptor Bench</title>
<style>
*{{box-sizing:border-box}}body{{margin:0;background:#eef3f1;color:#163941;font:16px/1.5 system-ui,sans-serif}}
main{{margin:auto;max-width:1180px;padding:26px}}header{{padding:32px;background:#103e43;color:#fff;border-radius:20px}}
h1,h2,p,figure{{margin:0}}h1{{font:normal clamp(30px,5vw,47px)/1.2 Georgia,serif;margin:12px 0;overflow-wrap:anywhere}}
header small{{font-weight:700;letter-spacing:2px;color:#90e0bf}}h2{{font-size:21px}}section{{margin-top:20px;padding:24px;border-radius:15px;background:white}}
section p,figcaption,.charts,footer,.facts span{{color:#486069;font-size:14px}}.facts,.album{{display:grid;grid-template-columns:repeat(auto-fit,minmax(215px,1fr));gap:18px}}
.facts b{{display:block;font-size:24px;line-height:1.55}}.facts small{{font-weight:650}}
.legend,.charts,.heading{{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap}}
.legend{{font-size:14px;margin:12px 0;justify-content:flex-start}}i{{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:6px}}
svg{{display:block;width:100%;background:#f4f7f6}}.charts{{margin:4px 0}}.album{{margin-top:18px}}
figure img{{display:block;width:100%;border-radius:8px;margin-bottom:6px}}table{{border-collapse:collapse;width:100%;text-align:left;font-size:14px}}
th,td{{padding:12px;vertical-align:top;border-bottom:1px solid #dfe7e5}}th{{background:#eef3f1}}
td:last-child{{min-width:220px;overflow-wrap:anywhere}}td:first-child{{color:#116e61;font-weight:650}}
.table{{overflow:auto;max-height:650px;margin-top:18px}}select,button{{font:inherit;background:white;color:#163941;border:1px solid #849d9f;border-radius:7px;padding:7px}}
footer{{padding:20px 4px;overflow-wrap:anywhere}}.note{{padding:10px 0;color:#ffe5a7}}@media print{{button,select,label{{display:none}}.table{{max-height:none;overflow:visible}}tr,figure{{break-inside:avoid}}}}
</style></head>
<body><main><header><small>RAPTOR BENCH &nbsp; / &nbsp; SESSION REVIEW</small>
<h1>{_s(label)}</h1><p>{frames[-1].t-frames[0].t:.2f} seconds observed · {len(frames):,} frames · {sum(e.kind=="Observed" for e in events)} saved annotations</p>
{f'<p class="note">{_s(notice)}</p>' if notice else ''}</header>
<section class="facts">{cards(frames,goal)}</section>
<section><h2>Tracking and separation</h2><div class="legend">{legend}</div>
{_plot(frames,goal)}<div class="charts"><span>{frames[0].t:.2f} s</span><span>{frames[-1].t:.2f} s</span></div>
<p>The top strip shows shares of frames in equal time bins. Blank bins contain no frames. Dots show median range and bars show the spread within each bin.{goal_text} Counts refer to detected boxes and may include repeated sightings of the same bird.</p></section>
<section><div class="heading"><h2>Review queue</h2><label>Show <select id="filter">{controls}</select></label></div>
<p>Observed entries come from the saved journal. All other markers need visual review. An apparent turn can come from camera movement. A range crossing cannot establish an effect on an animal.</p>
<div class="table"><table><thead><tr><th>Source</th><th>Seconds</th><th>Frames</th><th>Evidence</th></tr></thead>
<tbody>{rows}</tbody></table></div><p id="total" aria-live="polite"></p>
<p>{len(events):,} total markers. {'Only the first 2,000 are shown. ' if len(events)>2000 else ''}See events.csv for the complete list. Check frame numbers in the original footage before annotating.</p></section>
{highlights}{_album(pictures)}
<footer>Local report · Detection log SHA-256 {_s(digest)}</footer></main>
<script>
const filter=document.getElementById('filter'), rows=[...document.querySelectorAll('tbody tr')];
function choose(){{let n=0; for(const row of rows){{row.hidden=filter.value!==''&&row.dataset.kind!==filter.value; if(!row.hidden)n++}}
document.getElementById('total').textContent=n+' markers in view'}}
filter.onchange=choose;choose()
</script></body></html>'''


def _record(path):
    if path.is_dir():
        matches=[p for p in (path/"observations.csv",path/"birds.csv") if p.is_file()]
        if len(matches)!=1:
            raise ValueError("Select exactly one observations.csv or birds.csv file.")
        path=matches[0]
    if path.name not in ("observations.csv","birds.csv") or not path.is_file():
        raise ValueError("Choose observations.csv or birds.csv from a completed recording.")
    return path


def _check_manifest(path,frames,book):
    manifest=path.with_name("manifest.json")
    if path.name!="observations.csv" or not manifest.is_file():
        return ""
    if manifest.stat().st_size>1048576:
        raise ValueError("Unexpected camera manifest size.")
    info=json.loads(manifest.read_text(encoding="utf-8-sig"))
    if (not isinstance(info,dict) or info.get("processed_frames")!=len(frames)
            or book and (info.get("detector_sha256")!=book.model or info.get("class_id")!=book.class_id)):
        raise ValueError("The camera manifest disagrees with this log.")
    return "Partial session. The recorder reported an error." if info.get("end_reason")=="error" else ""


def _inputs(path):
    names=["observations.csv","manifest.json","association.csv","timestamps.csv","detections.csv"] if path.name=="observations.csv" else ["birds.csv","frames.csv","summary.json"]
    files=[path.with_name(name) for name in names]+[path.with_suffix(".behaviour.csv")]
    if any(p.is_symlink() for p in files):
        raise ValueError("Keep the original log files together without symbolic links.")
    return {p.name:file_digest(p) for p in files if p.exists()}


def export(source,video=False,output_parent=None,highlights=False):
    """Create a fresh, self-contained folder. Never append to the source journal."""
    path=_record(Path(source).expanduser().resolve(strict=True))
    files=_inputs(path)
    frames,goal=_read(path)
    try:
        book=behaviour.Journal(path)
    except ValueError as exc:
        # A session with no confirmed bird is still informative about effort.
        if (not str(exc).startswith("No uninterrupted track was found")
                or path.with_suffix(".behaviour.csv").exists()):
            raise
        book=None
    label=book.label if book else "No confirmed tracks"
    notice=_check_manifest(path,frames,book)
    events=analyse(frames,goal,book.entries if book else ())
    pictures=sample_video(path,frames) if video else []
    reel=_highlights(events,frames) if highlights else []
    if highlights and not reel:
        notice+=" No eligible highlights were found."
    if files!=_inputs(path):
        raise ValueError("The logs changed during review. Use a completed recording.")
    html=_page(label,files[path.name],frames,goal,events,pictures,notice,reel)
    out=Path(tempfile.mkdtemp(prefix="session_review_",dir=output_parent or path.parent))
    try:
        if reel:
            _reel(path,out,frames,reel)
        with (out/"events.csv").open("x",encoding="utf-8-sig",newline="") as outcsv:
            rows=csv.writer(outcsv)
            rows.writerow(("source","start_frame","end_frame","start_s","end_s","event","evidence"))
            for e in events:
                rows.writerow((e.kind,e.start,e.end,frames[e.start].t,frames[e.end].t,
                               behaviour._safe(e.summary),behaviour._safe(e.detail)))
        with (out/"frame_checks.csv").open("x",encoding="utf-8",newline="") as outcsv:
            rows=csv.writer(outcsv)
            rows.writerow(("frame","time_s","detections","status","processing_ms","single_range_m",
                           "appearance_check","camera_shift_px","contrast","edge_strength",
                           "sample_dark_percent","sample_bright_percent","sample_edge_score"))
            samples={i:(shadow,highlight,edge) for i,shadow,highlight,edge,_ in pictures}
            for f in frames:
                rows.writerow((f.index,f.t,f.count,f.status,f.delay,f.distance if f.clean else None,
                               behaviour._safe(f.decision),f.camera_shift,f.contrast,f.edge,
                               *samples.get(f.index,(None,)*3)))
        (out/"sources.json").write_text(json.dumps(files,indent=2)+"\n",encoding="utf-8")
        page=out/"Session_review.html"
        page.write_text(html,encoding="utf-8")
        return page
    except BaseException:
        shutil.rmtree(out,ignore_errors=True)
        raise


def desktop():
    from concurrent.futures import ThreadPoolExecutor
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
    import webbrowser
    root=tk.Tk()
    root.withdraw()
    try:
        source=filedialog.askopenfilename(parent=root,title="Choose observations.csv or birds.csv",
                                          filetypes=[("Raptor Bench logs","*.csv")])
        if not source:
            return
        path=_record(Path(source))
        video=False
        if path.name=="observations.csv" and path.with_name("capture.avi").is_file():
            video=messagebox.askyesno("Camera check",
                "Include local highlights, thumbnails and image quality checks?\n\n"
                "Only use original, trusted footage. The report will contain images of the site.",
                default=messagebox.NO,parent=root)
        root.title("Session dashboard")
        ttk.Label(root,text="Reviewing the session and checking source files…",padding=22).pack()
        root.protocol("WM_DELETE_WINDOW",lambda:None)
        root.deiconify()
        with ThreadPoolExecutor(max_workers=1) as pool:
            result=pool.submit(export,path,video,highlights=video)
            def done():
                if result.done():
                    root.quit()
                else:
                    root.after(100,done)
            root.after(100,done)
            root.mainloop()
            page=result.result()
        if not webbrowser.open(page.as_uri()):
            messagebox.showinfo("Session dashboard",f"Open your report at\n{page}",parent=root)
    except Exception as exc:
        messagebox.showerror("Could not review this session",str(exc),parent=root)
    finally:
        root.destroy()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",nargs="?",help="observations.csv, birds.csv or a completed session folder")
    parser.add_argument("--sample-video",action="store_true",help="Include thumbnails from trusted capture.avi")
    parser.add_argument("--highlights",action="store_true",help="Make a short review reel from trusted capture.avi")
    parser.add_argument("--output-parent",type=Path,help="Existing folder for new review")
    args=parser.parse_args()
    if args.session is None:
        desktop()
    else:
        try:
            print(export(args.session,args.sample_video,args.output_parent,args.highlights))
        except Exception as exc:
            parser.error(str(exc))


if __name__=="__main__":
    main()
