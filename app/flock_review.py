"""Offline selected-class group observations from an integrated recording.

Local fragment numbers describe short spans of compatible pixels. The
CSV carries no confirmed individual identities, ranges or flight commands.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
from dataclasses import dataclass
from itertools import groupby
import math
from pathlib import Path
import tempfile

import cv2 as cv

if __package__:
    from . import encounter_review, framing_export, identity_guard
    from .vision_support import _Bird, _crossed, _overlap
else:
    import encounter_review, framing_export, identity_guard
    from vision_support import _Bird, _crossed, _overlap

LIMIT = 16  # cap pairwise comparisons per frame

@dataclass(frozen=True)
class Item:
    box: tuple
    image: identity_guard.Appearance | None
    original: int | None
    confidence: float

    @property
    def centre(self):
        return _Bird(None,self.confidence,self.box).centre

    @property
    def span(self):
        a,b,c,d=self.box
        return math.hypot(c-a,d-b)


def _compatible(old,new):
    if (new.image is None or old.image is None
            or not .6<=new.span/old.span<=1.67
            or math.dist(old.centre,new.centre)>min(old.span,new.span)):
        return False
    texture,colour,_=identity_guard.compare(old.image,new.image)
    return texture>=.65 and colour>=.85


class Fragments:
    """Only unambiguous two-way matches may bridge adjacent group frames."""
    def __init__(self):
        self.previous={}
        self.frame=None
        self.last=0.
        self.total=0

    def observe(self,index,time,items):
        if self.frame is None or index!=self.frame+1 or not 0<time-self.last<=.35:
            self.previous={}
        self.frame,self.last=index,time
        if not 2<=len(items)<=LIMIT:
            self.previous={}
            return [(None,"crowded" if len(items)>LIMIT else "outside group")]*len(items)

        ids=Counter(it.original for it in items if it.original is not None)
        boxes=[_Bird(i,it.confidence,it.box) for i,it in enumerate(items)]
        reasons={}
        for i,it in enumerate(items):
            if it.image is None or it.confidence<.8:
                reasons[i]="weak image"
            if ids[it.original]>1 or any(_overlap(boxes[i],box) for j,box in enumerate(boxes) if i!=j):
                reasons[i]="overlap or duplicate"
        links={i:[n for n,prior in self.previous.items() if _compatible(prior,it)]
               for i,it in enumerate(items)}
        usage=Counter(n for ids in links.values() for n in ids)
        linked={}
        for i,options in links.items():
            if options and (len(options)>1 or usage[options[0]]>1):
                reasons[i]="ambiguous"
            elif options and i not in reasons:
                linked[i]=options[0]
        before={i:_Bird(i,1.,self.previous[n].box) for i,n in linked.items()}
        for i in linked:
            if any(_crossed(boxes[i],boxes[j],before) for j in linked if i!=j):
                reasons[i]="crossing"
        result=[]
        next_items={}
        for i,it in enumerate(items):
            if i in reasons:
                result.append((None,reasons[i]))
                continue
            if i not in linked:
                self.total+=1
                linked[i]=self.total
            number=linked[i]
            result.append((number,"continued" if number in self.previous else "new"))
            next_items[number]=it
        self.previous=next_items
        return result


def _frames(folder):
    with (folder/"observations.csv").open(newline="",encoding="utf-8") as observations, \
         (folder/"detections.csv").open(newline="",encoding="utf-8") as detections:
        groups=groupby(csv.DictReader(detections),key=lambda row:int(row["frame"]))
        current=next(groups,None)
        for i,row in enumerate(csv.DictReader(observations)):
            rows=[]
            if current and current[0]==i:
                rows=list(current[1])
                current=next(groups,None)
            if (int(row["frame"])!=i or int(row["count"])!=len(rows)
                    or any(int(r["count"])!=len(rows) or any(row[k]!=r[k] for k in
                           ("segment","elapsed_s","detector_class_id","detector_label")) for r in rows)):
                raise ValueError("The multi-bird detections do not match the frame log.")
            t=float(row["elapsed_s"])
            if not math.isfinite(t) or t<0:
                raise ValueError("Invalid group time.")
            yield i,t,int(row["segment"]),rows
        if current:
            raise ValueError("Unexpected group after the end of the observation log.")


def _item(row,image,describe):
    box=tuple(int(row[k]) for k in ("x1","y1","x2","y2"))
    x,y,a,b=box
    conf=float(row["detection_score"])
    track=int(row["track_id"]) if row["track_id"] else None
    if not (0<=x<a<=image.shape[1] and 0<=y<b<=image.shape[0] and 0<=conf<=1
            and (track is None or track>=0)):
        raise ValueError("Invalid detection metadata.")
    features=identity_guard._describe(image,box) if describe else None
    return Item(box,features,track,conf)


def export(folder,output_parent=None):
    folder=Path(folder).expanduser().resolve()
    encounter_review._metadata(folder)
    rig,count=framing_export._check_archive(folder)
    state=Fragments()
    seen=0
    source=cv.VideoCapture(str(folder/"capture.avi"))
    destination=None
    try:
        if not source.isOpened():
            raise ValueError("Could not decode the original recording.")
        with tempfile.NamedTemporaryFile(mode="w",encoding="utf-8",newline="",prefix="flock_",
                                         suffix=".csv",dir=output_parent or folder,delete=False) as out:
            destination=Path(out.name)
            writer=csv.writer(out)
            writer.writerow(("frame","elapsed_s","count","segment","source_track","fragment",
                             "decision","centre_x_px","centre_y_px","detection_score"))
            for i,t,segment,rows in _frames(folder):
                ok,bgr=source.read()
                if not ok:
                    raise ValueError("Video ends before the detection log.")
                seen+=1
                if len(rows)<2:
                    continue
                left,_=rig.split(bgr)
                items=[_item(row,left,len(rows)<=LIMIT) for row in rows]
                for item,(number,decision) in zip(items,state.observe(i,t,items),strict=True):
                    writer.writerow((i,t,len(rows),segment,item.original,number,decision,
                                     *item.centre,item.confidence))
            if seen!=count or source.read()[0]:
                raise ValueError("Video, frame log and manifest disagree.")
        return destination
    except BaseException:
        if destination:
            destination.unlink(missing_ok=True)
        raise
    finally:
        source.release()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",nargs="?",type=Path)
    args=parser.parse_args()
    if args.session:
        print(export(args.session))
        return
    from tkinter import Tk, filedialog, messagebox, ttk
    from concurrent.futures import ThreadPoolExecutor
    root=Tk()
    root.withdraw()
    try:
        folder=filedialog.askdirectory(title="Choose a completed 5.0 survey_camera_… folder")
        if not folder:
            return
        root.title("Raptor Bench · Flock review")
        ttk.Label(root,text="Reviewing groups in the recording…",padding=22).pack()
        root.protocol("WM_DELETE_WINDOW",lambda:None)
        root.deiconify()
        with ThreadPoolExecutor(max_workers=1) as pool:
            result=pool.submit(export,folder)
            def done():
                if result.done():
                    root.quit()
                else:
                    root.after(100,done)
            root.after(100,done)
            root.mainloop()
            destination=result.result()
        messagebox.showinfo("Offline review",f"Saved group observations in\n{destination}")
    except Exception as exc:
        messagebox.showerror("Could not review the group",str(exc))
    finally:
        root.destroy()


if __name__=="__main__":
    main()
