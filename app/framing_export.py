"""Export a smooth digital close-up from a completed integrated survey.

Run without arguments for the desktop tool or supply a survey_camera_* folder.
No original file is modified. No camera, aircraft or gimbal commands are sent.
"""
from __future__ import annotations

import argparse
from collections import deque
import csv
from hashlib import sha256
from itertools import zip_longest
import json
import math
from pathlib import Path
import shutil
import tempfile

if __package__:
    from .calibrate_pair import load_rig
else:
    from calibrate_pair import load_rig


class Framer:
    """Smooth frame centres within the bounds that still include the whole bird."""
    def __init__(self,width,height,zoom=2.):
        if not 1. <= zoom <= 4. or min(width,height) < 16:
            raise ValueError("Check the eye dimensions and choose zoom between 1 and 4.")
        self.width, self.height, self.zoom = width,height,zoom
        self.previous = None

    def crop(self,t,box=None,key=None):
        w,h = self.width,self.height
        if box is None:
            self.previous = None
            return 0,0,w,h
        x1,y1,x2,y2 = box
        if not (0 <= x1 < x2 <= w and 0 <= y1 < y2 <= h):
            raise ValueError("Box is outside the left image.")
        # Leave space for wing tips. Zoom out immediately for large birds.
        scale = min(1.,max(1./self.zoom,1.30*(x2-x1)/w,1.30*(y2-y1)/h))
        cx,cy = (x1+x2)/2,(y1+y2)/2
        if self.previous is not None:
            stamp,prior,px,py,old = self.previous
            dt = t-stamp
            if key == prior and 0 < dt <= .35:
                memory = math.exp(-dt/.18)
                cx += memory*(px-cx)
                cy += memory*(py-cy)
                scale += memory*max(0.,old-scale)
        cw,ch = math.ceil(w*scale),math.ceil(h*scale)
        x = max(0,x2-cw,min(w-cw,x1,round(cx-cw/2)))
        y = max(0,y2-ch,min(h-ch,y1,round(cy-ch/2)))
        self.previous = (t,key,x+cw/2,y+ch/2,scale)
        return x,y,cw,ch


def _check_archive(folder):
    with (folder/"manifest.json").open(encoding="utf-8") as file:
        info = json.load(file)
    if not isinstance(info,dict) or info.get("format") != "RaptorBench/bird-stream-v1":
        raise ValueError("Choose an integrated survey camera session.")
    calibration = folder/"stereo.json"
    if (calibration.stat().st_size > 128000 or
            sha256(calibration.read_bytes()).hexdigest() != info.get("calibration_sha256")):
        raise ValueError("This stereo calibration does not match the recorded session.")
    count = info.get("processed_frames")
    if type(count) is not int or count < 1:
        raise ValueError("No processed frames.")
    return load_rig(calibration),count


def _records(folder):
    with (folder/"timestamps.csv").open(newline="",encoding="utf-8") as timestamps, \
         (folder/"observations.csv").open(newline="",encoding="utf-8") as observations, \
         (folder/"association.csv").open(newline="",encoding="utf-8") as associations:
        last_stamp = last_time = -math.inf
        rows = (csv.DictReader(f) for f in (timestamps,observations,associations))
        for i,(stamp,obs,evidence) in enumerate(zip_longest(*rows)):
            if any(row is None or row.get("frame") != str(i) for row in (stamp,obs,evidence)):
                raise ValueError("Missing or out-of-order frame in the recording logs.")
            t,clock = float(stamp["time_s"]),float(stamp["capture_s"])
            if not (math.isfinite(t) and math.isfinite(clock) and t >= 0 and
                    last_time < t == float(obs["elapsed_s"]) and
                    last_stamp < clock == float(evidence["capture_s"]) and
                    obs["segment"] == evidence["segment"] and obs["track_id"] == evidence["track_id"]):
                raise ValueError("Camera log time or track mismatch.")
            last_time,last_stamp = t,clock
            key = box = None
            if evidence["state"] == "tracking" and evidence["encounter"]:
                if (obs["state"] != "tracking" or obs["count"] != "1" or
                        evidence["decision"] not in ("new","continuous","matched")):
                    raise ValueError("Contradictory image match logs.")
                key = (int(evidence["encounter"]),int(evidence["generation"]))
                box = tuple(int(obs[k]) for k in ("x1","y1","x2","y2"))
            yield i,t,clock,key,box


def _ease(records,seconds=.5):
    """Look ahead only within the same measured encounter.

    Start and finish wide, including before evidence disappears. Never
    extrapolate a position into an unobserved frame or across an ID change.
    """
    queue=deque()
    start=last=None
    def weight(row):
        x=max(0.,min(1.,(row[1]-start)/seconds,(last-row[1])/seconds))
        return x*x*(3-2*x)
    for row in records:
        _,t,_,key,_=row
        if queue and (key!=queue[-1][3] or t-last>.35):
            while queue:
                old=queue.popleft()
                yield old,weight(old)
        if key is None:
            yield row,0.
            continue
        if not queue:
            start=t
        last=t
        queue.append(row)
        while t-queue[0][1]>=seconds:
            old=queue.popleft()
            yield old,weight(old)
    while queue:
        old=queue.popleft()
        yield old,weight(old)


def _wide(rect,width,height,fraction):
    """Expand toward the full frame. Round outwards to keep the full box."""
    x,y,w,h=rect
    l=math.floor(x*fraction)
    t=math.floor(y*fraction)
    r=width-math.floor((width-x-w)*fraction)
    b=height-math.floor((height-y-h)*fraction)
    return l,t,r-l,b-t


def _render(folder,destination,rig,count,zoom,ease):
    import cv2 as cv
    framer = Framer(rig.width,rig.height,zoom)
    size = rig.width//2*2,rig.height//2*2
    path = destination/"framed.avi"
    if not (folder/"capture.avi").is_file():
        raise ValueError("Missing raw side-by-side video.")
    source = cv.VideoCapture(str(folder/"capture.avi"))
    writer = None
    written = 0
    try:
        fps = source.get(cv.CAP_PROP_FPS)
        if not source.isOpened() or not 0 < fps <= 1000:
            raise ValueError("Cannot decode the recorded video or its frame rate.")
        writer = cv.VideoWriter(str(path),cv.VideoWriter_fourcc(*"MJPG"),fps,size)
        if not writer.isOpened():
            raise ValueError("Could not start the MJPEG writer.")
        with (destination/"framing.csv").open("x",encoding="utf-8",newline="") as out:
            log = csv.writer(out)
            log.writerow(("frame","elapsed_s","capture_s","encounter","generation",
                          "left_px","top_px","width_px","height_px"))
            frames=_records(folder)
            for (i,t,clock,key,box),amount in (_ease(frames) if ease else ((r,1.) for r in frames)):
                ok,bgr = source.read()
                if not ok:
                    raise ValueError("Video ends before the recording logs.")
                left,_ = rig.split(bgr)
                x,y,w,h = _wide(framer.crop(t,box,key),rig.width,rig.height,amount)
                crop = left[y:y+h,x:x+w]
                writer.write(cv.resize(crop,size,interpolation=cv.INTER_LINEAR))
                log.writerow((i,t,clock,*(key or (None,None)),x,y,w,h))
                written += 1
        if written != count or source.read()[0]:
            raise ValueError("Frame totals differ between the source, logs and manifest.")
    finally:
        source.release()
        if writer is not None:
            writer.release()

    # Some codec/disk errors silently truncate a file. Verify decoded frames.
    check = cv.VideoCapture(str(path))
    try:
        for _ in range(count):
            ok,image = check.read()
            if not ok or image.shape[:2] != size[::-1]:
                raise ValueError("Incomplete export. Check codec and free disk space.")
    finally:
        check.release()


def export(folder, zoom=2., output_parent=None, *, ease=False):
    """Make a unique review folder with a derivative video and coordinate map."""
    folder = Path(folder).expanduser().resolve()
    rig,count = _check_archive(folder)
    destination = Path(tempfile.mkdtemp(prefix="review_",dir=output_parent or folder))
    try:
        _render(folder,destination,rig,count,zoom,ease)
    except BaseException:
        shutil.rmtree(destination,ignore_errors=True)
        raise
    return destination


def desktop():
    from tkinter import Tk, filedialog, messagebox, ttk
    from concurrent.futures import ThreadPoolExecutor
    root = Tk()
    root.withdraw()
    try:
        folder = filedialog.askdirectory(title="Choose a completed survey_camera_… folder")
        if not folder:
            return
        ease=messagebox.askyesno("Digital framing","Ease the zoom in and out around each sighting?\n\n"
            "The view widens before a gap or change of identity. Very short sightings stay wide.",parent=root)
        root.title("Raptor Bench · Digital framing")
        ttk.Label(root,text="Exporting the close-up and checking each frame…",padding=22).pack()
        root.protocol("WM_DELETE_WINDOW",lambda:None)
        root.deiconify()
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(export,folder,ease=ease)

            def done():
                if result.done():
                    root.quit()
                else:
                    root.after(100,done)

            root.after(100,done)
            root.mainloop()
            destination = result.result()
        messagebox.showinfo("Digital framing",f"Saved framed.avi and framing.csv in\n{destination}")
    except Exception as exc:
        messagebox.showerror("Could not export",str(exc))
    finally:
        root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",nargs="?",help="Integrated survey camera session directory")
    parser.add_argument("--zoom",type=float,default=2.,help="Maximum digital zoom, 1 to 4")
    parser.add_argument("--ease",action="store_true",help="Gradually widen at the start and end of each sighting")
    parser.add_argument("--output-parent",type=Path,help="Existing parent folder for a new review")
    args = parser.parse_args()
    if args.session is None:
        desktop()
    else:
        try:
            print(export(args.session,args.zoom,args.output_parent,ease=args.ease))
        except Exception as exc:
            parser.error(str(exc))


if __name__ == "__main__":
    main()
