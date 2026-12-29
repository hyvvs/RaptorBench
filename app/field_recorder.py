"""Continuous camera-only recorder for a selected detector label.

Desktop: python field_recorder.py
Headless: python field_recorder.py --setup camera.json --output existing_folder --trust-models
Optional: --duration-s 120 --warning-m 5

The operator starts a session explicitly. Lost or ambiguous tracks always end
the sighting. The next frame starts a new search, never a continuation of an
individual identity. No flight interface, telemetry receiver or camera motion.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from queue import Empty, Queue
import signal
import sys
import threading
import time
from uuid import uuid4

if __package__:
    from . import station
    from .scene_watch import SceneWatch
else:
    import station
    from scene_watch import SceneWatch


COLUMNS = ("segment", "track_id", "detector_label", "first_frame", "last_frame",
           "start_s", "end_s", "span_s", "tracked_frames", "ranged_frames",
           "min_estimate_m", "max_estimate_m", "end_reason")


def _positive(value, field):
    if value is None:
        return None
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{field} must be a positive number or blank.")
    return float(value)


def validate(cfg, parent, duration_s=None, warning_m=None):
    if type(cfg.source) is not int or cfg.source < 0:
        raise ValueError("Use a live camera setup saved in the camera station.")
    if not cfg.detector or not cfg.selection:
        raise ValueError("Choose a detector and a bird in the camera station and save the setup.")
    if warning_m is not None and not cfg.calibration:
        raise ValueError("A forward warning needs stereo calibration. Leave it blank for a single camera.")
    _positive(duration_s, "Duration")
    _positive(warning_m, "Forward warning")
    if not str(parent).strip() or not Path(parent).expanduser().is_dir():
        raise ValueError("Choose an existing results folder.")


class Sightings:
    """Summarize one active uninterrupted track at a time, with bounded memory."""

    def __init__(self, path):
        self.path = path
        self.stream = self.active = None
        self.frames = self.detected = self.ranged = self.count = 0
        self.elapsed = None

    def _open(self):
        if self.stream is None:
            self.stream = self.path.open("x", encoding="utf-8", newline="")
            self.writer = csv.DictWriter(self.stream, fieldnames=COLUMNS)
            self.writer.writeheader()
            self.stream.flush()

    def _end(self, reason):
        if self.active is None:
            return
        current, self.active = self.active, None
        current["span_s"] = current["end_s"] - current["start_s"]
        current["end_reason"] = reason
        self.writer.writerow(current)
        self.stream.flush()

    def observe(self, row):
        self._open()
        self.frames += 1
        self.elapsed = row["elapsed_s"]
        if row["state"] != "tracking":
            self._end(row["state"])
            return
        key = row["segment"], row["track_id"]
        if self.active and key != (self.active["segment"], self.active["track_id"]):
            self._end("track_break")
        if self.active is None:
            self.count += 1
            self.active = dict(segment=key[0], track_id=key[1], detector_label=row["detector_label"],
                               first_frame=row["frame"], start_s=self.elapsed, tracked_frames=0,
                               ranged_frames=0, min_estimate_m=None, max_estimate_m=None)
        a = self.active
        self.detected += 1
        a.update(last_frame=row["frame"], end_s=self.elapsed, tracked_frames=a["tracked_frames"]+1)
        distance = row["range_m"]
        if distance is not None and math.isfinite(distance) and distance > 0:
            a["ranged_frames"] += 1
            self.ranged += 1
            a["min_estimate_m"] = min(distance, a["min_estimate_m"] or distance)
            a["max_estimate_m"] = max(distance, a["max_estimate_m"] or distance)

    def close(self, reason):
        try:
            self._open()
            self._end(reason)
        finally:
            if self.stream is not None:
                self.stream.close()


def record(cfg, parent, *, trusted=False, duration_s=None, warning_m=None, stop=None, show=None):
    """Record to a new session directory. Caller must trust setup and all .pt files."""
    if trusted is not True:
        raise ValueError("Confirm that you trust the saved setup and all selected local model files.")
    validate(cfg, parent, duration_s, warning_m)
    stop = stop if stop is not None else threading.Event()
    if stop.is_set():
        raise InterruptedError("Cancelled before recording started.")
    reset = threading.Event()
    scene = SceneWatch(warning_m) if warning_m is not None else None
    started = datetime.now(timezone.utc)
    folder = Path(parent).expanduser().resolve() / (
        started.strftime("field_%Y%m%d_%H%M%SZ_") + uuid4().hex[:8])
    if folder.exists():
        raise FileExistsError("Session folder already exists. Try again.")
    index = Sightings(folder / "sightings.csv")
    reason = "error"

    def publish(bgr, row):
        nonlocal reason
        index.observe(row)
        if row["state"] in ("lost", "ambiguous"):
            reset.set()
        if duration_s is not None and row["elapsed_s"] >= duration_s:
            reason = "duration"
            stop.set()
        if show is not None:
            show(bgr, row, index.count, scene.snapshot(time.monotonic()) if scene else None)

    try:
        # Capture creates this directory exclusively after camera and model initialization.
        station.process_stream(replace(cfg, output=folder), stop, reset, publish, scene=scene)
        if not index.frames:
            raise InterruptedError("No processed frames. Check the output folder for partial files.")
        if reason != "duration":
            reason = "stopped" if stop.is_set() else "stream_ended"
    except BaseException:
        reason = "error"
        raise
    finally:
        if folder.is_dir():
            index.close(reason)
            info = dict(format="RaptorBench/field-v1", end_reason=reason,
                        started_utc=started.isoformat(), ended_utc=datetime.now(timezone.utc).isoformat(),
                        elapsed_s=index.elapsed, duration_requested_s=duration_s, camera=cfg.source,
                        detector=cfg.detector.name, detector_sha256=cfg.selection.digest,
                        class_id=cfg.selection.class_id, label=cfg.selection.label,
                        classifier=cfg.classifier.name if cfg.classifier else None,
                        calibration=cfg.calibration.name if cfg.calibration else None,
                        desired_m=cfg.desired, minimum_m=cfg.minimum,
                        warning_m=warning_m, processed_frames=index.frames, tracked_frames=index.detected,
                        ranged_frames=index.ranged, sightings=index.count,
                        note="Sightings are distinct image tracks. An individual may appear more than once. "
                             "Use timestamps.csv for actual frame times. End reason error indicates partial data.")
            with (folder / "manifest.json").open("x", encoding="utf-8") as output:
                json.dump(info, output, ensure_ascii=False, indent=2, allow_nan=False)
    return folder, info


def desktop():
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
    from PIL import ImageTk

    root = tk.Tk()
    root.title("Raptor Bench   /   Field recorder")
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".", background="#f3f6f2", foreground="#17363c")
    style.configure("TButton", padding=(9, 7))
    style.configure("Main.TButton", background="#03695d", foreground="white")
    style.map("Main.TButton", background=[("disabled", "#758886"), ("active", "#00564b")])
    top = tk.Frame(root, bg="#17363c", padx=16, pady=12)
    top.pack(fill="x")
    tk.Label(top, text="Field recorder", bg="#17363c", fg="white",
             font=("TkDefaultFont", 15, "bold")).pack(side="left")
    tk.Label(top, text="CAMERA ONLY", bg="#17363c", fg="#bde3d5").pack(side="right")
    body = ttk.Frame(root, padding=16)
    body.pack(fill="both", expand=True)
    body.columnconfigure(1, weight=1)
    body.rowconfigure(4, weight=1)
    preview = tk.Canvas(body, width=650, height=265, bg="#17363c", highlightthickness=0)
    preview.grid(row=4, column=0, columnspan=2, sticky="nsew", pady=9)
    setup, dest = tk.StringVar(), tk.StringVar()
    label = tk.StringVar(value="Save a camera setup with a bird label in Camera + PX4 USB. Close the camera station first.")
    status = tk.StringVar(value="Each track is recorded as a separate sighting. After loss the camera searches again.")
    alert = tk.StringVar()
    locked = []
    worker = None
    closing = False
    latest = None
    stop, pictures, results = threading.Event(), Queue(1), Queue()

    def browse(is_setup):
        if not is_setup:
            name = filedialog.askdirectory(title="Save each session in a new subfolder")
            if name:
                dest.set(name)
            return
        path = filedialog.askopenfilename(filetypes=[("Saved camera setup", "*.json")])
        if path:
            try:
                cfg = station.read_profile(path)
                if not cfg.selection:
                    raise ValueError("Save the camera setup with a detector and selected bird.")
                setup.set(path)
                label.set(f"Camera {cfg.source}   •   {cfg.selection.label}   •   {cfg.detector.name}")
            except Exception as exc:
                setup.set("")
                label.set("No valid setup selected.")
                messagebox.showwarning("Check camera setup", str(exc), parent=root)

    for i, (text, var) in enumerate((("Camera setup…", setup), ("Results folder…", dest))):
        button = ttk.Button(body, text=text, command=lambda idx=i: browse(idx == 0))
        button.grid(row=i, column=0, sticky="ew", pady=3)
        locked.append(button)
        ttk.Entry(body, textvariable=var, state="readonly").grid(row=i,column=1,sticky="ew",padx=(8,0))
    ttk.Label(body, textvariable=label, wraplength=620).grid(row=2,column=0,columnspan=2,sticky="w",pady=6)
    line = ttk.Frame(body)
    line.grid(row=3,column=0,columnspan=2, sticky="ew")
    duration, warning = tk.StringVar(), tk.StringVar()
    for caption,var in (("Duration (s, optional)",duration), ("Forward warning (m, stereo only)",warning)):
        ttk.Label(line,text=caption).pack(side="left")
        box=ttk.Entry(line,textvariable=var,width=9)
        box.pack(side="left",padx=(5,15))
        locked.append(box)
    ttk.Label(body,textvariable=status,wraplength=635).grid(row=5,column=0,columnspan=2,sticky="w")
    ttk.Label(body,textvariable=alert,wraplength=635,foreground="#892a09").grid(row=6,column=0,columnspan=2,sticky="w")
    actions=ttk.Frame(body)
    actions.grid(row=7,column=0,columnspan=2,sticky="ew",pady=(10,0))

    def capture(cfg, folder, seconds, distance):
        def show(bgr, row, count, scene):
            if pictures.empty():
                pictures.put_nowait((station.preview(bgr,row),row,count,scene,time.monotonic()))
        try:
            out, info = record(cfg, folder, trusted=True, duration_s=seconds, warning_m=distance,
                               stop=stop, show=show)
            results.put(f"Saved {info['sightings']} sightings and {info['processed_frames']} frames in {out}")
        except (Exception, SystemExit) as exc:
            results.put(f"Recording ended. {exc}")

    def begin():
        nonlocal worker, latest
        try:
            def optional(v):
                raw = v.get().strip().replace(",",".")
                return float(raw) if raw else None
            if not setup.get():
                raise ValueError("Choose a camera setup.")
            cfg=station.read_profile(setup.get())
            seconds,distance=optional(duration),optional(warning)
            folder=dest.get()
            validate(cfg,folder,seconds,distance)
            if not messagebox.askyesno("Trust local models and start recording?",
                    f"Camera {cfg.source}   •   {cfg.selection.label}\nDetector   {cfg.detector}\n"
                    f"Classifier   {cfg.classifier or 'Off'}\n\n"
                    "Model files can execute code. Only proceed if you trust these files. "
                    "This saves continuous unedited video and logs until you stop or the duration is reached.",
                    parent=root):
                return
        except Exception as exc:
            messagebox.showwarning("Check settings",str(exc),parent=root)
            return
        for widget in locked:
            widget.configure(state="disabled")
        stop.clear()
        latest=None
        end.configure(state="normal")
        label.set(f"Camera {cfg.source}   •   {cfg.selection.label}   •   {cfg.detector.name}")
        status.set("Opening the local camera and model…")
        worker=threading.Thread(target=capture,args=(cfg, folder, seconds, distance))
        worker.start()

    def finish():
        stop.set()
        end.configure(state="disabled")
        status.set("Closing the camera and saving logs…")

    def close():
        nonlocal closing
        if worker is None:
            root.destroy()
        else:
            closing=True
            finish()

    def poll():
        nonlocal worker, latest
        if worker is not None:
            try:
                picture,row,n,scene,latest=pictures.get_nowait()
                if not stop.is_set():
                    picture.thumbnail((max(preview.winfo_width(),1), max(preview.winfo_height(),1)))
                    preview.pic=ImageTk.PhotoImage(picture)
                    preview.delete("all")
                    preview.create_image(preview.winfo_width()//2, preview.winfo_height()//2, image=preview.pic)
                    distance=f"est. {row['range_m']:.1f} m" if row['range_m'] is not None else "range unknown"
                    status.set(f"{row['elapsed_s']:.1f} s   •   {row['state']}   •   {distance}   •   {n} sightings   •   {row['frame']+1} frames")
                    alert.set(scene.message if scene else "")
            except Empty:
                pass
            if not stop.is_set() and latest is not None and time.monotonic()-latest > SceneWatch.max_age:
                alert.set("Preview delayed. The last measurement may be stale.")
            if not worker.is_alive() and pictures.empty():
                worker.join()
                worker=None
                end.configure(state="disabled")
                preview.delete("all")
                alert.set("")
                status.set(results.get_nowait())
                if closing:
                    root.destroy()
                    return
                for widget in locked:
                    widget.configure(state="normal")
        root.after(100,poll)

    start=ttk.Button(actions,text="Start recording",command=begin,style="Main.TButton")
    start.pack(side="left")
    locked.append(start)
    end=ttk.Button(actions,text="Stop and save",command=finish,state="disabled")
    end.pack(side="left",padx=8)
    root.protocol("WM_DELETE_WINDOW",close)
    poll()
    root.mainloop()


def main(argv=None):
    args=sys.argv[1:] if argv is None else argv
    if not args:
        desktop()
        return 0
    parser=argparse.ArgumentParser(description="Record from a trusted local camera setup. No aircraft connection.")
    parser.add_argument("--setup",type=Path,required=True,help="Camera setup JSON saved in the camera station")
    parser.add_argument("--output",type=Path,required=True,help="Existing parent folder for a new field session")
    parser.add_argument("--trust-models",action="store_true",required=True,
                        help="I trust the setup and the detector and classifier files it references")
    parser.add_argument("--duration-s",type=float,help="Stop on the first frame at or after this elapsed time")
    parser.add_argument("--warning-m",type=float,help="Optional forward stereo warning in metres")
    opts=parser.parse_args(args)
    stop=threading.Event()
    previous={}
    try:
        cfg=station.read_profile(opts.setup)
        for sig in (signal.SIGINT,signal.SIGTERM):
            previous[sig]=signal.signal(sig,lambda *_:stop.set())
        out,info=record(cfg,opts.output,trusted=opts.trust_models,duration_s=opts.duration_s,
                        warning_m=opts.warning_m,stop=stop)
        print(f"Saved {info['sightings']} sightings to {out}")
        return 0
    except Exception as exc:
        print(f"Recording ended. {exc}",file=sys.stderr)
        return 1
    finally:
        for sig,handler in previous.items():
            signal.signal(sig,handler)


if __name__=="__main__":
    raise SystemExit(main())
