"""Local camera station. Optional read-only USB input from PX4. No aircraft commands."""
from __future__ import annotations

import csv
from collections import deque
from dataclasses import dataclass, replace
from datetime import datetime
import math
import json
from pathlib import Path
from queue import Queue, Empty, Full
import threading
import time
from typing import Callable

if __package__:
    from . import px4_monitor
    from .capture_device import Capture
    from .model_catalog import Selection
    from .perception import Analyzer
else:
    import px4_monitor
    from capture_device import Capture
    from model_catalog import Selection
    from perception import Analyzer

FIELDS = ("frame", "elapsed_s", "segment", "state", "track_id", "count", "detection_score",
          "x1", "y1", "x2", "y2", "species_suggestion", "species_score", "image_direction",
          "vx_px_s", "vy_px_s", "range_m", "near_m", "far_m", "disparity_px", "stereo_matches",
          "stereo_score", "user_minimum_m", "distance_check", "processing_ms",
          "range_trend", "relative_range_rate_mps", "verified_species", "behaviour_notes",
          "detector_model", "detector_sha256", "detector_class_id", "detector_label",
          "desired_m", "gap_minus_goal_m", *px4_monitor.FIELDS)
DETECTION_FIELDS = ("frame", "elapsed_s", "segment", "track_id", "count", "detection_score",
                    "x1", "y1", "x2", "y2", "detector_class_id", "detector_label")


@dataclass(frozen=True)
class Settings:
    source: int | Path
    detector: Path | None = None
    classifier: Path | None = None
    calibration: Path | None = None
    minimum: float | None = None
    output: Path | None = None
    selection: Selection | None = None
    desired: float | None = None

    def __post_init__(self):
        if self.selection is not None:
            if self.detector is None or self.detector.expanduser().resolve() != self.selection.path:
                raise ValueError("The chosen bird belongs to a different model. Select the model and bird again.")
        if self.classifier and not self.detector:
            raise ValueError("A species model also needs a bird detector.")
        if self.minimum is not None and (not math.isfinite(self.minimum) or self.minimum <= 0):
            raise ValueError("Choose a positive minimum in metres, or leave it blank.")
        if self.desired is not None:
            if not math.isfinite(self.desired) or self.desired <= 0:
                raise ValueError("Use a positive desired distance or leave it blank.")
            if self.minimum is not None and self.minimum >= self.desired:
                raise ValueError("The desired distance must be larger than your minimum.")


def save_profile(path, settings):
    """Keep local camera settings only. Recording and video are not included."""
    if type(settings.source) is not int or settings.source < 0:
        raise ValueError("Select a camera index before saving a camera setup.")
    info = {"camera": settings.source, "minimum_m": settings.minimum}
    if settings.desired is not None:
        info["desired_m"] = settings.desired
    if settings.selection is not None:
        info["selection"] = settings.selection.to_dict()
    for key in ("detector", "classifier", "calibration"):
        value = getattr(settings, key)
        info[key] = str(value.expanduser().resolve()) if value else ""
    with Path(path).open("x", encoding="utf-8") as file:
        json.dump(info, file, indent=2, allow_nan=False)


def read_profile(path):
    path = Path(path)
    if path.stat().st_size > 32768:
        raise ValueError("Unexpected setup file size.")
    data = json.loads(path.read_text(encoding="utf-8"))
    models = ("detector", "classifier", "calibration")
    if (not isinstance(data, dict) or set(data) - {"selection", "desired_m"} != {"camera", "minimum_m", *models}
            or type(data["camera"]) is not int or data["camera"] < 0
            or type(data.get("desired_m")) not in (int, float, type(None))
            or type(data["minimum_m"]) not in (int, float, type(None))
            or any(not isinstance(data[k], str) for k in models)):
        raise ValueError("Invalid camera setup file.")
    selection = Selection.from_dict(data["selection"]) if "selection" in data else None
    return Settings(data["camera"], minimum=data["minimum_m"], selection=selection, desired=data.get("desired_m"),
                    **{k:Path(data[k]) if data[k] else None for k in models})


def status(observation, estimate, minimum):
    if observation.state in ("lost", "ambiguous"):
        return "Review identity"
    if estimate is None:
        return "Range unknown"
    if minimum is None:
        return "No minimum set"
    if estimate.near_m <= minimum:
        return "At or inside minimum"
    return "Above minimum estimate"


def safe_text(value):
    # Protect spreadsheet readers from formula-like model labels.
    if isinstance(value, str) and value.lstrip().startswith(("=", "+", "-", "@")):
        return "'" + value
    return value


def measurement(frame, segment, obs, depth, minimum, latency, *, detector_info=(None,)*4, desired=None, telemetry=None):
    box = obs.bbox or (None,)*4
    depth_values = (depth.range_m, depth.near_m, depth.far_m, depth.disparity_px,
                    depth.matches, depth.score) if depth else (None,)*6
    gap = (depth.range_m - desired if obs.state == "tracking" and depth is not None
           and desired is not None and math.isfinite(depth.range_m) and depth.range_m > 0 else None)
    row = (frame.index, frame.time_s, segment, obs.state, obs.track_id, obs.bird_count,
           obs.confidence, *box, safe_text(obs.species), obs.species_score, obs.direction,
           obs.vx_px_s, obs.vy_px_s, *depth_values, minimum, status(obs, depth, minimum),
           latency, "Unknown", None, "", "", *detector_info, desired, gap)
    values = telemetry if telemetry is not None else px4_monitor.empty("off")
    row += tuple(values[k] for k in px4_monitor.FIELDS)
    return dict(zip(FIELDS, row, strict=True))


class RangeHistory:
    """Compare two intervals on the current identity only. Range rate is relative."""
    def __init__(self):
        self.items = deque(maxlen=256)
        self.identity = None

    def apply(self, row):
        t = row["elapsed_s"]
        identity = (row["track_id"], row["segment"])
        if (row["state"] != "tracking" or row["range_m"] is None
                or self.identity != identity
                or (self.items and not 0 < t - self.items[-1][0] <= 0.6)):
            self.items.clear()
        if row["state"] != "tracking" or row["range_m"] is None:
            return
        self.identity = identity
        while self.items and t - self.items[0][0] > 1.5:
            self.items.popleft()
        self.items.append((t,row["range_m"],row["near_m"],row["far_m"]))
        t0, first, near, far = self.items[0]
        if len(self.items) < 3 or t - t0 < 0.5:
            return
        if row["far_m"] < near:
            row["range_trend"] = "Closing"
        elif row["near_m"] > far:
            row["range_trend"] = "Opening"
        else:
            row["range_trend"] = "Inconclusive"
            return
        row["relative_range_rate_mps"] = (row["range_m"] - first) / (t - t0)


@dataclass(frozen=True)
class PixelReceiver:
    """Opt into a synchronous, borrowed rectified view with the live sample."""
    callback: Callable

    def __call__(self, capture_s, width, height, row, left=None):
        self.callback(capture_s, width, height, row, left)


def process_stream(options, stop, reset, publish, receiver=None, *, live_sample=None, scene=None):
    """Run on a worker. Archive every processed frame, display only the latest."""
    if stop.is_set():
        return 0
    rig = None
    if options.calibration:
        if __package__:
            from .calibrate_pair import load_rig
        else:
            from calibrate_pair import load_rig
        rig = load_rig(options.calibration)
    check_scene = None
    if scene is not None:
        if not rig or type(options.source) is not int:
            raise ValueError("Survey observation requires a live calibrated stereo pair.")
        if __package__:
            from .scene_warning import SceneWarning
        else:
            from scene_warning import SceneWarning
        check_scene = SceneWarning(rig, scene.limit_m)
    vision = Analyzer(detector=options.detector, classifier=options.classifier, selection=options.selection)
    detector_info = (
        safe_text(options.detector.name) if options.detector else None,
        options.selection.digest if options.selection else None,
        vision.class_id, safe_text(vision.label),
    )
    request = dict(width=2*rig.width, height=rig.height) if rig else {}
    history = RangeHistory()
    segment = 1
    log = scene_log = detections_log = None
    count = 0
    if stop.is_set():
        return 0
    with Capture(source=options.source, record_dir=options.output, **request) as cam:
        try:
            if options.output:
                log = (options.output / "observations.csv").open("x", encoding="utf-8", newline="")
                writer = csv.DictWriter(log, fieldnames=FIELDS)
                writer.writeheader()
                if options.detector:
                    detections_log = (options.output / "detections.csv").open("x", encoding="utf-8", newline="")
                    detections = csv.writer(detections_log)
                    detections.writerow(DETECTION_FIELDS)
                if check_scene is not None:
                    scene_log = (options.output / "forward.csv").open("x", encoding="utf-8", newline="")
                    forward_rows = csv.writer(scene_log)
                    forward_rows.writerow(("frame","elapsed_s","warning_m","state","nearest_depth_bound_m",
                                           "scene_delay_ms","message"))
            while not stop.is_set():
                frame = cam.read()
                if frame is None:
                    break
                # Snapshot before inference. No current USB data may be attached to a clip.
                telemetry = px4_monitor.empty("off" if cam.is_live else "recorded_clip")
                if cam.is_live and receiver is not None:
                    telemetry = receiver.snapshot(frame.capture_s)
                if reset.is_set():
                    reset.clear()
                    vision.reset()
                    segment += 1
                left, right = rig.split(frame.bgr) if rig else (frame.bgr, None)
                if check_scene is not None:
                    if not cam.is_live:
                        raise ValueError("A clip cannot supply live scene observations.")
                    # Check the wider pair even while the selected track is missing.
                    # Run before detector inference. A slow detector causes stale status.
                    reading = check_scene.check(left, right)
                    seen = time.monotonic()
                    result = scene.update(frame.capture_s, reading, seen)
                    if scene_log:
                        forward_rows.writerow((frame.index,frame.time_s,scene.limit_m,result.state,
                                               result.nearest_m,round((seen-frame.capture_s)*1000,2),
                                               safe_text(result.message)))
                        if count % 20 == 0:
                            scene_log.flush()
                obs = vision.process(left, frame.time_s)
                if obs.state in ("lost","ambiguous") and not vision.detections:
                    # The review-only station can latch a stop for several
                    # frames. Its old count is not evidence in later frames.
                    obs = replace(obs,bird_count=0)
                depth = None
                if rig and obs.state == "tracking" and obs.bbox:
                    depth = rig.estimate(left, right, obs.bbox)
                elapsed_ms = round(1000*(time.monotonic() - frame.capture_s), 2)
                row = measurement(frame, segment, obs, depth, options.minimum, elapsed_ms,
                                  detector_info=detector_info, desired=options.desired,
                                  telemetry=telemetry)
                history.apply(row)
                if log:
                    writer.writerow(row)
                    if count % 20 == 0:
                        log.flush()
                try:
                    if cam.is_live and live_sample is not None:
                        args = frame.capture_s, left.shape[1], left.shape[0], row.copy()
                        if isinstance(live_sample, PixelReceiver):
                            live_sample(*args, left)
                        else:
                            live_sample(*args)
                finally:
                    # Preserve the last simultaneous boxes even if the
                    # measurement callback latched a minimum crossing.
                    if detections_log:
                        for bird in vision.detections:
                            detections.writerow((frame.index,frame.time_s,segment,bird.track,
                                                 len(vision.detections),bird.confidence,*bird.box,
                                                 *detector_info[-2:]))
                        if count % 20 == 0:
                            detections_log.flush()
                publish(left, row)
                count += 1
                if not cam.is_live:
                    stop.wait(max(0, 1/cam.fps - (time.monotonic()-frame.capture_s)))
        finally:
            if detections_log:
                detections_log.close()
            if scene_log:
                scene_log.close()
            if log:
                log.close()
    return count


def preview(bgr, row):
    from PIL import Image, ImageDraw
    # Keep a copy to avoid retaining the whole stereo pair in the UI queue.
    image = Image.fromarray(bgr[:, :, ::-1].copy())
    width, height = image.size
    image.thumbnail((1056, 660))
    if row["x1"] is not None:
        sx, sy = image.width/width, image.height/height
        bounds = [row["x1"]*sx, row["y1"]*sy, row["x2"]*sx, row["y2"]*sy]
        ImageDraw.Draw(image).rectangle(bounds, outline="#65ffd9", width=3)
    return image


def start_ui():
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
    from PIL import ImageTk
    if __package__:
        from .model_picker import ModelPicker
        from .controller_panel import ControllerPanel
    else:
        from model_picker import ModelPicker
        from controller_panel import ControllerPanel

    root = tk.Tk()
    root.title("Raptor Bench 4.5   /   Camera station")
    root.geometry("1060x760")
    root.minsize(900, 620)
    root.configure(background="#f3f6f2")
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".", font=("TkDefaultFont", 10), background="#f3f6f2", foreground="#17383b")
    style.configure("TButton", padding=(8, 5))
    style.configure("Main.TButton", font=("TkDefaultFont", 11, "bold"), background="#006a5f",
                    foreground="white", padding=(12, 8))
    style.map("Main.TButton", background=[("disabled", "#789791"), ("active", "#005049")])
    tk.Label(root,text="   Raptor Bench 4.5     /     Camera station           •           No flight commands",
             bg="#123439",fg="white",font=("TkDefaultFont", 13, "bold"),anchor="w",pady=10).pack(fill="x")
    panel = ControllerPanel(root)
    panel.frame.pack(fill="x")
    wrap = ttk.Frame(root, padding=(12,4))
    wrap.columnconfigure(1, weight=1)
    wrap.rowconfigure(0, weight=1)
    controls = ttk.Frame(wrap, width=290)
    controls.grid(row=0,column=0,sticky="nsew",padx=(0,16))
    right = ttk.Frame(wrap)
    right.grid(row=0,column=1,sticky="nsew")
    right.columnconfigure(0,weight=1)
    right.rowconfigure(0,weight=1)
    canvas = tk.Canvas(right,background="#122e33",highlightthickness=0,width=350,height=225)
    canvas.grid(row=0,column=0,sticky="nsew")
    statusbar = tk.StringVar(value="Select a camera or clip, then start. Stop USB monitoring before opening a recorded clip.")
    bottom = tk.Label(root,textvariable=statusbar,bg="#dceae3",fg="#173b39",
                      anchor="w",justify="left",wraplength=790,padx=15,pady=9)
    bottom.pack(side="bottom", fill="x")
    wrap.pack(fill="both", expand=True)
    values = {}
    scene = None
    scene_input = tk.StringVar()
    view_panel = ttk.Frame(right)
    view_panel.grid(row=2,column=0,sticky="ew",pady=3)
    ttk.Label(view_panel,text="Forward warning (m)").pack(side="left")
    alert_input = ttk.Entry(view_panel,textvariable=scene_input,width=8)
    alert_input.pack(side="left",padx=6)
    alert_status = tk.Label(view_panel,text="Optional stereo check",anchor="w",bg="#e7ece9",fg="#173b39",
                            wraplength=355,justify="left",padx=7,pady=4)
    alert_status.pack(side="left",fill="x",expand=True)
    dashboard = ttk.Frame(right)
    dashboard.grid(row=1,column=0,sticky="ew")
    dashboard.columnconfigure((0,1), weight=1, uniform="stats")
    for i, title in enumerate(("Tracking", "Classifier suggestion", "Image motion",
                              "Estimated range", "Distance check", "Separation trend")):
        cell = ttk.Frame(dashboard, padding=(4,6))
        cell.grid(row=i//2,column=i%2,sticky="w")
        values[title]=tk.StringVar(value="—")
        ttk.Label(cell,text=title,foreground="#546e70").pack(anchor="w")
        tk.Label(cell,textvariable=values[title],background="#f3f6f2",foreground="#113e39",
                 font=("TkDefaultFont", 11, "bold"),anchor="w",width=27,wraplength=220,justify="left").pack()
    ttk.Label(controls,text="Camera number (0, 1…) or clip",font=("TkDefaultFont",10,"bold")).pack(anchor="w")
    source = tk.StringVar(value="0")
    srcrow=ttk.Frame(controls)
    srcrow.pack(fill="x",pady=(4,8))
    sourcebox=ttk.Entry(srcrow,textvariable=source,width=15)
    sourcebox.pack(side="left",fill="x",expand=True)
    editable=[sourcebox]
    files={}
    def browse(variable,patterns):
        path=filedialog.askopenfilename(filetypes=patterns)
        if path:
            variable.set(path)
    clip=ttk.Button(srcrow,text="Open clip",command=lambda:browse(source,[("Video","*.mp4 *.avi *.mov *.mkv"),("All files","*")]))
    clip.pack(side="left",padx=(5,0))
    editable.append(clip)
    importing=False
    def model_busy(active):
        nonlocal importing
        importing=active
        busy(False)
        if active:
            statusbar.set("Reading the model’s labels…")
        elif closing:
            root.after_idle(root.destroy)
        else:
            statusbar.set("Choose a bird from the model. Edit labels lets you shorten the list.")
    picker=ModelPicker(controls, on_busy=model_busy, optional=True)
    picker.pack(fill="x",pady=(3,2))
    for title,key,pattern in (("Species classifier","classifier","*.pt"),
                              ("Stereo calibration","calibration","*.json")):
        ttk.Label(controls,text=title+"  ·  optional").pack(anchor="w",pady=(6,2))
        line=ttk.Frame(controls)
        line.pack(fill="x")
        # Never automatically trust or load an executable model from this folder.
        files[key]=tk.StringVar(value="")
        field=ttk.Entry(line,textvariable=files[key],width=19)
        field.pack(side="left",fill="x",expand=True)
        btn=ttk.Button(line,text="Browse",command=lambda k=key,p=pattern:browse(files[k],[("Local file",p)]))
        btn.pack(side="right",padx=(4,0))
        editable.extend([btn,field])
    distance_inputs=ttk.Frame(controls)
    distance_inputs.pack(fill="x",pady=(6,1))
    mintext, goaltext=tk.StringVar(), tk.StringVar()
    for col,(caption,var) in enumerate((("Desired (m)",goaltext), ("Minimum (m)",mintext))):
        distance_inputs.columnconfigure(col,weight=1)
        ttk.Label(distance_inputs,text=caption).grid(row=0,column=col,sticky="w")
        box=ttk.Entry(distance_inputs,textvariable=var,width=12)
        box.grid(row=1,column=col,sticky="ew",padx=(0,5))
        editable.append(box)
    ttk.Label(controls,text="Optional display only · no flight control",foreground="#546e70").pack(anchor="w")
    record=tk.BooleanVar(value=False)
    rec=ttk.Checkbutton(controls,text="Save video and CSV logs",variable=record)
    rec.pack(anchor="w",pady=(7,5))
    editable.extend([rec,alert_input])
    stop, reset = threading.Event(),threading.Event()
    previews, reports=Queue(1), Queue()
    thread=None
    latest=None
    closing=False
    def worker(opts, receiver):
        def send(bgr,row):
            item=(preview(bgr,row),row)
            try:
                previews.put_nowait(item)
            except Full:
                try:
                    previews.get_nowait()
                except Empty:
                    pass
                previews.put_nowait(item)
        try:
            n=process_stream(opts, stop, reset, send, receiver,scene=scene)
            msg=f"Finished. {n} frames processed."
            if opts.output and n: msg+=f" Files in {opts.output}"
            reports.put((True,msg))
        except Exception as exc:
            reports.put((False,str(exc) or type(exc).__name__))
    def busy(active):
        locked = active or importing or closing
        state = "disabled" if locked else "normal"
        picker.set_enabled(not locked)
        panel.set_locked(locked)
        setups.entryconfigure(0,state=state)
        setups.entryconfigure(1,state=state)
        setups.entryconfigure(3,state=state)
        for widget in editable+[start]:
            widget.configure(state=state)
        for widget in (end, new):
            widget.configure(state="normal" if active else "disabled")
    def read_selection():
        raw=source.get().strip()
        if not raw:
            raise ValueError("Enter a camera index or open a clip.")
        src=int(raw) if raw.isdecimal() else Path(raw)
        paths={k:Path(v.get().strip()) if v.get().strip() else None for k,v in files.items()}
        selected=picker.selection()
        try:
            desired=float(goaltext.get().replace(",", ".")) if goaltext.get().strip() else None
            minimum=float(mintext.get().replace(",", ".")) if mintext.get().strip() else None
        except ValueError:
            raise ValueError("Enter positive distances in metres or leave the fields blank.") from None
        return Settings(src, detector=selected.path if selected else None,
                        minimum=minimum, desired=desired, selection=selected, **paths)

    def save_setup():
        if thread is not None or importing:
            return
        try:
            chosen=read_selection()
            dest=filedialog.asksaveasfilename(title="Save a new camera setup", defaultextension=".json")
            if dest:
                save_profile(dest, chosen)
                statusbar.set("Setup saved locally. Keep this file private because it contains model paths.")
        except FileExistsError:
            messagebox.showwarning("Existing file","Choose a new setup filename.")
        except (OSError,ValueError,OverflowError) as exc:
            messagebox.showwarning("Cannot save setup",str(exc))

    def load_setup():
        if thread is not None or importing:
            return
        filename=filedialog.askopenfilename(title="Open a trusted camera setup",filetypes=[("Setup","*.json")])
        if not filename:
            return
        try:
            cfg=read_profile(filename)
            picker.restore(cfg.detector, cfg.selection)
            source.set(str(cfg.source))
            goaltext.set("" if cfg.desired is None else str(cfg.desired))
            mintext.set("" if cfg.minimum is None else str(cfg.minimum))
            for key,field in files.items():
                field.set(str(getattr(cfg,key) or ""))
            record.set(False)
            statusbar.set("Setup loaded. Check your model, bird and camera. Recording is off.")
        except (OSError,ValueError,OverflowError) as exc:
            messagebox.showwarning("Cannot read setup",str(exc))

    def calibration_tool():
        try:
            if __package__:
                from .calibrate_pair import main_window
            else:
                from calibrate_pair import main_window
            window=main_window(root)
            window.transient(root)
            window.grab_set()
            root.wait_window(window)
        except (ImportError, ValueError, OSError) as exc:
            messagebox.showwarning("Stereo setup",str(exc),parent=root)

    menu=tk.Menu(root)
    setups=tk.Menu(menu,tearoff=0)
    setups.add_command(label="Open trusted setup…",command=load_setup)
    setups.add_command(label="Save camera setup as…",command=save_setup)
    setups.add_separator()
    setups.add_command(label="Calibrate stereo pair…",command=calibration_tool)
    menu.add_cascade(label="Camera setup",menu=setups)
    root.configure(menu=menu)

    def begin():
        nonlocal thread,latest,scene
        if thread is not None or importing or closing: return
        try:
            options=read_selection()
            scene=None
            if scene_input.get().strip():
                if type(options.source) is not int or not options.calibration:
                    raise ValueError("Forward warning needs a calibrated live stereo camera. Leave it blank for clips.")
                if __package__:
                    from .scene_watch import SceneWatch
                else:
                    from scene_watch import SceneWatch
                try:
                    scene=SceneWatch(float(scene_input.get().strip().replace(",",".")))
                except ValueError:
                    raise ValueError("Enter a positive warning distance in metres or leave it blank.") from None
            folder=None
            if panel.receiver and type(options.source) is not int:
                raise ValueError("Disconnect PX4 before reviewing a saved clip. Live readings cannot be paired with old footage.")
            if record.get():
                parent=filedialog.askdirectory(title="Choose where to save this observation")
                if not parent:return
                folder=Path(parent)/datetime.now().strftime("observation_%Y%m%d_%H%M%S_%f")
            opts=replace(options,output=folder)
        except (ValueError,OSError) as exc:
            messagebox.showwarning("Check settings",str(exc));return
        for value in values.values():value.set("—")
        stop.clear()
        reset.clear()
        latest=None
        canvas.delete("all")
        busy(True)
        statusbar.set("Opening local input…")
        thread=threading.Thread(target=worker,args=(opts,),kwargs={"receiver":panel.receiver})
        thread.start()
    def finish():
        stop.set()
        statusbar.set("Stopping and closing the input…")
        end.configure(state="disabled")
        new.configure(state="disabled")
    def shutdown():
        nonlocal closing
        if importing:
            closing=True
            statusbar.set("Waiting for the model check to finish before closing…")
            return
        if thread is None:
            root.destroy();return
        closing=True
        finish()
    start=ttk.Button(controls,text="Start observation",style="Main.TButton",command=begin)
    start.pack(fill="x",pady=(5,8))
    row=ttk.Frame(controls)
    row.pack(fill="x")
    new=ttk.Button(row,text="New track",command=reset.set)
    new.pack(side="left",fill="x",expand=True)
    end=ttk.Button(row,text="Stop",command=finish)
    end.pack(side="right",fill="x",expand=True,padx=(7,0))
    ttk.Label(controls,text="Use only trusted model files.",
              wraplength=280,foreground="#556d6c").pack(anchor="w",pady=6)
    busy(False)
    def draw(_=None):
        w,h=canvas.winfo_width(),canvas.winfo_height()
        canvas.delete("all")
        if latest is None:
            canvas.create_text(w//2,h//2,text="Camera preview",fill="#a9c8bf",font=("TkDefaultFont",15))
            return
        im=latest.copy()
        im.thumbnail((max(1,w),max(1,h)))
        canvas.img=ImageTk.PhotoImage(im)
        canvas.create_image(w//2,h//2,image=canvas.img)
    canvas.bind("<Configure>",draw)
    def poll():
        nonlocal thread,latest
        if thread and scene is not None:
            result = scene.snapshot(time.monotonic())
            bg,fg = {"near":("#8c2f17","white"),"observed":("#e7ece9","#173b39")}.get(
                result.state,("#ffedc7","#703300"))
            alert_status.configure(text=result.message,bg=bg,fg=fg)
        else:
            alert_status.configure(text="Optional stereo check",bg="#e7ece9",fg="#173b39")
        try:
            latest,r=previews.get_nowait()
            draw()
            state=r["state"]
            identity = f"   ID {r['track_id']}" if r["track_id"] is not None else ""
            label = picker.bird.get() if state == "tracking" else ""
            values["Tracking"].set((label or state.title()) + identity)
            values["Classifier suggestion"].set(r["species_suggestion"] if files["classifier"].get().strip()
                                                  else "Off")
            values["Image motion"].set(r["image_direction"])
            values["Estimated range"].set("Unknown" if r["range_m"] is None else
                                           f"{r['range_m']:.1f} m ({r['near_m']:.1f}–{r['far_m']:.1f})")
            error = r["gap_minus_goal_m"]
            check = r["distance_check"]
            if r["desired_m"] is not None:
                delta = "Gap to goal unknown" if error is None else f"Range − goal {error:+.1f} m"
                check = delta if r["user_minimum_m"] is None else check + "\n" + delta
            values["Distance check"].set(check)
            rate=r["relative_range_rate_mps"]
            values["Separation trend"].set(r["range_trend"]+(f"   {rate:+.1f} m/s" if rate is not None else ""))
            if not stop.is_set():
                hint={"preview":"No detector selected. Preview only.",
                      "ambiguous":"Multiple candidates. Review identity before starting a new track.",
                      "lost":"Track lost. Choose New track for a separate observation."}
                statusbar.set(("Recording   ·   " if record.get() else "Preview   ·   ")+
                              f"Frame {r['frame']}  ·  {r['processing_ms']:.0f} ms   ·   "+
                              hint.get(state,"Image motion includes any camera movement."))
        except Empty:
            pass
        try:
            if thread is not None and not thread.is_alive() and previews.empty():
                ok,msg=reports.get_nowait()
                thread.join()
                thread=None
                busy(False)
                statusbar.set(msg)
                if closing:
                    root.destroy();return
                if not ok:
                    messagebox.showerror("Observation ended",msg)
        except Empty:
            pass
        root.after(45,poll)
    root.protocol("WM_DELETE_WINDOW",shutdown)
    poll()
    try:
        root.mainloop()
    finally:
        panel.close()


if __name__=="__main__":
    start_ui()
