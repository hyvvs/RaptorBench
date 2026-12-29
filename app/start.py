"""Desktop launcher for local Raptor Bench jobs. Run with python start.py."""
from datetime import datetime
import math
from pathlib import Path
from queue import SimpleQueue
import subprocess
import sys
import threading
import webbrowser


def local_file(raw, suffixes, label):
    path = Path(raw.strip()).expanduser()
    if not path.is_file() or path.suffix.lower() not in suffixes:
        raise ValueError(f"Choose a local {label} file ({', '.join(suffixes)}).")
    return path.resolve()


def prepare(kind, fields, live_board, results, selection=None):
    """Validate form entries without importing model, camera or log libraries."""
    parent = Path(results.strip()).expanduser()
    if not results.strip() or not parent.is_dir():
        raise ValueError("Choose a results folder.")
    out = parent.resolve() / (kind + datetime.now().strftime("_%Y%m%d_%H%M%S_%f"))
    if kind == "review":
        if selection is None:
            raise ValueError("Choose a model and a bird for this review.")
        return dict(
            source=local_file(fields["recording"], (".svo2", ".svo", ".mp4", ".avi"), "recording"),
            detector=selection.path,
            selection=selection,
            classifier=(local_file(fields["classifier"], (".pt",), "species model")
                        if fields["classifier"].strip() else None),
            out=out,
        )
    if kind == "board":
        usb = fields.get("board_type")=="usb"
        source = None if live_board or usb else local_file(fields["board"], (".svo2", ".svo"), "ZED recording")
        try:
            distance = float(fields["distance"].strip().replace(",", "."))
            frames = int(fields["frames"])
            if not math.isfinite(distance) or distance <= 0 or frames < 1:
                raise ValueError
        except ValueError:
            raise ValueError("Enter a positive measured distance and a whole number of frames above zero.") from None
        if usb:
            index = fields["device"].strip()
            if not index.isdecimal():
                raise ValueError("Enter the USB stereo camera number, such as 0 or 1.")
            return dict(camera=int(index), profile=local_file(fields["profile"], (".json",), "calibration"),
                        target_m=distance, frames=frames, out=out)
        return dict(source=source, target_m=distance, frames=frames, out=out)
    if kind == "speeds":
        return dict(source=local_file(fields["log"], (".ulg",), "PX4 log"), out=out)
    if kind == "timeline":
        clock = fields["clock"].strip().replace(",", ".")
        speed = fields["speeds_csv"].strip()
        if bool(clock) != bool(speed):
            raise ValueError("Use both speed file and clock alignment, or leave both blank.")
        try:
            when = float(clock) if clock else None
            if when is not None and not (0 <= when < 2**64/1e6):
                raise ValueError
        except ValueError:
            raise ValueError("Use nonnegative boot seconds at camera start.") from None
        return dict(observations=local_file(fields["observations"], (".csv",), "observations"),
                    speeds=local_file(speed, (".csv",), "speeds") if speed else None,
                    boot_at_zero_s=when, out=out)
    if kind == "clip":
        segment = fields["segment"].strip()
        if not segment.isdecimal() or int(segment) < 1:
            raise ValueError("Enter the segment number shown in Flight review or check_ids.csv.")
        return dict(source=local_file(fields["original"], (".mp4",".avi"), "original recording"),
                    birds_csv=local_file(fields["birds"], (".csv",), "birds"),
                    segment=int(segment), out=out)
    raise ValueError("Choose a task.")


def run_task(kind, args, progress, cancel):
    """Worker logic. No calls to Tk from this thread."""
    if kind == "review":
        if __package__:
            from .review import review_file
        else:
            from review import review_file
        result = review_file(**args, progress=progress, cancel=cancel)
        return (f"{result['frames']:,} frames reviewed for {result['detector_label']}. "
                f"{result['sightings']:,} detections, "
                f"{result['ranged']:,} with range estimates.")
    if kind == "board":
        if __package__:
            from .bench import measure, measure_usb
        else:
            from bench import measure, measure_usb
        check = measure_usb if "camera" in args else measure
        scores = check(**args, progress=progress, cancel=cancel)["range_m"]
        total, good = scores["reference_frames"], scores["scored_frames"]
        if not good:
            return f"No valid distance estimates across {total:,} frames. Check lighting and board position."
        error = scores["median_absolute_error"]
        return (f"{good:,} of {total:,} frames measured. Median absolute error {error:.3f} m. "
                f"95th percentile {scores['p95_absolute_error']:.3f} m.")
    if kind == "speeds":
        if __package__:
            from . import flight_log
        else:
            import flight_log
        from pyulog import ULog
        with args["source"].open("rb") as file:
            log = ULog(file, message_name_filter_list=list(flight_log.TOPICS))
        folder = args["out"]
        folder.mkdir(exist_ok=False)
        counts = flight_log.export(log, folder / "speeds.csv")
        note = "   •   Airspeed sensor age unavailable." if counts["publication_only"] else ""
        return f"Speed rows saved {counts['rows']:,}   •   Gaps flagged {counts['gaps']:,}" + note
    if kind == "timeline":
        if __package__:
            from .flight_review import build_report
        else:
            from flight_review import build_report
        stats = build_report(**args, progress=progress, cancel=cancel)
        note = (f"{stats['matched']:,} with speed data." if args["speeds"] else "No speed export attached.")
        if stats.get("speed_source") == "usb_hud_unverified":
            note = f"{stats['matched']:,} with unverified USB readings."
        return f"{stats['rows']:,} detections, {stats['ranged']:,} with range. {note} Open Flight_review.html."
    if kind == "clip":
        if __package__:
            from .follow_view import render_follow_video
        else:
            from follow_view import render_follow_video
        args["out"].mkdir(exist_ok=False)
        stats = render_follow_video(args["source"], args["birds_csv"], args["segment"],
                                    args["out"]/"follow.mp4", progress, cancel)
        note = "Source verified." if stats["source_verified"] else "Old review. Check original video identity."
        return f"Saved follow.mp4 with {stats['frames']:,} frames and no audio. {note}"
    raise ValueError("Unknown task.")


def main():
    import tkinter as tk
    from tkinter import filedialog, font, messagebox, ttk
    if __package__:
        from .model_picker import ModelPicker
    else:
        from model_picker import ModelPicker

    root = tk.Tk()
    root.title("Raptor Bench 4.5")
    root.minsize(810, 645)
    style = ttk.Style(root)
    style.theme_use("clam")
    paper, ink, green = "#f3f6f2", "#17363c", "#03695d"
    family = font.nametofont("TkDefaultFont").actual("family")
    style.configure(".", background=paper, foreground=ink, font=(family, 10))
    style.configure("TButton", padding=(10, 7))
    style.configure("Action.TButton", background=green, foreground="white", font=(family, 10, "bold"))
    style.map("Action.TButton", background=[("disabled", "#668380"), ("active", "#00564b")])
    style.configure("TEntry", padding=6)
    style.configure("TCombobox", padding=5)
    style.configure("TNotebook.Tab", padding=(10, 9))
    style.map("TNotebook.Tab", background=[("selected", "#d0ebe1")])
    style.configure("Note.TLabel", foreground="#43616a")
    style.configure("Heading.TLabel", font=(family, 12, "bold"))
    style.configure("TProgressbar", background=green)

    header = tk.Frame(root, bg=ink, padx=20, pady=14)
    header.pack(fill="x")
    tk.Label(header, text="Raptor Bench 4.5", bg=ink, fg="white", font=(family, 16, "bold")).pack(side="left")
    def open_area():
        try:
            import pymavlink
            subprocess.Popen([sys.executable, str(Path(__file__).resolve().with_name("study_area.py"))])
        except (OSError, ImportError) as exc:
            messagebox.showerror("Could not open study area",f"Install requirements-px4.txt.\n{exc}",parent=root)
    area = ttk.Button(header,text="Study area…",command=open_area)
    area.pack(side="right",padx=(8,0))

    def open_survey():
        try:
            from pymavlink.dialects.v20.common import MAV_CMD_DO_SET_STANDARD_MODE
            from PIL import ImageTk
            subprocess.Popen([sys.executable, str(Path(__file__).resolve().with_name("survey.py"))])
        except (OSError, ImportError) as exc:
            messagebox.showerror("Could not open survey", f"Install requirements.txt.\n{exc}", parent=root)

    survey = ttk.Button(header, text="Live PX4 survey…", command=open_survey)
    survey.pack(side="right", padx=(8,0))

    def open_station():
        try:
            from PIL import ImageTk  # Check the window dependency before launching it.
            subprocess.Popen([sys.executable, str(Path(__file__).resolve().with_name("station.py"))])
        except (OSError, ImportError) as exc:
            messagebox.showerror("Could not open camera station",
                                 f"Check the installation in README.md.\n{exc}", parent=root)

    camera = ttk.Button(header, text="Camera + PX4 USB", command=open_station)
    camera.pack(side="right")
    def open_page(path):
        try:
            if not path.is_file() or not webbrowser.open(path.resolve().as_uri()):
                raise OSError("Open the HTML file directly in your browser.")
        except (OSError, webbrowser.Error) as exc:
            messagebox.showinfo("Local page", f"{path}\n{exc}", parent=root)

    demo = ttk.Button(header, text="Flight demo", command=lambda:open_page(Path(__file__).with_name("Flight_lab.html")))
    demo.pack(side="right", padx=8)
    main_area = ttk.Frame(root, padding=(18, 15))
    main_area.pack(fill="both", expand=True)
    main_area.columnconfigure(0, weight=1)
    main_area.rowconfigure(0, weight=1)
    tabs = ttk.Notebook(main_area)
    tabs.grid(row=0, column=0, sticky="nsew")
    jobs = ("review", "board", "speeds", "timeline", "clip")
    action_labels = ("Review recording", "Measure board", "Export speeds", "Build flight review", "Create follow clip")
    panes, controls, fields = [], [camera,survey,area], {}
    for title in ("Review recording", "Test a distance", "PX4 speeds", "Flight review", "Follow clip"):
        pane = ttk.Frame(tabs, padding=(14, 13))
        pane.columnconfigure(1, weight=1)
        tabs.add(pane, text=title)
        panes.append(pane)

    def label(panel, row, text, heading=False):
        ttk.Label(panel, text=text, style="Heading.TLabel" if heading else "Note.TLabel",
                  wraplength=625, justify="left").grid(row=row, column=0, columnspan=3,
                                                     sticky="w", pady=(2, 8))

    def field(panel, row, key, title, pattern=None, initial=""):
        ttk.Label(panel, text=title).grid(row=row, column=0, sticky="w", padx=(0, 12))
        var = fields[key] = tk.StringVar(value=initial)
        box = ttk.Entry(panel, textvariable=var, width=34)
        box.grid(row=row, column=1, sticky="ew", pady=4)
        controls.append(box)
        if key in ("observations", "speeds_csv"):
            def clear_clock(*_):
                if "clock" in fields:
                    fields["clock"].set("")
            var.trace_add("write", clear_clock)
        if not pattern:
            return box
        def choose():
            path = filedialog.askopenfilename(parent=root, title=title, filetypes=[(title, pattern)])
            if path:
                var.set(path)
        button = ttk.Button(panel, text="Browse…", command=choose)
        button.grid(row=row, column=2, padx=(8, 0), pady=4)
        controls.append(button)
        return box, button

    review, board, speeds, timeline, clip = panes
    label(review, 0, "Review birds in a saved video", True)
    label(review, 1, "Add a trusted model to list its labels. Use Edit labels to show a shorter list.")
    field(review, 2, "recording", "Recording", "*.svo2 *.svo *.mp4 *.avi")
    def model_busy(active):
        nonlocal importing
        importing = active
        busy(active)
        stop.configure(state="disabled")
        if active:
            status.set("Reading local model labels…")
        elif closing:
            root.after_idle(root.destroy)
        else:
            status.set("Choose a bird from the model. Edit labels lets you shorten the list.")

    picker = ModelPicker(review, on_busy=model_busy)
    picker.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(3, 5))
    field(review, 4, "classifier", "Classifier (optional)", "*.pt")
    label(review, 5, "Use only trusted .pt files. Range estimates here require a ZED SVO or SVO2 "
                     "recording and a segmentation model.")

    label(board, 0, "Check the camera against a measured distance", True)
    label(board, 1, "Centre a stationary, irregularly textured board. Measure from the midpoint of the two lenses "
                    "for USB stereo or the left eye for ZED. Stop camera observation before testing.")
    live = tk.BooleanVar(value=False)
    board_type=fields["board_type"]=tk.StringVar(value="usb")

    def board_mode():
        live.set(board_type.get()!="recording")
        for widget in board_input:
            widget.configure(state="disabled" if live.get() else "normal")
        for widget in usb_input:
            widget.configure(state="normal" if board_type.get()=="usb" else "disabled")
        refresh()

    choices=ttk.Frame(board)
    choices.grid(row=2,column=0,columnspan=3,sticky="w")
    for value,caption in (("usb","USB stereo"),("recording","Recorded ZED"),("zed","Live ZED 2i")):
        option=ttk.Radiobutton(choices,variable=board_type,text=caption,value=value,command=board_mode)
        option.pack(side="left",padx=(0,12))
        controls.append(option)
    usb_input = [field(board, 3, "device", "USB camera number", initial="0"),
                 *field(board, 4, "profile", "Stereo calibration", "*.json")]
    board_input = field(board, 5, "board", "ZED recording", "*.svo2 *.svo")
    field(board, 6, "distance", "Measured distance (m)")
    field(board, 7, "frames", "Frames to check", initial="120")

    label(speeds, 0, "Read speeds from a completed PX4 log", True)
    label(speeds, 1, "Select a local ULog. The report lists ground speed and climb rate when valid, "
                     "plus indicated, calibrated and true airspeed when sensor data are available.")
    field(speeds, 2, "log", "PX4 flight log", "*.ulg")
    label(speeds, 3, "The CSV excludes coordinates. Each stream has its own timestamps. "
                     "The tool never connects to an aircraft or changes its settings.")

    label(timeline, 0, "Compare a bird track with the recorded flight", True)
    label(timeline, 1, "Use birds.csv from Review recording or observations.csv from a saved camera session. "
          "Saved USB readings appear automatically. An aligned speed export takes precedence.")
    field(timeline, 2, "observations", "Bird observations", "*.csv")
    field(timeline, 3, "speeds_csv", "Speeds (optional)", "*.csv")
    field(timeline, 4, "clock", "Boot time at camera start (s)")
    label(timeline, 5, "Use speeds.csv from PX4 speeds only if you know the PX4 clock reading when camera time "
          "was zero. Leave both speed fields blank if unsure or using recorded USB readings. This tool cannot synchronize clocks for you.")

    label(clip, 0, "Keep one bird in view in a saved video", True)
    label(clip, 1, "Use the same constant-rate recording you reviewed and its birds.csv. Enter a segment number "
          "from Flight review or check_ids.csv. A segment is one continuous sighting.")
    field(clip, 2, "original", "Original video", "*.mp4 *.avi")
    field(clip, 3, "birds", "Reviewed birds", "*.csv")
    field(clip, 4, "segment", "Segment number")
    label(clip, 5, "Saves a separate silent MP4 with a moving crop. This never changes the original video "
          "or moves the camera or aircraft.")

    def firmware_check():
        try:
            subprocess.Popen([sys.executable, str(Path(__file__).resolve().with_name("firmware_check.py"))])
        except OSError as exc:
            messagebox.showerror("USB check", str(exc), parent=root)
    ttk.Button(speeds, text="Check PX4 firmware over USB…",command=firmware_check).grid(
        row=4,column=0,columnspan=3,sticky="w",pady=8)
    label(speeds,5,"Separate desk test. The next window lets you request the firmware version from a disarmed board.")

    folder = tk.StringVar()
    save = ttk.Frame(main_area)
    save.grid(row=1, column=0, sticky="ew", pady=(14, 8))
    save.columnconfigure(1, weight=1)
    ttk.Label(save, text="Results folder").grid(row=0, column=0, padx=(0, 12))
    output_box = ttk.Entry(save, textvariable=folder)
    output_box.grid(row=0, column=1, sticky="ew")

    def choose_folder():
        path = filedialog.askdirectory(parent=root, title="Save results in a new subfolder", mustexist=True)
        if path:
            folder.set(path)

    browse = ttk.Button(save, text="Choose…", command=choose_folder)
    browse.grid(row=0, column=2, padx=(8, 0))
    controls.extend((output_box, browse))
    actions = ttk.Frame(main_area)
    actions.grid(row=2, column=0, sticky="ew", pady=(0, 8))
    progress = ttk.Progressbar(actions, mode="indeterminate", length=150)
    progress.pack(side="right")
    status = tk.StringVar(value="Each run saves results in a new subfolder.")
    ttk.Label(main_area, textvariable=status, wraplength=655, justify="left",
              style="Note.TLabel").grid(row=3, column=0, sticky="w", pady=4)
    result = tk.StringVar()
    ttk.Entry(main_area, textvariable=result, state="readonly").grid(row=4, column=0, sticky="ew", pady=2)

    events = SimpleQueue()
    cancel = threading.Event()
    running, closing, importing, latest = False, False, False, 0

    def refresh(_=None):
        idx = tabs.index("current")
        caption = "Start board camera" if idx == 1 and live.get() else action_labels[idx]
        start.configure(text=caption)

    def busy(active):
        nonlocal running
        running = active and not importing
        picker.set_enabled(not active)
        idx = tabs.index("current")
        for i in range(len(panes)):
            tabs.tab(i, state="disabled" if active and i != idx else "normal")
        for control in controls + [start]:
            control.configure(state="disabled" if active else "normal")
        stop.configure(state="normal" if active and idx != 2 else "disabled")
        if active:
            progress.start(15)
        else:
            progress.stop()
            board_mode()

    def update_count(count):
        nonlocal latest
        latest = count

    def worker(kind, options):
        try:
            message = run_task(kind, options, update_count, cancel)
            events.put((True, message))
        except ImportError as exc:
            events.put((False, f"Missing software for this task ({exc.name or 'dependency'}). "
                               "Check the setup instructions and try again."))
        except Exception as exc:
            events.put((False, str(exc) or type(exc).__name__))

    last_args = None
    def begin():
        nonlocal latest, last_args
        if running or importing:
            return
        kind = jobs[tabs.index("current")]
        try:
            choice = picker.selection() if kind == "review" else None
        except ValueError as exc:
            messagebox.showwarning("Check selection", str(exc), parent=root)
            return
        if not folder.get().strip():
            choose_folder()
            if not folder.get().strip():
                return
        try:
            args = prepare(kind, {k: v.get() for k, v in fields.items()}, live.get(), folder.get(), choice)
        except (ValueError, OSError) as exc:
            messagebox.showwarning("Check inputs", str(exc), parent=root)
            return
        latest = 0
        cancel.clear()
        last_args = (kind, args)
        result.set(str(args["out"]))
        status.set("Reading log…" if kind == "speeds" else "Opening input…")
        busy(True)
        threading.Thread(target=worker, args=(kind, args)).start()

    def request_stop():
        if tabs.index("current") == 2:
            status.set("Finishing the speed report before closing…")
        else:
            cancel.set()
            status.set("Stopping after the current operation…")
        stop.configure(state="disabled")

    def close():
        nonlocal closing
        if importing:
            closing = True
            status.set("Finishing model import before closing…")
            return
        if not running:
            root.destroy()
            return
        closing = True
        request_stop()

    def poll():
        if running:
            if latest and not cancel.is_set():
                status.set(f"Processed {latest:,} frames or rows…")
            if not events.empty():
                ok, message = events.get()
                busy(False)
                if closing:
                    root.destroy()
                    return
                if cancel.is_set():
                    status.set("Stopped. Any saved files may be incomplete.")
                elif ok:
                    status.set(message)
                    kind, args = last_args
                    if kind == "timeline":
                        open_page(args["out"]/"Flight_review.html")
                    if kind == "review":
                        csv_path = str(args["out"]/"birds.csv")
                        fields["observations"].set(csv_path)
                        fields["speeds_csv"].set("")
                        fields["clock"].set("")
                        can_crop = args["source"].suffix.lower() in (".mp4", ".avi")
                        fields["birds"].set(csv_path if can_crop else "")
                        fields["original"].set(str(args["source"]) if can_crop else "")
                        fields["segment"].set("")
                    elif kind == "speeds":
                        fields["speeds_csv"].set(str(args["out"]/"speeds.csv"))
                        fields["clock"].set("")
                else:
                    status.set("Could not complete the run. Check the input and setup.")
                    messagebox.showerror("Run ended", message, parent=root)
        root.after(100, poll)

    start = ttk.Button(actions, text=action_labels[0], command=begin, style="Action.TButton")
    start.pack(side="left")
    stop = ttk.Button(actions, text="Stop", command=request_stop, state="disabled")
    stop.pack(side="left", padx=10)
    board_mode()
    tabs.bind("<<NotebookTabChanged>>", refresh)
    root.protocol("WM_DELETE_WINDOW", close)
    poll()
    root.mainloop()


if __name__ == "__main__":
    main()
