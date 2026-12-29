"""Experimental, pilot-supervised fixed-wing survey panel."""
from pathlib import Path
from queue import Empty
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from PIL import ImageTk

if __package__:
    from . import station
    from .survey_session import Session
else:
    import station
    from survey_session import Session


def _camera_choice(path, entry, target):
    # A rejected replacement must not leave the previous detector selected.
    entry[0] = ""
    entry[1].set("Choose…")
    target.set("No valid camera setup loaded. Choose a saved camera profile.")
    cfg = station.read_profile(path)
    if not cfg.selection or not cfg.desired or not cfg.minimum:
        raise ValueError("Save the selected bird, desired distance and minimum in Camera + PX4 USB.")
    target.set(f"{cfg.selection.label}   ·   goal {cfg.desired:g} m   ·   minimum {cfg.minimum:g} m")
    entry[1].set(Path(path).name or path)
    entry[0] = path


def main():
    root = tk.Tk()
    root.title("Raptor Bench 4.5   /   Supervised PX4 survey")
    root.minsize(910, 695)
    style = ttk.Style(root)
    style.theme_use("clam")
    paper, ink, green = "#f3f6f2", "#17363c", "#03695d"
    style.configure(".", background=paper, foreground=ink)
    style.configure("TButton", padding=(9,6))
    style.configure("Title.TLabel", font=("TkDefaultFont",12,"bold"))
    style.configure("Warn.TLabel", foreground="#912c13", font=("TkDefaultFont",10,"bold"))
    style.configure("Start.TButton", background=green, foreground="white")
    style.map("Start.TButton", background=[("disabled","#788e88"),("active","#00564b")])
    root.configure(background=paper)
    top = tk.Frame(root, bg=ink, padx=16, pady=10)
    top.pack(fill="x")
    tk.Label(top, text="Fixed-wing survey",font=("TkDefaultFont",15,"bold"),
             fg="white",bg=ink).pack(side="left")
    tk.Label(top, text="EXPERIMENTAL   /   REAL FLIGHT REQUESTS",fg="#ffdaa3",bg=ink,
             font=("TkDefaultFont",10,"bold")).pack(side="right")
    main_area = ttk.Frame(root,padding=(14,9))
    main_area.pack(fill="both", expand=True)
    state = tk.StringVar(value="Disconnected")
    ttk.Label(main_area,textvariable=state,style="Title.TLabel").pack(anchor="w",pady=(0,5))
    ttk.Label(main_area,text="No live obstacle avoidance. Keep independent pilot control. Closing the panel leaves PX4 flying.",
              style="Warn.TLabel").pack(anchor="w")
    forward = tk.Label(main_area, text="Forward view unavailable", anchor="w", padx=8, pady=4,
                       justify="left", wraplength=870, bg="#e8e7df",fg=ink,font=("TkDefaultFont",10,"bold"))
    forward.pack(fill="x",pady=(5,0))
    columns = ttk.Frame(main_area)
    columns.pack(fill="both",expand=True,pady=8)
    left = ttk.Frame(columns)
    left.pack(side="left",anchor="n",fill="y",padx=(0,16))
    right = ttk.Frame(columns)
    right.pack(side="left",fill="both",expand=True)
    session = plan = shown = None
    image_at = 0
    seen_trip = 0
    recent_alert_until = 0
    busy = False
    events = tk.StringVar(value="Use only trusted files. Read SURVEY.md before connecting.")
    target = tk.StringVar(value="Choose a saved camera profile. The bird and both distances come from this profile.")
    frame_status = tk.StringVar(value="No live view")
    active = tk.StringVar(value="Airspeed feedback off")
    sid = tk.StringVar()
    paths = {}
    controls = []
    ttk.Label(left,text="1   Camera and aircraft",style="Title.TLabel").pack(anchor="w")
    ports_row = ttk.Frame(left)
    ports_row.pack(fill="x",pady=4)
    port = ttk.Combobox(ports_row,state="readonly",width=16)
    port.pack(side="left")
    def scan():
        port.set("")
        try:
            available = station.px4_monitor.ports()
            port.configure(values=available)
            if not available:
                events.set("No ports detected. Connect the controller, then refresh.")
        except Exception as exc:
            events.set(str(exc))
    refresh = ttk.Button(ports_row,text="Refresh",command=scan)
    refresh.pack(side="left",padx=5)
    ttk.Label(ports_row,text="PX4 ID").pack(side="left")
    idbox=ttk.Entry(ports_row,textvariable=sid,width=4)
    idbox.pack(side="left",padx=4)
    controls.extend([refresh,idbox])

    scene_limit=tk.StringVar()
    threshold_row=ttk.Frame(left)
    threshold_row.pack(fill="x",pady=2)
    ttk.Label(threshold_row,text="Forward warning (m)").pack(side="left")
    threshold_box=ttk.Entry(threshold_row,textvariable=scene_limit,width=11)
    threshold_box.pack(side="right")
    controls.append(threshold_box)

    area_margin=tk.StringVar()
    area_label=tk.StringVar(value="Select a study area .plan. Legacy .json is for review only.")
    area_line=ttk.Frame(left)
    area_line.pack(fill="x",pady=2)
    ttk.Label(area_line,text="Area margin (m)").pack(side="left")
    area_entry=ttk.Entry(area_line,textvariable=area_margin,width=11)
    area_entry.pack(side="right")
    controls.append(area_entry)
    area_text=ttk.Label(right,textvariable=area_label,wraplength=460,style="Warn.TLabel")
    area_text.pack(anchor="w",pady=(0,3))
    def choose(key):
        path = (filedialog.askdirectory(title="Save each observation in a new subfolder")
                if key=="Record in" else filedialog.askopenfilename(filetypes=(
                    [("QGroundControl fence","*.plan"),("Legacy exclusions","*.json")]
                    if key=="Study area" else [("JSON","*.json")])))
        if path:
            try:
                if key=="Study area":
                    if Path(path).suffix.lower()==".plan":
                        if __package__:
                            from .field_area import load_area
                        else:
                            from field_area import load_area
                        description=load_area(path).describe()
                        area_label.set(description+" Set a boundary margin.")
                    else:
                        area_margin.set("")
                        area_label.set("Legacy file. Recording and review only. Mission and airspeed requests are disabled.")
                if key=="Camera setup":
                    _camera_choice(path, paths[key], target)
                    return
                paths[key][0]=path
                paths[key][1].set(Path(path).name or path)
            except Exception as exc:
                if key=="Study area":
                    paths[key][0]=""
                    paths[key][1].set("Choose…")
                    area_label.set("No valid study area loaded.")
                messagebox.showwarning("Check setup",str(exc),parent=root)

    for name in ("Camera setup","Study area","Record in"):
        line=ttk.Frame(left)
        line.pack(fill="x",pady=2)
        paths[name]=["",tk.StringVar(value="Choose…")]
        b=ttk.Button(line,text=name,width=14,command=lambda n=name:choose(n))
        b.pack(side="left")
        controls.append(b)
        ttk.Label(line,textvariable=paths[name][1],width=23).pack(side="left",padx=7)
    ttk.Label(left,textvariable=target,wraplength=345).pack(anchor="w",pady=6)

    def update():
        connected = session is not None
        for w in controls:
            w.configure(state="disabled" if connected else "normal")
        port.configure(state="disabled" if connected else "readonly")
        connect.configure(text="Disconnect" if connected else "Start recording and connect")
        for b in (read,reset,rtl):
            b.configure(state="normal" if connected and not busy else "disabled")
        with_area = connected and not busy and session.boundary is not None
        pace.configure(state="normal" if with_area else "disabled")
        start.configure(state="normal" if with_area and plan else "disabled")
        halt.configure(state="normal" if connected else "disabled")

    def connect_toggle():
        nonlocal session,plan,shown,seen_trip,recent_alert_until
        if session:
            if messagebox.askyesno("Disconnect only?", "This will not stop the aircraft or reset speed. "
                                    "Pilot control must continue independently. Disconnect?",parent=root):
                session.close()
            return
        try:
            if not all(p[0] for p in paths.values()) or not port.get() or not sid.get().isdigit():
                raise ValueError("Choose all three paths, the serial port and the known system ID.")
            cfg=station.read_profile(paths["Camera setup"][0])
            try:
                warning_m=float(scene_limit.get().strip().replace(",","."))
            except ValueError:
                raise ValueError("Enter the forward warning distance in metres. It is separate from the bird distances.") from None
            job=Session(cfg,port.get(),int(sid.get()),paths["Study area"][0],paths["Record in"][0],
                        warning_m=warning_m,margin_m=area_margin.get().strip() or None)
            if not messagebox.askyesno("Trust local model and begin recording?",
                    f"{cfg.selection.path}\n\nBird   {cfg.selection.label}\n"
                    f"Goal   {cfg.desired:g} m      Minimum   {cfg.minimum:g} m\n\n"
                    f"Forward warning   {warning_m:g} m\n\n"
                    "The model can execute code. Use a dedicated link to one disarmed controller. "
                    "Connecting starts the live video recording. Flight requests require separate actions.",parent=root):
                return
            target.set(f"{cfg.selection.label}   ·   goal {cfg.desired:g} m   ·   minimum {cfg.minimum:g} m")
            seen_trip=recent_alert_until=0
            session=job
            plan=shown=None
            summary.set("Read the loaded mission while disarmed.")
            state.set("Opening dedicated serial link…")
            job.panel_seen=time.monotonic()
            job.start()
            update()
        except Exception as exc:
            messagebox.showerror("Could not start session",str(exc),parent=root)

    connect=ttk.Button(left,text="Connect",command=connect_toggle)
    connect.pack(fill="x")
    ttk.Separator(left).pack(fill="x",pady=8)
    ttk.Label(left,text="2   Review and launch",style="Title.TLabel").pack(anchor="w")
    summary=tk.StringVar(value="PX4 executes the stored route.")
    ttk.Label(left,textvariable=summary,wraplength=345).pack(anchor="w",pady=3)

    def send(op, *args):
        nonlocal busy,plan
        if not session:
            return
        try:
            if op=="read":
                plan=None
                summary.set("Checking stored mission…")
            if op=="start":
                if not plan:
                    return
                version=session.scene.require(time.monotonic())
                area_version=session.boundary_token()
                if not messagebox.askyesno("Request real Mission mode?",
                        "Confirm the exact flight plan, mapped exclusions, independent pilot, geofence, launch "
                        "and recovery arrangements. This may start the motor and takeoff.\n\n"
                        f"PX4 #{session.system}   ·   {plan.signature[:12]}\n{plan.report}\n"
                        "There is no live avoidance. Request Mission now?",parent=root):
                    return
                args=(plan.signature,version,area_version)
                plan=None
            if op=="return" and not messagebox.askyesno("Request Return mode?",
                    "PX4 will use its configured recovery route. Check that route independently. Request Return?",
                    parent=root):
                return
            if op=="pace":
                if shown is None or shown['state']!='tracking' or time.monotonic()-image_at > .5:
                    raise ValueError("Wait for a live bird track.")
                version=session.scene.require(time.monotonic())
                area_version=session.boundary_token()
                key = shown["segment"],shown["track_id"]
                values = tuple(float(v.get().strip().replace(",",".")) for v in bands)
                if not messagebox.askyesno("Allow live airspeed changes?",
                        f"Check the selected bird and forward-facing camera. Authorize {values[0]:g}–{values[1]:g} m/s "
                        f"in steps of up to {values[2]:g} m/s for track {key[1]}?\n\n"
                        "Use a tested band safe throughout the route. PX4 may retain the last speed after a fault.",
                        parent=root):
                    return
                session.clear_operator_stop()
                args=(*values,key,version,area_version)
            session.submit(op,*args)
            busy=True
            events.set("Waiting for the survey worker…")
            update()
        except Exception as exc:
            events.set(str(exc))
            update()

    line = ttk.Frame(left)
    line.pack(fill="x",pady=3)
    read=ttk.Button(line,text="Read mission",command=lambda:send("read"))
    start=ttk.Button(line,text="Request takeoff…",command=lambda:send("start"),style="Start.TButton")
    for b in (read,start):
        b.pack(side="left",fill="x",expand=True,padx=1)
    ttk.Separator(left).pack(fill="x",pady=8)
    ttk.Label(left,text="3   Level leg airspeed",style="Title.TLabel").pack(anchor="w")
    line=ttk.Frame(left)
    line.pack(fill="x",pady=3)
    bands=[tk.StringVar() for _ in range(3)]
    for i, caption in enumerate(("Low m/s","High m/s","Step m/s")):
        ttk.Label(line,text=caption).grid(row=0,column=i,sticky="w")
        ttk.Entry(line,textvariable=bands[i],width=10).grid(row=1,column=i,sticky="ew",padx=(0,5))
        line.columnconfigure(i,weight=1)
    ttk.Label(left,textvariable=active).pack(anchor="w",pady=4)
    line=ttk.Frame(left)
    line.pack(fill="x")
    pace=ttk.Button(line,text="Allow changes…",command=lambda:send("pace"))
    halt=ttk.Button(line,text="Stop adjustments",command=lambda:send("halt"))
    for b in (pace,halt):
        b.pack(side="left",fill="x",expand=True,padx=1)
    ttk.Label(left,text="Last airspeed may persist after stop.",style="Warn.TLabel").pack(anchor="w",pady=4)
    rtl=ttk.Button(left,text="Request PX4 Return…",command=lambda:send("return"))
    rtl.pack(fill="x")
    stage = tk.Canvas(right,bg=ink,height=225,width=480,highlightthickness=0)
    stage.pack(fill="both",expand=True)
    ttk.Label(right,textvariable=frame_status).pack(anchor="w",pady=3)
    reset=ttk.Button(right,text="Stop adjustments and search again",command=lambda:send("reset"))
    reset.pack(anchor="w",pady=3)
    ttk.Label(right,text="Reviewed plan",style="Title.TLabel").pack(anchor="w",pady=(5,2))
    panel=ttk.Frame(right)
    panel.pack(fill="x")
    info=tk.Text(panel,width=57,height=8,font=("TkFixedFont",9),state="disabled",wrap="word")
    bar=ttk.Scrollbar(panel,orient="vertical",command=info.yview)
    info.configure(yscrollcommand=bar.set)
    info.pack(side="left",fill="x",expand=True)
    bar.pack(side="left",fill="y")
    ttk.Label(main_area,textvariable=events,wraplength=860,style="Warn.TLabel",justify="left").pack(anchor="w")

    def poll():
        nonlocal session,busy,plan,shown,image_at,seen_trip,recent_alert_until
        if session:
            try:
                session.panel_seen=time.monotonic()
                status=session.scene.snapshot(session.panel_seen)
                if session.boundary is not None:
                    limit=session.boundary.status
                    area_label.set(limit.message + (" • Fence read back" if session.boundary.readback
                                                   else " • Fence not verified"))
                    area_text.configure(style="TLabel" if limit.state=="inside" and
                                        session.boundary.readback else "Warn.TLabel")
                change=session.scene.trip_since(seen_trip)
                if change is not None:
                    seen_trip=change.version
                    if change.state=="near":
                        recent_alert_until=session.panel_seen+3
                if session.camera_down.is_set():
                    forward.configure(text="Forward view offline • Check the camera and take pilot control.",
                                      bg="#8c2f17",fg="white")
                elif status.state!="near" and session.panel_seen < recent_alert_until:
                    forward.configure(text="PILOT CHECK • Recent proximity alert. "+status.message,
                                      bg="#8c2f17",fg="white")
                elif status.usable:
                    forward.configure(text=f"Stereo samples beyond {session.scene.limit_m:g} m • Obstacles may be missed.",
                                      bg="#e3e9e9",fg=ink)
                elif status.state=="near":
                    forward.configure(text="PILOT CHECK • "+status.message+" • Speed requests blocked.",
                                      bg="#8c2f17",fg="white")
                else:
                    forward.configure(text="Forward view uncertain • "+status.message+" • Speed requests blocked.",
                                      bg="#ffedc7",fg="#703300")
                picture,shown,image_at=session.images.get_nowait()
                if time.monotonic()-image_at > .6:
                    raise Empty
                picture.thumbnail((max(10,stage.winfo_width()),max(10,stage.winfo_height())))
                stage.photo=ImageTk.PhotoImage(picture)
                stage.delete("all")
                stage.create_image(stage.winfo_width()//2,stage.winfo_height()//2,image=stage.photo)
                distance=shown["range_m"]
                gap="unknown range" if distance is None else f"{distance:.2f} m"
                frame_status.set(f"{shown['state']}   ·   {gap}   ·   {shown['distance_check']}")
            except Empty:
                if time.monotonic()-image_at > .6:
                    frame_status.set("No fresh preview")
                    stage.delete("all")
                    shown=None
            while session:
                try:
                    kind, data=session.events.get_nowait()
                except Empty:
                    break
                if kind=="closed":
                    session=shown=plan=None
                    busy=False
                    state.set("Disconnected. Verify aircraft independently.")
                    area_label.set("No live boundary status.")
                    area_text.configure(style="Warn.TLabel")
                    forward.configure(text="Forward view unavailable",bg="#e8e7df",fg=ink)
                    active.set("No new speed requests")
                    stage.delete("all")
                    frame_status.set("Camera closed")
                    update()
                elif kind=="state":
                    state.set(data[0])
                    active.set("LIVE · speed changes allowed" if data[1] and status.usable
                               else "Airspeed feedback off")
                elif kind=="plan":
                    plan=data
                    info.configure(state="normal")
                    info.delete("1.0","end")
                    info.insert("1.0",plan.summary())
                    info.configure(state="disabled")
                    summary.set(f"Plan {plan.signature[:12]}  ·  check every item")
                    events.set("Check route, turn clearance, launch and recovery independently. No automatic arming.")
                elif kind=="note":
                    events.set(data)
                elif kind=="done":
                    busy=False
                    if data=="read" and plan is None:
                        summary.set("Review incomplete")
                    update()
        root.after(70,poll)

    def close():
        if session:
            if messagebox.askyesno("Close the link first?",
                    "Closing leaves PX4 flying. Confirm independent pilot control. Disconnect first?",parent=root):
                session.close()
            return
        root.destroy()
    root.protocol("WM_DELETE_WINDOW",close)
    scan()
    update()
    poll()
    root.mainloop()


if __name__=="__main__":
    main()
