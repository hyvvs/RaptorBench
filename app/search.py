"""Desktop area search, mission generation and optional independent scanner interface."""
import json
import math
from pathlib import Path
from queue import Empty,Queue
import subprocess
import sys
import threading
import time
if __package__:
    from . import search_plan,search_watch,diversion,sensor_fit,area_preview,px4_monitor
else:
    import search_plan,search_watch,diversion,sensor_fit,area_preview,px4_monitor

PLAN = (
    ("bearing_deg","Launch direction (° true)"),
    ("launch_m","Climb leg (m)"),
    ("altitude_m","Height above home (m)"),
    ("cruise_mps","Cruise estimate (m/s)"),
    ("spacing_m","Spacing between passes (m)"),
    ("margin_m","Clearance margin (m)"),
    ("radius_m","Tested turn radius (m)"),
    ("budget_m","Total route budget (m)"),
)
LIMITS = (
    ("speed_limit_mps","Ground speed limit (m/s)"),
    ("latency_s","Worst response time (s)"),
    ("trigger_m","Forward trigger (m)"),
    ("altitude_tolerance_m","Height tolerance (m)"),
)

def inputs(values,fields):
    result={}
    for key,label in fields:
        try:
            value=float(values[key].strip().replace(",","."))
            if not math.isfinite(value) or (not 0<=value<360 if key=="bearing_deg" else value<=0):
                raise ValueError
        except (ValueError,TypeError,AttributeError,KeyError):
            raise ValueError("Check "+label.lower()+".") from None
        result[key]=value
    return result

def load_profile(path):
    if Path(path).stat().st_size>8192:
        raise ValueError("Choose a small Raptor Bench search settings file.")
    cfg=json.loads(Path(path).read_text(encoding="utf-8"))
    fields={k for k,_ in PLAN+LIMITS}
    if not isinstance(cfg,dict) or set(cfg)!=fields or any(type(v)!=str for v in cfg.values()):
        raise ValueError("Choose a Raptor Bench search settings file.")
    inputs(cfg,PLAN)
    if any(cfg[k].strip() for k,_ in LIMITS):
        inputs(cfg,LIMITS)
    return cfg

def save_profile(path,values):
    inputs(values,PLAN)
    if any(values[k].strip() for k,_ in LIMITS):
        inputs(values,LIMITS)
    with Path(path).open("x",encoding="utf-8") as file:
        json.dump({k:values[k] for k,_ in PLAN+LIMITS},file,indent=2)

def view_lines(plan):
    p=(plan.home,plan.takeoff,*plan.route.points)
    return tuple(zip(p,p[1:]))

def summary(plan):
    r=plan.route
    return (f"{r.axis}  •  {r.passes} passes  •  {r.skipped} omitted  •  {len(r.points)} waypoints\n"
            f"{plan.length_m:,.0f} m estimated with recovery  •  {plan.altitude_m:g} m above home\n"
            +("Return and supplied landing pattern" if plan.landing else
              "Return only. PX4 may require a landing pattern."))

def scanner_fit(p,values,usable):
    if p is None:
        raise ValueError("Build a route in tab 1 and complete the four scanner limits in tab 3.")
    limits=diversion.Envelope(p.radius_m,p.margin_m,**inputs(values,LIMITS))
    reach=inputs({"reach":usable},(("reach","Usable range (m)"),))["reach"]
    return sensor_fit.assess(p,limits,reach)

def make_interlock(topic,frame,device_id,radius,limits):
    if __package__:
        from . import livox_input,livox_guard
    else:
        import livox_input,livox_guard
    if not device_id.strip().isascii() or not device_id.strip().isdigit():
        raise ValueError("Enter the numeric Livox ID from the driver, 0 to 255.")
    feed=livox_input.ROSFeed(topic.strip(),frame.strip(),int(device_id))
    radius=inputs({"r":radius},(("r","Livox veto distance (m)"),))["r"]
    return livox_guard.Interlock(feed,radius,limits)

def main():
    import tkinter as tk
    from tkinter import filedialog,ttk,messagebox
    root=tk.Tk()
    root.title("Raptor Bench 4.5    /    Area search")
    root.minsize(890,675)
    style=ttk.Style(root)
    style.theme_use("clam")
    paper,ink,accent,rust="#f3f6f2","#17363c","#04685a","#963415"
    style.configure(".",background=paper,foreground=ink,font=("TkDefaultFont",10))
    style.configure("TButton",padding=(10,7))
    style.configure("TNotebook.Tab",padding=(17,9))
    style.map("TNotebook.Tab",background=[("selected","#c9e6d9")])
    for key,color in (("Main",accent),("Alert",rust)):
        style.configure(key+".TButton",background=color,foreground="white")
        style.map(key+".TButton",background=[("active",ink),("disabled","#83958e")])
    root.configure(background=paper)
    top=tk.Frame(root,bg=ink,padx=19,pady=13)
    top.pack(fill="x")
    tk.Label(top,text="Area search",bg=ink,fg="white",font=("TkDefaultFont",17,"bold")).pack(side="left")
    tk.Label(top,text="FIXED WING    /    NO PURSUIT",fg="#bde3d5",bg=ink).pack(side="right")
    main=ttk.Frame(root,padding=(16,12))
    main.pack(fill="both",expand=True)
    tabs=ttk.Notebook(main)
    tabs.pack(fill="both",expand=True)
    planner,birds,live,bench=[ttk.Frame(tabs,padding=14) for _ in range(4)]
    for pane,title in zip((planner,birds,live,bench),("1   Build route","2   Find birds","3   Scanner diversions","4   Scanner check")):
        tabs.add(pane,text=title)
    banner=tk.Label(main,text="Offline planning. Opening this window does not connect to any devices.",
                    bg="#e3efe9",fg=ink,anchor="w",justify="left",wraplength=815,padx=10,pady=8)
    banner.pack(fill="x",pady=(10,0))
    def status(text,alarm=False):
        banner.configure(text=text,bg="#ffead5" if alarm else "#e3efe9",fg=rust if alarm else ink)
    state={"template":None,"plan":None,"file":None,"session":None,"building":False,
           "busy":False,"active":False,"verified":False,"closing":False}
    values={k:tk.StringVar() for k,_ in PLAN+LIMITS}
    results=Queue()
    locked=[]
    def label(parent,text,width=340,bold=False):
        ttk.Label(parent,text=text,wraplength=width,justify="left",
                  font=("TkDefaultFont",11,"bold") if bold else ("TkDefaultFont",10)).pack(anchor="w",pady=(2,6))
    def field(parent,title,var):
        line=ttk.Frame(parent)
        line.pack(fill="x",pady=3)
        ttk.Label(line,text=title).pack(side="left")
        e=ttk.Entry(line,textvariable=var,width=11)
        e.pack(side="right")
        locked.append(e)
    def button(parent,title,func,style="TButton",lock=True):
        b=ttk.Button(parent,text=title,command=func,style=style)
        if lock:
            locked.append(b)
        return b
    def warn(exc):
        messagebox.showwarning("Check area search",str(exc),parent=root)
    def read():
        return {k:v.get() for k,v in values.items()}
    def update():
        connected=state["session"] is not None
        for widget in locked:
            widget.configure(state="disabled" if connected or state["building"] else "normal")
        for box in (port_box,sensor_box):
            box.configure(state="disabled" if connected or state["building"] else "readonly")
        save_button.configure(state="normal" if not connected and state["plan"] else "disabled")
        connect.configure(text="Disconnect" if connected else "Connect for checks",
                          state="normal" if (connected or state["file"]) and not state["building"] else "disabled")
        can=connected and not state["busy"] and not state["active"]
        check.configure(state="normal" if can else "disabled")
        approve.configure(state="normal" if can and state["verified"] else "disabled")
        halt.configure(state="normal" if connected else "disabled")
    def draw(*_):
        p=state["plan"]
        area_preview.draw(canvas,p.area if p else None,passes=view_lines(p) if p else (),connected=True)
    def changed(*_):
        reset_fit()
        state.update(plan=None,file=None)
        stats.set("Build to preview the route. No route has been saved.")
        title_live.set("Build and save a search first.")
        draw()
        update()
    def choose():
        file=filedialog.askopenfilename(title="QGroundControl fence with planned home",filetypes=[("QGroundControl","*.plan")])
        if file:
            state["template"]=Path(file)
            selected.set(Path(file).name)
            changed()
    def profile(save):
        try:
            if save:
                p=filedialog.asksaveasfilename(defaultextension=".json",filetypes=[("New settings file","*.json")])
                if p:
                    save_profile(p,read())
                    status("Saved settings only. No area coordinates, camera details or approvals were saved.")
            else:
                p=filedialog.askopenfilename(filetypes=[("Area search settings","*.json")])
                if p:
                    for k,v in load_profile(p).items():
                        values[k].set(v)
                    status("Review all values for this site and aircraft before building.")
        except Exception as exc:
            warn(exc)
    def build():
        if not state["template"]:
            warn("Choose the .plan with a fence and planned home.")
            return
        try:
            data=inputs(read(),PLAN)
        except Exception as exc:
            warn(exc)
            return
        path=state["template"]
        state["building"]=True
        changed()
        status("Checking possible passes, route length, exclusions and turn space…")
        def compute():
            try:
                results.put(search_plan.make(path,**data))
            except Exception as exc:
                results.put(exc)
        threading.Thread(target=compute,daemon=True).start()
    def save():
        p=state["plan"]
        if not p:
            return
        try:
            file=filedialog.asksaveasfilename(defaultextension=".plan",title="New mission for QGroundControl",
                                            filetypes=[("QGroundControl","*.plan")])
            if file:
                state["file"]=p.save(file)
                title_live.set(Path(file).name+"    •    "+summary(p))
                status("Saved a mission. Review launch, flight path, terrain and recovery in QGroundControl before any upload.")
                update()
        except Exception as exc:
            warn(exc)

    left=ttk.Frame(planner)
    left.pack(side="left",fill="y",padx=(0,22))
    right=ttk.Frame(planner)
    right.pack(side="left",fill="both",expand=True)
    selected=tk.StringVar(value="No study area chosen")
    stats=tk.StringVar(value="No route yet.")
    label(left,"Study boundary and aircraft",bold=True)
    button(left,"Open fence and home…",choose).pack(fill="x")
    ttk.Label(left,textvariable=selected,wraplength=322).pack(anchor="w",pady=4)
    for k,t in PLAN:
        field(left,t,values[k])
    buttons=ttk.Frame(left)
    buttons.pack(fill="x",pady=6)
    button(buttons,"Load settings…",lambda:profile(False)).pack(side="left")
    button(buttons,"Save settings…",lambda:profile(True)).pack(side="right")
    button(left,"Build search route",build,"Main.TButton").pack(fill="x",pady=3)
    save_button=button(left,"Save mission for QGroundControl…",save)
    save_button.pack(fill="x",pady=3)
    label(right,"Choose a PX4 fixed-wing .plan with a fence, planned home and no waypoints. "
          "A supported landing pattern is optional. Use tested aircraft settings.",460)
    canvas=tk.Canvas(right,width=485,height=300,highlightthickness=0)
    canvas.pack(fill="both",expand=True)
    canvas.bind("<Configure>",draw)
    ttk.Label(right,textvariable=stats,wraplength=458,justify="left").pack(anchor="w",pady=7)
    label(right,"Arrows show search chords. PX4 rounds turns. Check recovery separately. "
          "The route budget estimates distance and cannot predict battery reserves.",460)

    def launch(script):
        try:
            from importlib.util import find_spec
            if any(find_spec(k) is None for k in ("ultralytics","cv2","PIL","lap")):
                raise ValueError("Choose Setup → Install full from the main window for camera search.")
            subprocess.Popen([sys.executable,str(Path(__file__).with_name(script))],cwd=Path(__file__).parent)
        except Exception as exc:
            warn(exc)
    label(birds,"Search the camera image throughout the mission",720,True)
    label(birds,"Select the model and bird in Camera setup. Save a camera setup file and close that window. "
          "Only use trusted model files. They can run code.",720)
    button(birds,"Camera setup and bird selection…",lambda:launch("station.py"),lock=False).pack(anchor="w",pady=(0,16))
    label(birds,"Open Field recorder, select the saved camera setup and a local results folder, then start recording. "
          "Keep that window open. The recorder starts another search whenever the current track is lost or ambiguous.",720)
    button(birds,"Open field recorder…",lambda:launch("field_recorder.py"),"Main.TButton",False).pack(anchor="w",pady=(0,16))
    label(birds,"What changes when the camera finds a bird?",720,True)
    label(birds,"The recorder logs a new sighting. The aircraft continues the survey. A sighting cannot change speed, "
          "choose a waypoint or initiate a turn. Closing the recorder ends filming and leaves PX4 flying. "
          "The camera must be connected directly to the computer running the recorder.",720)
    label(birds,"Search covers only what enters the camera view. Review sightings in Behaviour journal after recording.",720)

    side=ttk.Frame(live)
    side.pack(side="left",fill="y",padx=(0,20))
    action=ttk.Frame(live)
    action.pack(side="left",fill="both",expand=True)
    title_live=tk.StringVar(value="Build and save a search first.")
    device,scanner,system,directory=[tk.StringVar() for _ in range(4)]
    def ports():
        try:
            names=px4_monitor.ports()
            for box in port_box,sensor_box:
                box.configure(values=names)
                box.set("")
        except Exception as exc:
            warn(exc)
    def folder():
        result=filedialog.askdirectory(title="Save separate scanner event logs")
        if result:
            directory.set(result)
    def toggle():
        if state["session"]:
            state["session"].close()
            return
        p=state["plan"]
        try:
            limits=diversion.Envelope(p.radius_m,p.margin_m,**inputs(read(),LIMITS))
            if not system.get().isdigit() or not 1<=int(system.get())<=245:
                raise ValueError("Enter the PX4 system ID, 1–245.")
            veto=None
            if use_veto.get()=="yes":
                veto=make_interlock(topic.get(),frame.get(),lidar_id.get(),alarm.get(),limits)
            sess=search_watch.Session(device.get(),int(system.get()),scanner.get(),p,state["file"],limits,directory.get(),livox=veto)
            state.update(session=sess,busy=False,active=False,verified=False)
            sess.worker.start()
            update()
            status("Connected tools require independent pilot supervision. No diversion authority yet.")
        except Exception as exc:
            warn(exc)
    def submit(job):
        s=state["session"]
        if not s:
            return
        if job=="approve":
            ok=messagebox.askokcancel("Authorize automatic waypoint changes?",
                "This experimental mode can send real MISSION_SET_CURRENT requests during the loaded survey. "
                "Confirm the tested aircraft limits, unchanged mission and verified full-height 360° scanner. "
                "No guaranteed escape. Keep independent pilot control. Do not use for flight before validation.\n\n"
                + ("Livox veto ENABLED." if s.livox is not None else "Livox veto OFF."),
                default="cancel",parent=root)
            if not ok:
                return
        try:
            s.submit(job)
            state["busy"]=True
            update()
        except Exception as exc:
            warn(exc)
    def stop():
        if state["session"]:
            state["session"].stop()
            status("Diversions stopped. Use independent pilot control. The current mission can continue.",True)

    label(side,"Primary scanner and flight limits",bold=True)
    for k,t in LIMITS:
        field(side,t,values[k])
    field(side,"PX4 system ID",system)
    button(side,"Refresh serial devices",ports).pack(fill="x",pady=5)
    def serial_box(text,var):
        line=ttk.Frame(side)
        line.pack(fill="x",pady=4)
        ttk.Label(line,text=text).pack(side="left")
        box=ttk.Combobox(line,textvariable=var,state="readonly",width=22)
        box.pack(side="right")
        return box
    port_box=serial_box("PX4 port",device)
    sensor_box=serial_box("Scanner port",scanner)
    button(side,"Event log folder…",folder).pack(fill="x",pady=3)
    ttk.Label(side,textvariable=directory,wraplength=310).pack(anchor="w")
    connect=button(side,"Connect for checks",toggle,lock=False)
    connect.pack(fill="x",pady=4)
    ttk.Label(action,textvariable=title_live,wraplength=460).pack(anchor="w",pady=(0,6))
    label(action,"Real flight requests  •  Bench testing only",460,True)
    label(action,"Use an independent 360° volume scanner with a validated MAVLink output. "
          "A webcam or single laser plane cannot clear a turn. The pilot controls launch and takeover.",455)
    check=button(action,"Check onboard route and fence while disarmed",lambda:submit("inspect"),lock=False)
    check.pack(fill="x",pady=3)
    approve=button(action,"Authorize diversions during Mission…",lambda:submit("approve"),"Main.TButton",False)
    approve.pack(fill="x",pady=3)
    halt=button(action,"Stop automatic requests",stop,"Alert.TButton",False)
    halt.pack(fill="x",pady=3)
    telemetry=tk.StringVar(value="Scanner disconnected")
    ttk.Label(action,textvariable=telemetry,wraplength=460).pack(anchor="w",pady=5)
    live_note=tk.StringVar()
    ttk.Label(action,textvariable=live_note,wraplength=440).pack(anchor="w",pady=3)
    history=tk.Text(action,height=4,width=42,wrap="word",state="disabled",font=("TkDefaultFont",9))
    history.pack(fill="both",expand=True)
    # Only the primary, separately validated serial volume scan can propose
    # a diversion. Livox can cancel it. The offline range entry has no link
    # to either sensor or to the controller's actual configured range.
    fit_box=ttk.Frame(bench)
    fit_box.pack(side="left",fill="both",expand=True,padx=(0,24))
    livox_box=ttk.Frame(bench)
    livox_box.pack(side="left",fill="both",expand=True)
    reach=tk.StringVar(value="45")
    result_fit=tk.StringVar()
    topic=tk.StringVar(value="/livox/lidar")
    frame,lidar_id,alarm=[tk.StringVar() for _ in range(3)]
    use_veto=tk.StringVar(value="no")
    def reset_fit(*_):
        result_fit.set("Build a route, enter the four limits in tab 3 and check again.")
    def calculate():
        try:
            fit=scanner_fit(state["plan"],read(),reach.get())
            result_fit.set(fit.message)
        except Exception as exc:
            result_fit.set(str(exc))
    def live_view():
        try:
            script=Path(__file__).resolve().with_name("livox_panel.py")
            subprocess.Popen([sys.executable,str(script)],cwd=script.parent)
        except Exception as exc:
            warn(exc)
    def veto_note(*_):
        live_note.set("Livox veto enabled in tab 4. Primary scanner still required."
                      if use_veto.get()=="yes" else "Livox veto off. See tab 4 for setup.")
    label(fit_box,"Can this scanner see far enough?",365,True)
    label(fit_box,"Start with the sensor’s range on dark surfaces. Replace it with measured range in your conditions when available. This check is offline.",368)
    field(fit_box,"Usable range (m)",reach)
    button(fit_box,"Check this route",calculate,"Main.TButton").pack(fill="x",pady=7)
    ttk.Label(fit_box,textvariable=result_fit,wraplength=367,justify="left",
              foreground=rust).pack(anchor="w",pady=(5,16))
    label(fit_box,"Mid-360L  /  Bench candidate",367,True)
    label(fit_box,"45 m typical at 10% reflectivity. 245 g before mounting. 65 × 65 × 63 mm. 4.2 W listed. The 360° view extends only 10° down and 34° up.",367)
    label(fit_box,"Missing echoes tell us nothing about clearance. Livox alone cannot authorize turns.",367)
    label(livox_box,"Inspect a Livox sensor",370,True)
    label(livox_box,"Use a local ROS 2 driver with the Livox CustomMsg format. The monitor has its own connection and sends no commands.",370)
    button(livox_box,"Open live Livox monitor…",live_view).pack(fill="x",pady=(4,16))
    label(livox_box,"Optional extra check for tab 3",370,True)
    label(livox_box,"A nearby return or feed failure stops new automatic requests. The aircraft may continue on its last path. The pilot takes over.",370)
    for title,var in (("ROS 2 topic",topic),("Exact frame name",frame),("Device ID (0–255)",lidar_id),("Veto distance (m)",alarm)):
        line=ttk.Frame(livox_box)
        line.pack(fill="x",pady=3)
        ttk.Label(line,text=title).pack(side="left")
        e=ttk.Entry(line,textvariable=var,width=20)
        e.pack(side="right")
        locked.append(e)
    enable=ttk.Checkbutton(livox_box,text="Use Livox to block diversions",variable=use_veto,
                           onvalue="yes",offvalue="no")
    enable.pack(anchor="w",pady=(10,5))
    locked.append(enable)
    label(livox_box,"Set before connecting in tab 3. Scanner details and permissions are never saved.",370)
    use_veto.trace_add("write",veto_note)
    veto_note()
    reach.trace_add("write",reset_fit)
    for k,_ in LIMITS:
        values[k].trace_add("write",reset_fit)
    reset_fit()

    def poll():
        if not results.empty():
            result=results.get()
            state["building"]=False
            if isinstance(result,Exception):
                status(str(result),True)
            else:
                state["plan"]=result
                stats.set(summary(result))
                draw()
                status("Review omitted passes and turn space before saving. Real launch and recovery paths may differ.")
            update()
        s=state["session"]
        if s:
            s.panel_seen=time.monotonic()
            while True:
                try:
                    kind,data=s.events.get_nowait()
                except Empty:
                    break
                if kind=="closed":
                    state.update(session=None,verified=False,active=False,busy=False)
                    telemetry.set("Scanner disconnected")
                    if state["closing"]:
                        root.destroy()
                        return
                    status("Disconnected. No further requests. Check actual PX4 mode independently.",True)
                if kind=="state":
                    msg,sensor,seq,state["active"],state["verified"]=data
                    telemetry.set(f"Item {seq}    •    {sensor}")
                    status(("Authorized    •    " if state["active"] else "Off    •    ")+msg,
                           msg.startswith(("PILOT","No authorization")))
                if kind=="done":
                    state["busy"]=False
                if kind in ("note","fatal"):
                    history.configure(state="normal")
                    history.insert("end",data+"\n")
                    history.see("end")
                    history.configure(state="disabled")
                    if kind=="fatal" or data.startswith("PILOT"):
                        root.bell()
                        status(data,True)
                update()
        root.after(100,poll)
    def close():
        if state["session"]:
            state["closing"]=True
            state["session"].close()
        else:
            root.destroy()
    for k,_ in PLAN:
        values[k].trace_add("write",changed)
    root.protocol("WM_DELETE_WINDOW",close)
    update()
    poll()
    root.mainloop()

if __name__=="__main__":
    main()
