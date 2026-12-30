"""Desktop panel for a single pilot-supervised research session.

Opening this window or a saved station does not access a device or load
model weights. Pilot control is the default even after opening a template.
"""
from __future__ import annotations

from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import subprocess
import sys

if __package__:
    from . import bird_stream, field_area, px4_monitor, station_preset
else:
    import bird_stream, field_area, px4_monitor, station_preset


def _picker(parent, busy):
    if __package__:
        from .model_picker import ModelPicker
    else:
        from model_picker import ModelPicker
    return ModelPicker(parent, busy)


def _runway():
    if __package__:
        from . import runway_plan
    else:
        import runway_plan
    return runway_plan


def _hand_launch():
    if __package__:
        from . import field_plan
    else:
        import field_plan
    return field_plan


def _guidance():
    if __package__:
        from . import local_guidance
    else:
        import local_guidance
    return local_guidance


def _run(*args, **kwargs):
    if __package__:
        from .integrated_session import Run
    else:
        from integrated_session import Run
    return Run(*args, **kwargs)


def _number(text, label):
    try:
        value = float(text.strip().replace(",","."))
        if math.isfinite(value):
            return value
    except (ValueError,TypeError,AttributeError,OverflowError):
        pass
    raise ValueError(f"Enter a number for {label}.")


def _identifier(text, low, high, name):
    text = text.strip()
    if not text.isascii() or not text.isdigit() or len(text)>3 or not low<=int(text)<=high:
        raise ValueError(f"Enter the {name} from {low} to {high}.")
    return int(text)


def read_limits(raw):
    guidance = _guidance()
    if not isinstance(raw,dict) or set(raw)!={k for k,_ in guidance.FIELDS}:
        raise ValueError("Choose a complete integrated survey limits file.")
    values = {}
    for key,title in guidance.FIELDS:
        value = _number(raw[key],title)
        if key not in ("low_amsl","survey_amsl","high_amsl") and value<=0:
            raise ValueError(f"{title} must be positive.")
        values[key]=value
    return guidance.Limits(**values)


def save_limits(path, raw):
    read_limits(raw)
    with Path(path).open("x", encoding="utf-8") as file:
        json.dump({key:_number(value,key) for key,value in raw.items()}, file,
                  allow_nan=False, indent=2)


def load_limits(path):
    def unique(pairs):
        values = dict(pairs)
        if len(values)!=len(pairs):
            raise ValueError("The limits file contains repeated settings.")
        return values
    with Path(path).open("rb") as file:
        data = file.read(16385)
    if len(data)>16384:
        raise ValueError("Choose a small numeric limits file.")
    values = json.loads(data,object_pairs_hook=unique)
    if not isinstance(values,dict) or any(type(v) not in (int,float) for v in values.values()):
        raise ValueError("Choose numeric integrated survey limits only.")
    raw = {k:str(v) for k,v in values.items()}
    read_limits(raw)
    return raw


def _checked_camera(reviewed, path, desired, minimum, selection=None):
    if reviewed is None or not path:
        raise ValueError("Choose a saved camera profile in Equipment.")
    if bird_stream.load(path)!=reviewed:
        raise ValueError("The camera setup changed. Choose it again and verify the bird.")
    chosen = selection if selection is not None else reviewed.selection
    return replace(reviewed, selection=chosen, detector=chosen.path,
                   desired=_number(desired,"desired distance"),
                   minimum=_number(minimum,"minimum distance"))


def _site(raw, fence, limits, *, hand=False):
    profile = _hand_launch() if hand else _runway()
    options = {}
    if hand:
        raw = dict(raw)
        terrain = raw.pop("terrain_glide",False)
        if type(terrain) is not bool:
            raise ValueError("Check the terrain-relative glide selection.")
        options["terrain_glide"] = terrain
    if set(raw)!={k for k,_ in profile.FIELDS}:
        raise ValueError("Enter the tested launch and landing parameters for this mode.")
    site = profile.Site(**{k:_number(raw[k],title) for k,title in profile.FIELDS},**options)
    site.check(limits)
    plan = profile.load(fence,field_area.load_area(fence),limits,site)
    return site,plan


def _inputs(camera, values, raw, selection, files, automatic, *, hand=False):
    cfg = _checked_camera(camera, values["camera"], values["desired"], values["minimum"], selection)
    if not values["fence"] or not values["output"] or not values["bridge"]:
        raise ValueError("Choose a study fence, recording folder and installed PX4 bridge.")
    if not values["port"].strip():
        raise ValueError("Select the serial port for the disarmed PX4.")
    if not values["frame"].strip() or not values["topic"].strip():
        raise ValueError("Set the exact Livox topic and frame name.")
    fence,output,bridge = (Path(values[k]).resolve(strict=True) for k in ("fence","output","bridge"))
    if not output.is_dir() or not bridge.is_file() or not os.access(bridge,os.X_OK):
        raise ValueError("Choose an existing results folder and an executable bridge file.")
    if files is not None:
        station_preset.verify(values,camera,files)
    limits = read_limits(raw)
    site = _site(automatic,fence,limits,hand=hand)[0] if automatic is not None else None
    args = (limits, fence, cfg, output, values["port"].strip(),
            _identifier(values["sysid"],1,245,"PX4 system ID"),
            values["topic"].strip(),values["frame"].strip(),
            _identifier(values["lidar_id"],0,255,"Livox ID"),bridge)
    return args,site


def create_session(camera, values, raw, *, trusted, surveyed, selection=None,
                   files=None, automatic=None, runway_clear=False, hand=False,
                   field_clear=False, launch_ready=False):
    if trusted is not True or surveyed is not True:
        raise ValueError("Confirm the selected bird, trusted files and surveyed area first.")
    if hand:
        if automatic is None or field_clear is not True or launch_ready is not True:
            raise ValueError("Confirm the hand-launch hardware, RC pilot and surveyed recovery area.")
    elif automatic is not None and runway_clear is not True:
        raise ValueError("Confirm the runway is clear and the recovery area has been surveyed.")
    args,site = _inputs(camera, values, raw, selection, files, automatic,hand=hand)
    if site is not None:
        return _run(*args,trusted=True,surveyed=True,automatic=site)
    return _run(*args,trusted=True,surveyed=True)


def main():
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    root = tk.Tk()
    root.title("Raptor Bench   /   Integrated survey")
    root.minsize(890,655)
    ink,green,paper,rust = "#17363c","#01695b","#f3f6f2","#913811"
    root.configure(background=paper)
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".",background=paper,foreground=ink,font=("TkDefaultFont",10))
    style.configure("TButton",padding=(10,6))
    style.configure("TNotebook.Tab",padding=(15,8))
    style.map("TNotebook.Tab",background=[("selected","#c9e6d9")])
    for key,colour in (("Main",green),("Stop",rust)):
        style.configure(key+".TButton",background=colour,foreground="white")
        style.map(key+".TButton",background=[("active",ink),("disabled","#748681")])
    head = tk.Frame(root,bg=ink,padx=16,pady=12)
    head.pack(fill="x")
    tk.Label(head,text="Integrated survey",font=("TkDefaultFont",16,"bold"),
             fg="white",bg=ink).pack(side="left")
    tk.Label(head,text="EXPERIMENTAL    /    REAL PX4 CONTROL",fg="#ffdda5",bg=ink).pack(side="right")
    main_area = ttk.Frame(root,padding=(15,10))
    main_area.pack(fill="both",expand=True)
    # Reserve room for Stop and status even when a long file name wraps.
    footer = ttk.Frame(main_area)
    footer.pack(side="bottom",fill="x")
    tabs = ttk.Notebook(main_area)
    tabs.pack(fill="both",expand=True)
    field,hardware,limits,runway,hand_tab = [ttk.Frame(tabs,padding=13) for _ in range(5)]
    for pane,title in ((field,"Field"),(hardware,"Equipment"),(limits,"Tested limits"),
                       (runway,"Runway"),(hand_tab,"Hand launch")):
        tabs.add(pane,text=title)
    locked = []
    fields = _guidance().FIELDS
    site_fields = _runway().FIELDS
    hand_fields = _hand_launch().FIELDS
    numeric = {k:tk.StringVar() for k,_ in fields}
    site = {k:tk.StringVar() for k,_ in site_fields}
    hand_site = {k:tk.StringVar() for k,_ in hand_fields}
    terrain_glide = tk.BooleanVar(value=False)
    values = {k:tk.StringVar() for k in station_preset.FIELDS}
    values["topic"].set("/livox/lidar")
    area = tk.StringVar(value="No study plan selected")
    overview = tk.StringVar()
    mode = tk.StringVar(value="pilot")
    instructions = tk.StringVar()
    status = tk.StringVar(value="Open a station, or set up equipment and limits for the first visit.")
    trust = tk.BooleanVar(value=False)
    surveyed = tk.BooleanVar(value=False)
    clear = tk.BooleanVar(value=False)
    launch_ready = tk.BooleanVar(value=False)
    camera = session = None
    prepared = finishing = stopping = closing = busy = False
    files = {}

    def label(pane,text,*,heading=False,width=385,colour=ink):
        ttk.Label(pane,text=text,foreground=colour,wraplength=width,justify="left",
                  font=("TkDefaultFont",11,"bold") if heading else ("TkDefaultFont",10)).pack(
                      anchor="w",pady=(3,6))

    def display(pane,var,colour=green):
        ttk.Label(pane,textvariable=var,wraplength=386,justify="left",
                  foreground=colour).pack(anchor="w",pady=(2,7))

    def button(pane,text,cmd,*,inline=False):
        b=ttk.Button(pane,text=text,command=cmd)
        if inline:
            b.pack(side="left",padx=(0,6),pady=3)
        else:
            b.pack(fill="x",pady=3)
        locked.append(b)
        return b

    def sides(pane):
        panels = [ttk.Frame(pane) for _ in range(2)]
        for panel in panels:
            panel.pack(side="left",anchor="n",fill="both",expand=True,padx=(2,16))
        return panels

    def entry(pane,title,var,width=12):
        line=ttk.Frame(pane)
        line.pack(fill="x",pady=2)
        ttk.Label(line,text=title,wraplength=271).pack(side="left")
        e=ttk.Entry(line,textvariable=var,width=width)
        e.pack(side="right")
        locked.append(e)

    def inputs(pane,rows,variables):
        grid=ttk.Frame(pane)
        grid.pack(fill="x")
        columns=sides(grid)
        half=(len(rows)+1)//2
        for i,(k,title) in enumerate(rows):
            entry(columns[i//half],title,variables[k],width=9)

    def warn(exc):
        messagebox.showwarning("Check integrated survey",str(exc),parent=root)

    def current(group):
        return {key:var.get() for key,var in group.items()}

    def automatic():
        return mode.get() in ("automatic","hand")

    def by_hand():
        return mode.get()=="hand"

    def site_values(hand):
        if hand:
            return current(hand_site) | {"terrain_glide":terrain_glide.get()}
        return current(site)

    def site_approval():
        if not by_hand():
            return runway_text
        if terrain_glide.get():
            return ("The launch, landing patch and go-around are clear. I verified level ground and "
                    "reliable height measurements above it along the full final approach.")
        return hand_text

    def reset_approvals(*_):
        trust.set(False)
        surveyed.set(False)
        clear.set(False)
        launch_ready.set(False)

    def changed(*_):
        reset_approvals()
        site_check.configure(text=site_approval())
        duration = numeric["duration_s"].get() or "—"
        port = values["port"].get() or "No PX4 port"
        plan = Path(values["fence"].get()).name or "No plan"
        overview.set(f"{plan}   ·   {port}\nActive survey limit   {duration} s")

    def change_model(busy_loading):
        nonlocal busy
        busy = busy_loading
        reset_approvals()
        update()

    def choose(key):
        nonlocal camera
        if key=="output":
            path=filedialog.askdirectory(parent=root,title="Existing local results folder")
        else:
            types={"camera":("Camera profile","*.json"),"fence":("QGroundControl plan","*.plan"),
                   "bridge":("Installed bridge executable","*")}
            path=filedialog.askopenfilename(parent=root,title=types[key][0],filetypes=[types[key]])
        if not path:
            return
        reset_approvals()
        try:
            path=Path(path).resolve(strict=True)
            pins={} if key=="output" else {key:station_preset.fingerprint(path)}
            if key=="camera":
                cfg=bird_stream.load(path)
                pins["calibration"]=station_preset.fingerprint(cfg.calibration)
                picker.restore(cfg.detector,cfg.selection)
                values["desired"].set(str(cfg.desired))
                values["minimum"].set(str(cfg.minimum))
                camera=cfg
            elif key=="fence":
                description=field_area.load_area(path).describe()
                terrain_glide.set(False)
                area.set(description)
            files.update(pins)
            values[key].set(str(path))
        except Exception as exc:
            warn(exc)

    def setup():
        try:
            script=Path(__file__).resolve().with_name("station.py")
            subprocess.Popen([sys.executable,str(script)],cwd=script.parent)
        except Exception as exc:
            warn(exc)

    def refresh():
        try:
            values["port"].set("")
            ports=px4_monitor.ports()
            serial.configure(values=ports)
            if not ports:
                status.set("No serial devices found. Check the link and refresh.")
        except Exception as exc:
            warn(exc)

    def preview(hand=False):
        try:
            path=values["fence"].get()
            if not path or files.get("fence")!=station_preset.fingerprint(path):
                raise ValueError("Select the current QGroundControl plan on Field.")
            _,plan=_site(site_values(hand),path,
                         read_limits(current(numeric)),hand=hand)
            report=plan.report
            if hand:
                expected=2 if terrain_glide.get() else 1
                report+=(f"\n\nRequired PX4 settings are FW_LND_USETER = {expected} and FW_LND_ABORT = 3. "
                         "This local check does not connect to PX4. Start checks both values without changing them.")
            messagebox.showinfo("Local plan check",report,parent=root)
        except Exception as exc:
            warn(exc)

    def build_field():
        if session is not None or busy:
            return
        reset_approvals()
        try:
            if __package__:
                from . import site_builder
            else:
                import site_builder
            choice=site_builder.show(root,source=values["fence"].get(),
                                     limits=current(numeric),site=site_values(True))
            if choice is None or session is not None or busy:
                return
            path,draft=choice
            fingerprint=station_preset.fingerprint(path)
            if fingerprint!=draft.digest:
                raise ValueError("The exported field plan changed. Review it again.")
            mode.set("pilot")
            files["fence"]=fingerprint
            values["fence"].set(str(path))
            for group,data in ((numeric,draft.settings.limits),(hand_site,draft.settings.field)):
                for key,var in group.items():
                    var.set(str(getattr(data,key)))
            terrain_glide.set(draft.settings.field.terrain_glide)
            area.set(draft.area.describe())
            change_mode()
            status.set("New local plan selected. Pilot mode selected. Review and upload separately in QGroundControl.")
        except Exception as exc:
            warn(exc)

    def profile(save):
        try:
            opts=dict(parent=root,filetypes=[("Survey limits","*.json")])
            if save:
                read_limits(current(numeric))
                path=filedialog.asksaveasfilename(defaultextension=".json",**opts)
                if path:
                    save_limits(path,current(numeric))
                    status.set("Saved numeric limits only.")
            else:
                path=filedialog.askopenfilename(**opts)
                if path:
                    for key,v in load_limits(path).items():
                        numeric[key].set(v)
                    status.set("Review the loaded limits for this aircraft and site.")
        except Exception as exc:
            warn(exc)

    def template(save):
        nonlocal camera
        if session is not None or busy:
            return
        try:
            opts=dict(parent=root,filetypes=[("Station template","*.json")])
            if save:
                bird=picker.selection()
                v=current(values)
                # When a saved station was opened into Pilot mode, retain
                # its site data without selecting an automatic workflow.
                runway_values=any(s.strip() for s in current(site).values())
                hand_values=any(s.strip() for s in current(hand_site).values())
                if not automatic() and runway_values and hand_values:
                    raise ValueError("Choose Hand + belly or Automatic runway to save its settings.")
                hand=by_hand() or (not automatic() and hand_values)
                chosen=site_values(hand) if automatic() or hand_values or runway_values else None
                args,parameters=_inputs(camera,v,current(numeric),bird,files,
                                        chosen,hand=hand)
                path=filedialog.asksaveasfilename(defaultextension=".json",**opts)
                if path:
                    station_preset.save(path,v,files,bird,args[0],
                                        **{"field" if hand else "runway":parameters})
                    status.set("Private station saved. Keep local paths private. Approvals and flight mode reset on load.")
                return
            path=filedialog.askopenfilename(**opts)
            if not path:
                return
            reset_approvals()
            saved=station_preset.load(path)
            description=field_area.load_area(saved.settings["fence"]).describe()
            picker.restore(saved.bird.path,saved.bird)
            mode.set("pilot")
            camera=saved.camera
            files.clear()
            files.update(saved.files)
            serial.configure(values=[saved.settings["port"]])
            for group,data in ((values,saved.settings),(numeric,asdict(saved.limits)),
                               (site,asdict(saved.runway) if saved.runway else {}),
                               (hand_site,asdict(saved.field) if saved.field else {})):
                for key,var in group.items():
                    var.set(str(data.get(key,"")))
            terrain_glide.set(saved.field.terrain_glide if saved.field else False)
            area.set(description)
            change_mode()
            tabs.select(field)
            kind = "Hand launch" if saved.field else ("Runway" if saved.runway else "Pilot")
            status.set(f"{kind} station opened. Review the equipment, plan and bird. Pilot mode selected.")
        except Exception as exc:
            warn(exc)

    left,right=sides(field)
    tools=ttk.Frame(left)
    tools.pack(fill="x",pady=(0,5))
    button(tools,"Open station…",lambda:template(False),inline=True)
    button(tools,"Save station as…",lambda:template(True),inline=True)
    label(left,"Study bird",heading=True)
    picker=_picker(left,change_model)
    picker.pack(fill="x",pady=(0,6))
    # Watch both user and programmatic changes, including edits to the list.
    picker_names=[]
    for combo in (picker.model,picker.bird):
        text=tk.StringVar(value=combo.get())
        combo.configure(textvariable=text)
        text.trace_add("write",reset_approvals)
        picker_names.append(text)
    entry(left,"Desired distance (m)",values["desired"])
    entry(left,"Minimum distance (m)",values["minimum"])
    button(left,"Choose QGroundControl plan…",lambda:choose("fence"))
    display(left,overview)
    display(left,area)

    label(right,"Launch and landing",heading=True)
    modes=ttk.Frame(right)
    modes.pack(fill="x",pady=3)
    for name,key in (("Pilot","pilot"),("Automatic runway","automatic"),("Hand + belly","hand")):
        option=ttk.Radiobutton(modes,text=name,value=key,variable=mode,command=lambda:change_mode())
        option.pack(side="left",padx=(0,10))
        locked.append(option)
    display(right,instructions,colour=rust)
    label(right,"Confirm for this session",heading=True)
    runway_text="The runway is clear. I surveyed the entire flight and recovery area, including departure, landing and go-around. All are clear."
    hand_text="I surveyed the launch corridor, approach, belly-landing patch and go-around. All are clear."
    approvals=[]
    for var,text in (
            (trust,"I verified the equipment, trusted model and bridge, and confirmed the selected label is a bird."),
            (surveyed,"I surveyed the full altitude band inside the fence. It is clear of fixed obstacles outside mapped exclusions."),
            (clear,runway_text),
            (launch_ready,"The RC pilot is ready. This aircraft has tested propeller-safe hand-launch and belly-landing hardware.")):
        b=tk.Checkbutton(right,text=text,variable=var,justify="left",anchor="w",
                         wraplength=355,bg=paper,fg=ink,activebackground=paper,
                         font=("TkDefaultFont",10))
        b.pack(fill="x",pady=2)
        locked.append(b)
        approvals.append(b)
    site_check,hand_check=approvals[-2:]

    left,right=sides(hardware)
    label(left,"Camera and recording",heading=True)
    label(left,"Use Camera setup to save a calibrated forward stereo profile with your initial bird and distances. Close it before starting.")
    button(left,"Open Camera setup…",setup)
    button(left,"Load camera profile…",lambda:choose("camera"))
    display(left,values["camera"])
    button(left,"Choose recording and log folder…",lambda:choose("output"))
    display(left,values["output"])
    label(left,"Study plan",heading=True)
    display(left,values["fence"])
    label(left,"Use one control panel at a time. The camera records during the session.",colour=rust)

    label(right,"Disarmed PX4   /   115200 baud",heading=True)
    button(right,"Refresh serial devices",refresh)
    serial=ttk.Combobox(right,textvariable=values["port"],state="readonly",width=28)
    serial.pack(fill="x",pady=4)
    entry(right,"PX4 system ID",values["sysid"])
    button(right,"Choose installed PX4 bridge…",lambda:choose("bridge"))
    display(right,values["bridge"])
    label(right,"Livox ROS 2 input",heading=True)
    entry(right,"Topic",values["topic"],22)
    entry(right,"Frame name",values["frame"],22)
    entry(right,"Device ID",values["lidar_id"])

    label(limits,"Use measured aircraft and sensor limits. No flight values are preselected.",width=795,heading=True)
    inputs(limits,fields,numeric)
    tools=ttk.Frame(limits)
    tools.pack(fill="x",pady=5)
    button(tools,"Load limits…",lambda:profile(False),inline=True)
    button(tools,"Save limits as…",lambda:profile(True),inline=True)
    label(limits,"The inner radius must match the verified map of fixed obstructions around the aircraft.",width=790)

    label(runway,"Automatic runway flight only",width=795,heading=True)
    label(runway,"Use one convex fence without exclusions and a matching runway mission in the same QGroundControl plan. Planned home marks the runway start. Verify the entire flight volume is clear.",width=795)
    inputs(runway,site_fields,site)
    label(runway,"Choose the plan on Field. Set the return threshold above battery reserve. The active survey time excludes launch and recovery.",width=795)
    button(runway,"Check local runway plan",preview)

    label(hand_tab,"Hand launch and automatic belly landing",width=795,heading=True)
    label(hand_tab,"Planned home marks the hand-launch point. Survey the landing patch separately. Check the measured launch trigger, motor delay and automatic disarm time against PX4.",width=795)
    inputs(hand_tab,hand_fields,hand_site)
    glide=ttk.Checkbutton(hand_tab,text="Use terrain-relative glide over a surveyed level final approach",
                          variable=terrain_glide)
    glide.pack(anchor="w",pady=(5,0))
    locked.append(glide)
    label(hand_tab,"PX4 must already have FW_LND_USETER = 2 when checked or 1 for flare only when unchecked. "
          "Both require FW_LND_ABORT = 3. Raptor Bench reads these settings without changing them.",width=795)
    tools=ttk.Frame(hand_tab)
    tools.pack(fill="x")
    button(tools,"Build hand-launch plan…",build_field,inline=True)
    button(tools,"Check local hand-launch plan",lambda:preview(True),inline=True)

    for var in (*values.values(),*numeric.values(),*site.values(),*hand_site.values(),terrain_glide):
        var.trace_add("write",changed)

    banner=tk.Label(footer,textvariable=status,wraplength=834,anchor="w",justify="left",
                    bg="#e1efe9",fg=ink,padx=10,pady=7,font=("TkDefaultFont",10,"bold"))
    banner.pack(fill="x",pady=(8,4))
    commands=ttk.Frame(footer)
    commands.pack(fill="x",pady=(0,4))
    label(footer,"Use the RC switch for pilot takeover. Stop ends app output. The aircraft can keep flying.",width=830,colour=rust)

    def can_prepare():
        return (not automatic() and session is not None and not stopping and not prepared and
                not session.done.is_set() and session.ready.is_set() and
                not session.prepared.is_set())

    def can_finish():
        return (automatic() and session is not None and not stopping and not finishing and
                not session.done.is_set() and session.can_finish.is_set())

    def controls():
        prepare.configure(state="normal" if can_prepare() else "disabled")
        finish.configure(state="normal" if can_finish() else "disabled")

    def approved():
        return (all(var.get() is True for var in (trust,surveyed,clear)) and
                (not by_hand() or launch_ready.get() is True))

    def refresh_launch(*_):
        enabled=session is None and not busy and automatic() and approved()
        launch.configure(state="normal" if enabled and not by_hand() else "disabled")
        arm_hand.configure(state="normal" if enabled and by_hand() else "disabled")

    def update():
        active=session is not None
        enabled=not active and not busy
        for widget in locked:
            widget.configure(state="normal" if enabled else "disabled")
        serial.configure(state="readonly" if enabled else "disabled")
        picker.set_enabled(enabled)
        connect.configure(state="normal" if enabled and not automatic() else "disabled")
        refresh_launch()
        halt.configure(state="normal" if active and not stopping else "disabled")
        controls()

    def change_mode():
        reset_approvals()
        for item in (connect,prepare,launch,arm_hand,finish,halt):
            item.pack_forget()
        site_check.pack_forget()
        hand_check.pack_forget()
        if automatic():
            site_check.configure(text=site_approval())
            site_check.pack(fill="x",pady=2)
            if by_hand():
                instructions.set("Start arms PX4 for hand-launch detection after checks. Acceleration can start the motor. The survey and belly landing are automatic.")
                hand_check.pack(fill="x",pady=2)
                row=(arm_hand,finish,halt)
            else:
                instructions.set("Start authorizes PX4 to arm, take off, survey and land automatically after checks. No further launch prompt. Finish & land requests early recovery.")
                row=(launch,finish,halt)
        else:
            instructions.set("Connect while disarmed. The pilot launches. Once airborne, prepare control and wait for readiness before selecting RaptorBench by RC. The pilot takes over to land.")
            row=(connect,prepare,halt)
        for item in row:
            item.pack(side="left",fill="x",expand=True,padx=3)
        update()

    def start(request="pilot"):
        nonlocal session,prepared,stopping,finishing
        if session is not None or busy or mode.get()!=request or (automatic() and not approved()):
            return
        job=None
        try:
            params=site_values(by_hand()) if automatic() else None
            job=create_session(camera,current(values),current(numeric),selection=picker.selection(),
                               files=files,trusted=trust.get(),surveyed=surveyed.get(),
                               automatic=params,hand=by_hand(),launch_ready=launch_ready.get(),
                               runway_clear=clear.get() and not by_hand(),
                               field_clear=clear.get() and by_hand())
            job.start()
        except Exception as exc:
            if job is not None:
                job.stop()
            reset_approvals()
            warn(exc)
            return
        session=job
        prepared=stopping=finishing=False
        banner.configure(bg="#e1efe9",fg=ink)
        status.set("Launch detection requested. Acceleration can start the motor." if by_hand() else
                   "Automatic flight requested. Keep the runway clear." if automatic() else
                   "Connecting. Keep PX4 disarmed during checks.")
        update()

    def authorize():
        nonlocal prepared
        if not can_prepare():
            return
        try:
            session.prepare()
            prepared=True
            update()
        except Exception as exc:
            status.set(str(exc))

    def recover():
        nonlocal finishing
        if not can_finish():
            return
        try:
            session.finish()
            finishing=True
            status.set("Early recovery requested. Verify PX4 mode independently.")
            controls()
        except Exception as exc:
            status.set(str(exc))

    def stop():
        nonlocal stopping
        if session is None or stopping:
            return
        stopping=True
        session.stop()
        status.set("Stop requested. Pilot verify the actual PX4 mode independently.")
        update()

    def poll():
        nonlocal session
        if session is not None:
            try:
                result=session.poll()
                if result:
                    status.set(result)
                controls()
            except Exception as exc:
                stop()
                status.set("Pilot take over. "+str(exc))
            if session.done.is_set():
                final=status.get()
                session=None
                mode.set("pilot")
                change_mode()
                if closing:
                    root.destroy()
                    return
                banner.configure(bg="#feead4",fg=rust)
                status.set("Session ended. "+final)
        root.after(100,poll)

    def close():
        nonlocal closing
        if session is None:
            root.destroy()
        else:
            closing=True
            stop()

    connect=ttk.Button(commands,text="Connect while disarmed",command=start,style="Main.TButton")
    prepare=ttk.Button(commands,text="Prepare airborne control",command=authorize)
    launch=ttk.Button(commands,text="Start  ·  Arm and fly",command=lambda:start("automatic"),style="Main.TButton")
    arm_hand=ttk.Button(commands,text="Start  ·  Arm launch detection",command=lambda:start("hand"),style="Main.TButton")
    finish=ttk.Button(commands,text="Finish & land",command=recover)
    halt=ttk.Button(commands,text="Stop session",command=stop,style="Stop.TButton")
    for var in (trust,surveyed,clear,launch_ready):
        var.trace_add("write",refresh_launch)
    root.protocol("WM_DELETE_WINDOW",close)
    changed()
    change_mode()
    poll()
    root.mainloop()


if __name__=="__main__":
    main()
