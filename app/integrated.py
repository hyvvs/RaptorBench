"""Desktop panel for a single pilot-supervised research session.

Opening this window does not access a device or load model weights. Numeric
settings never save paths, sensor IDs, credentials or session approvals.
"""
from __future__ import annotations

from dataclasses import replace
import json
import math
import os
from pathlib import Path
import subprocess
import sys

if __package__:
    from . import bird_stream, field_area, px4_monitor
else:
    import bird_stream, field_area, px4_monitor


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


def _checked_camera(reviewed, path, desired, minimum):
    if reviewed is None or not path:
        raise ValueError("Choose a saved camera profile in Study.")
    if bird_stream.load(path)!=reviewed:
        raise ValueError("The camera setup changed. Choose it again and verify the bird.")
    return replace(reviewed, desired=_number(desired,"desired distance"),
                   minimum=_number(minimum,"minimum distance"))


def create_session(camera, values, raw, *, trusted, surveyed):
    if trusted is not True or surveyed is not True:
        raise ValueError("Confirm the selected bird, trusted files and surveyed area first.")
    cfg = _checked_camera(camera, values["camera"], values["desired"], values["minimum"])
    if not values["fence"] or not values["output"] or not values["bridge"]:
        raise ValueError("Choose a study fence, recording folder and installed PX4 bridge.")
    if not values["port"].strip():
        raise ValueError("Select the serial port for the disarmed PX4.")
    if not values["frame"].strip() or not values["topic"].strip():
        raise ValueError("Set the exact Livox topic and frame name.")
    fence,output,bridge = (Path(values[k]).resolve(strict=True) for k in ("fence","output","bridge"))
    if not output.is_dir() or not bridge.is_file() or not os.access(bridge,os.X_OK):
        raise ValueError("Choose an existing results folder and an executable bridge file.")
    return _run(read_limits(raw), fence, cfg, output, values["port"].strip(),
                _identifier(values["sysid"],1,245,"PX4 system ID"),
                values["topic"].strip(),values["frame"].strip(),
                _identifier(values["lidar_id"],0,255,"Livox ID"),bridge,
                trusted=True,surveyed=True)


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
    study,limits,hardware = [ttk.Frame(tabs,padding=13) for _ in range(3)]
    for pane,title in ((study,"1   Study"),(limits,"2   Tested limits"),(hardware,"3   Devices and approval")):
        tabs.add(pane,text=title)
    locked = []
    fields = _guidance().FIELDS
    numeric = {k:tk.StringVar() for k,_ in fields}
    values = {k:tk.StringVar() for k in ("camera","fence","output","desired","minimum","bridge",
                                         "sysid","port","topic","frame","lidar_id")}
    values["topic"].set("/livox/lidar")
    target = tk.StringVar(value="No bird selected")
    area = tk.StringVar(value="No fence selected")
    status = tk.StringVar(value="Disconnected. Choose a study, aircraft limits and devices.")
    trust = tk.BooleanVar(value=False)
    surveyed = tk.BooleanVar(value=False)
    camera = session = None
    prepared = stopping = closing = False

    def label(pane,text,*,heading=False,width=385,colour=ink):
        ttk.Label(pane,text=text,foreground=colour,wraplength=width,justify="left",
                  font=("TkDefaultFont",11,"bold") if heading else ("TkDefaultFont",10)).pack(
                      anchor="w",pady=(3,6))
    def display(pane,var):
        ttk.Label(pane,textvariable=var,wraplength=386,justify="left",
                  foreground=green).pack(anchor="w",pady=(2,7))
    def button(pane,text,cmd):
        b=ttk.Button(pane,text=text,command=cmd)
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
    def warn(exc):
        messagebox.showwarning("Check integrated survey",str(exc),parent=root)
    def choose(key):
        nonlocal camera
        if key=="output":
            path=filedialog.askdirectory(parent=root,title="Existing local results folder")
        else:
            types={"camera":("Camera profile","*.json"),"fence":("QGroundControl fence","*.plan"),
                   "bridge":("Installed bridge executable","*")}
            path=filedialog.askopenfilename(parent=root,title=types[key][0],filetypes=[types[key]])
        if not path:
            return
        values[key].set("")
        try:
            if key=="camera":
                camera=None
                target.set("No valid camera setup selected")
                values["desired"].set("")
                values["minimum"].set("")
                cfg=bird_stream.load(path)
                target.set(f"{cfg.selection.label}   ·   class {cfg.selection.class_id}   ·   {cfg.detector.name}")
                values["desired"].set(str(cfg.desired))
                values["minimum"].set(str(cfg.minimum))
                camera=cfg
            elif key=="fence":
                area.set("No valid fence selected")
                area.set(field_area.load_area(path).describe())
            values[key].set(path)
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
    def raw():
        return {key:var.get() for key,var in numeric.items()}
    def profile(save):
        try:
            opts=dict(parent=root,filetypes=[("Survey limits","*.json")])
            if save:
                read_limits(raw())
                path=filedialog.asksaveasfilename(defaultextension=".json",**opts)
                if path:
                    save_limits(path,raw())
                    status.set("Saved numeric limits only. No selections or approvals were saved.")
            else:
                path=filedialog.askopenfilename(**opts)
                if path:
                    for key,v in load_limits(path).items():
                        numeric[key].set(v)
                    status.set("Review the loaded limits for this aircraft and site.")
        except Exception as exc:
            warn(exc)

    left,right=sides(study)
    label(left,"Choose the bird",heading=True)
    label(left,"In Camera setup, select a trusted model and bird, live stereo camera, calibration and both distances. Save the profile, then close that window.")
    button(left,"Open Camera setup…",setup)
    button(left,"Load camera profile…",lambda:choose("camera"))
    display(left,values["camera"])
    display(left,target)
    entry(left,"Desired distance (m)",values["desired"])
    entry(left,"Minimum distance (m)",values["minimum"])
    label(left,"Edits here apply to this session only. Verify the selected label and the fixed forward-facing stereo mount.")
    label(right,"Choose the surveyed study area",heading=True)
    button(right,"Choose QGroundControl fence…",lambda:choose("fence"))
    display(right,values["fence"])
    display(right,area)
    label(right,"Map every known fixed obstacle as an exclusion. The area close to the sensor depends on that survey. Use only a near-field radius covered by the verified map.")
    button(right,"Choose recording and log folder…",lambda:choose("output"))
    display(right,values["output"])
    label(right,"The camera records during the session. Use one PX4 control panel at a time.",colour=rust)

    label(limits,"Use measured aircraft and sensor limits. No flight values are preselected.",width=795,heading=True)
    grid=ttk.Frame(limits)
    grid.pack(fill="x")
    columns=sides(grid)
    half=(len(fields)+1)//2
    for i,(k,title) in enumerate(fields):
        entry(columns[i//half],title,numeric[k],width=9)
    tools=ttk.Frame(limits)
    tools.pack(fill="x",pady=8)
    for title,save in (("Load limits…",False),("Save limits as…",True)):
        b=ttk.Button(tools,text=title,command=lambda s=save:profile(s))
        b.pack(side="left",padx=4)
        locked.append(b)

    left,right=sides(hardware)
    label(left,"Disarmed PX4   /   115200 baud",heading=True)
    button(left,"Refresh serial devices",refresh)
    serial=ttk.Combobox(left,textvariable=values["port"],state="readonly",width=28)
    serial.pack(fill="x",pady=4)
    entry(left,"PX4 system ID",values["sysid"])
    button(left,"Choose installed PX4 bridge…",lambda:choose("bridge"))
    display(left,values["bridge"])
    label(left,"Livox ROS 2 input",heading=True)
    entry(left,"Topic",values["topic"],22)
    entry(left,"Frame name",values["frame"],22)
    entry(left,"Device ID",values["lidar_id"])
    label(right,"Before connecting",heading=True)
    for var,text in ((trust,"I trust the model and bridge and verified the selected class is a bird."),
                     (surveyed,"I independently surveyed the entire flight altitude band. It is clear of fixed obstacles outside mapped exclusions.")):
        b=tk.Checkbutton(right,text=text,variable=var,justify="left",anchor="w",
                         wraplength=355,bg=paper,fg=ink,activebackground=paper,
                         font=("TkDefaultFont",10))
        b.pack(fill="x",pady=3)
        locked.append(b)
    label(right,"Pilot sequence",heading=True)
    label(right,"1. Connect while disarmed. Wait for checks to pass. The pilot controls launch independently.")
    label(right,"2. Once airborne, prepare control. Wait for readiness before selecting RaptorBench with the RC switch.")
    label(right,"3. Switch out of RaptorBench to take over. End the session after takeover. There is no automatic re-entry.",colour=rust)

    def reset_approvals(*_):
        trust.set(False)
        surveyed.set(False)
    for var in (*values.values(),*numeric.values()):
        var.trace_add("write",reset_approvals)

    banner=tk.Label(footer,textvariable=status,wraplength=834,anchor="w",justify="left",
                    bg="#e1efe9",fg=ink,padx=10,pady=7,font=("TkDefaultFont",10,"bold"))
    banner.pack(fill="x",pady=(8,4))
    commands=ttk.Frame(footer)
    commands.pack(fill="x",pady=(0,4))
    label(footer,"Pilot takeover uses the RC switch. Stop ends app output. The aircraft can keep flying.",width=830,colour=rust)

    def can_prepare():
        return (session is not None and not stopping and not prepared and
                not session.done.is_set() and session.ready.is_set() and
                not session.prepared.is_set())

    def update():
        active=session is not None
        for widget in locked:
            widget.configure(state="disabled" if active else "normal")
        serial.configure(state="disabled" if active else "readonly")
        connect.configure(state="disabled" if active else "normal")
        prepare.configure(state="normal" if can_prepare() else "disabled")
        halt.configure(state="normal" if active and not stopping else "disabled")

    def start():
        nonlocal session,prepared,stopping
        if session is not None:
            return
        job=None
        try:
            job=create_session(camera,{k:v.get() for k,v in values.items()},raw(),
                               trusted=trust.get(),surveyed=surveyed.get())
            job.start()
        except Exception as exc:
            if job is not None:
                job.stop()
            reset_approvals()
            warn(exc)
            return
        session=job
        prepared=stopping=False
        banner.configure(bg="#e1efe9",fg=ink)
        status.set("Connecting. Keep PX4 disarmed during checks.")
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
                prepare.configure(state="normal" if can_prepare() else "disabled")
            except Exception as exc:
                stop()
                status.set("Pilot take over. "+str(exc))
            if session.done.is_set():
                final=status.get()
                session=None
                reset_approvals()
                update()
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
    halt=ttk.Button(commands,text="Stop session",command=stop,style="Stop.TButton")
    for item in (connect,prepare,halt):
        item.pack(side="left",fill="x",expand=True,padx=3)
    root.protocol("WM_DELETE_WINDOW",close)
    update()
    poll()
    root.mainloop()


if __name__=="__main__":
    main()
