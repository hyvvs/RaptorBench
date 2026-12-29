"""Local QGroundControl boundary preview and independent PX4 readback."""
from pathlib import Path
from queue import Empty, Queue
from threading import Event, Thread
import time

if __package__:
    from . import area_preview, px4_monitor
    from .field_area import load_area
    from .area_guard import AreaGuard
    from .survey_link import Link
else:
    import area_preview, px4_monitor
    from field_area import load_area
    from area_guard import AreaGuard
    from survey_link import Link


def inspect_port(device, system, watch, stop, send):
    """No mission, detector, camera or airborne command is involved."""
    import serial
    try:
        if not device or device not in px4_monitor.ports():
            raise ValueError("Select one dedicated PX4 serial connection.")
        with serial.Serial(device,115200,timeout=.04,write_timeout=.25) as port:
            port.reset_input_buffer()
            link=Link(port,system,stop)
            link.area_guard=watch
            hb=link._wait("HEARTBEAT",0,time.monotonic()+6)
            if hb.base_mode & 128:
                raise ValueError("Connect while disarmed for the initial fence check.")
            result=watch.verify(link)
            send(("proof",result))
            last=None
            deadline=0.
            while not stop.is_set():
                link.pump()
                now=time.monotonic()
                if now >= deadline:
                    deadline = now+.2
                    state=watch.refresh(link)
                    if state!=last:
                        send(("state",state))
                        last=state
    except Exception as exc:
        if not stop.is_set():
            send(("problem",str(exc)))
    finally:
        send(("closed",None))


def main():
    import tkinter as tk
    from tkinter import filedialog, ttk, messagebox
    root=tk.Tk()
    root.title("Raptor Bench 4.5   /   Study area")
    root.minsize(890,575)
    paper, ink, green = "#f3f6f2","#17363c","#03695d"
    root.configure(background=paper)
    style=ttk.Style(root)
    style.theme_use("clam")
    style.configure(".",background=paper,foreground=ink,font=("TkDefaultFont",10))
    style.configure("TButton",padding=(10,7))
    style.configure("Title.TLabel",font=("TkDefaultFont",12,"bold"))
    style.configure("Main.TButton",background=green,foreground="white")
    style.map("Main.TButton",background=[("active","#00564b"),("disabled","#67857f")])
    top=tk.Frame(root,bg=ink,padx=19,pady=14)
    top.pack(fill="x")
    tk.Label(top,text="Study area",fg="white",bg=ink,font=("TkDefaultFont",16,"bold")).pack(side="left")
    tk.Label(top,text="LOCAL PLAN    /    NO FLIGHT COMMANDS",fg="#bde3d5",bg=ink).pack(side="right")
    body=ttk.Frame(root,padding=(20,15))
    body.pack(fill="both",expand=True)
    left=ttk.Frame(body)
    left.pack(side="left",fill="y",padx=(0,22))
    right=ttk.Frame(body)
    right.pack(side="left",fill="both",expand=True)
    canvas=tk.Canvas(right,width=505,height=350,highlightthickness=1,highlightbackground="#cedcd7")
    canvas.pack(fill="both",expand=True)
    banner=tk.Label(right,text="No position received",bg="#e2ece9",fg=ink,font=("TkDefaultFont",11,"bold"),
                    anchor="w",justify="left",wraplength=460,padx=10,pady=9)
    banner.pack(fill="x",pady=(7,0))
    ttk.Label(right,text="Horizontal outline only. The margin is checked numerically. The aircraft can cross "
              "the boundary before PX4 responds.",wraplength=465).pack(anchor="w",pady=(7,0))
    file=area=point=job=None
    messages=Queue()
    closing=False
    def draw(*_):
        area_preview.draw(canvas,area,point)
    canvas.bind("<Configure>",draw)
    name=tk.StringVar(value="No plan selected")
    report=tk.StringVar(value="Draw a fence in QGroundControl and save the .plan locally. No bird route is needed.")
    check=tk.StringVar(value="Preview is available without a controller.")
    def choose():
        nonlocal file,area,point
        path=filedialog.askopenfilename(filetypes=[("QGroundControl plan","*.plan")])
        if not path:
            return
        try:
            candidate=load_area(path)
        except Exception as exc:
            file=area=point=None
            name.set("No plan selected")
            report.set(str(exc))
            check.set("Check the fence file.")
        else:
            area=candidate
            file=Path(path)
            point=None
            name.set(file.name)
            report.set(area.describe())
            check.set("Preview only. No onboard match yet.")
        draw()
    def scan():
        port.set("")
        try:
            port.configure(values=px4_monitor.ports())
        except Exception as exc:
            check.set(str(exc))
    def lock(on):
        for widget in (load,refresh,system,margin):
            widget.configure(state="disabled" if on else "normal")
        port.configure(state="disabled" if on else "readonly")
        verify.configure(text="Disconnect" if on else "Compare with PX4")
    def start():
        nonlocal job
        if job is not None:
            job.set()
            return
        try:
            if file is None:
                raise ValueError("Open your saved study area first.")
            if not port.get() or not system.get().isdigit() or not 1<=int(system.get())<=245:
                raise ValueError("Select the port and enter the PX4 system ID.")
            watch=AreaGuard(file,margin.get())
            if watch.area!=area:
                raise ValueError("The study area changed. Open the plan again.")
        except Exception as exc:
            messagebox.showwarning("Check the study area",str(exc),parent=root)
            return
        job=Event()
        check.set("Reading the onboard fence and breach action…")
        lock(True)
        Thread(target=inspect_port,args=(port.get(),int(system.get()),watch,job,messages.put),daemon=True).start()
    ttk.Label(left,text="1   Preview your boundary",style="Title.TLabel").pack(anchor="w")
    load=ttk.Button(left,text="Open QGroundControl plan…",command=choose)
    load.pack(fill="x",pady=(10,6))
    ttk.Label(left,textvariable=name,wraplength=295).pack(anchor="w")
    ttk.Label(left,textvariable=report,wraplength=295).pack(anchor="w",pady=(5,12))
    ttk.Separator(left).pack(fill="x",pady=8)
    ttk.Label(left,text="2   Compare with PX4",style="Title.TLabel").pack(anchor="w")
    ttk.Label(left,wraplength=295,text="Use a dedicated link to one disarmed controller. Close other serial tools first. "
              "This check reads the fence and its breach setting.").pack(anchor="w",pady=7)
    line=ttk.Frame(left)
    line.pack(fill="x",pady=3)
    port=ttk.Combobox(line,width=19,state="readonly")
    port.pack(side="left",fill="x",expand=True)
    refresh=ttk.Button(line,text="Refresh",command=scan)
    refresh.pack(side="left",padx=(6,0))
    def entry(caption):
        row=ttk.Frame(left)
        row.pack(fill="x",pady=4)
        ttk.Label(row,text=caption).pack(side="left")
        box=ttk.Entry(row,width=10)
        box.pack(side="right")
        return box
    system=entry("PX4 system ID")
    margin=entry("Boundary margin (m)")
    verify=ttk.Button(left,text="Compare with PX4",style="Main.TButton",command=start)
    verify.pack(fill="x",pady=(8,10))
    ttk.Label(left,textvariable=check,wraplength=295,justify="left").pack(anchor="w")
    def poll():
        nonlocal job,point
        while True:
            try: kind,data=messages.get_nowait()
            except Empty: break
            if kind in ("proof","problem"):
                check.set(data)
            elif kind=="state":
                point=data.point
                warn=data.state!="inside"
                banner.configure(text=data.message,bg="#fee5cc" if warn else "#e2ece9",
                                 fg="#813319" if warn else ink)
                draw()
            elif kind=="closed":
                if job and job.is_set():
                    check.set("Disconnected. Compare again to refresh the onboard check.")
                point=job=None
                banner.configure(text="No live position",bg="#e2ece9",fg=ink)
                draw()
                lock(False)
                if closing:
                    root.destroy()
                    return
        root.after(100,poll)
    def close():
        nonlocal closing
        if job is not None:
            closing=True
            job.set()
        else:
            root.destroy()
    root.protocol("WM_DELETE_WINDOW",close)
    scan()
    poll()
    root.mainloop()


if __name__=="__main__":
    main()
