"""Raptor Bench desktop home and optional, isolated local installer.

The home page needs only Python with Tk. Devices are opened by the individual
tools after operator input. The installer writes to .venv alongside app/.
"""
from importlib.util import find_spec
from pathlib import Path
from queue import Empty, Queue
import subprocess
import sys
import threading
import webbrowser

APP = Path(__file__).resolve().parent
BASE = APP.parent if APP.name == "app" else APP
ENV = BASE / ".venv"
PACKAGE = {
    "cv2": "OpenCV", "PIL": "Pillow", "numpy": "NumPy", "serial": "pyserial",
    "pymavlink": "pymavlink", "shapely": "Shapely", "pyulog": "pyulog",
    "ultralytics": "Ultralytics", "lap": "lap"
}
CAM = ("cv2","PIL","numpy")
LINK = ("serial","pymavlink")
YOLO = CAM+("ultralytics","lap")
TOOLS = {
    "Practice study": ("example_study.py", ()),
    "Camera setup": ("station.py", CAM),
    "Field recorder": ("field_recorder.py", YOLO),
    "Review & calibration": ("start.py", ()),
    "Behaviour journal": ("behaviour.py", ()),
    "Secondary recorder": ("framing_live.py", ()),
    "Digital framing": ("framing_export.py", CAM),
    "Corridor review": ("corridor_review.py", LINK+("shapely","numpy")),
    "Deployment check": ("deployment_check.py", ()),
    "Session dashboard": ("session_dashboard.py", ()),
    "Flock review": ("flock_review.py", ("numpy","cv2")),
    "Compare encounters": ("encounter_review.py", ("numpy","cv2")),
    "Environment review": ("environment_review.py", ("numpy",)),
    "Flight review": ("guidance_review.py", ()),
    "Study report": ("study_report.py", ()),
    "Integrated survey": ("integrated.py", YOLO+LINK+("shapely",)),
    "Area search": ("search.py", LINK+("shapely","numpy")),
    "Survey lines": ("transects.py", ("shapely",)),
    "Study area": ("study_area.py", LINK),
    "PX4 survey": ("survey.py", YOLO+LINK)
}
PAGES = {
    "Project guide": BASE / "RaptorBench_Guide.html",
    "Camera & range guide": APP / "Start_here.html",
    "Example review": APP / "Example_review.html",
    "Flight exercise": APP / "Flight_lab.html",
}
PANELS = (
    ("Start here", (
        ("Practice study", "Make a sample with two moving shapes. Play it and save a behaviour."),
        ("Project guide", "See what works, where flight is controlled and what still needs testing."),
        ("Example review", "Explore a completed, fictional session in your browser."),
        ("Camera & range guide", "Check the stereo setup and explore what your lenses can measure."),
    )),
    ("Equipment", (
        ("Deployment check","Check this computer, bridge and station files without connecting to a vehicle."),
        ("Corridor review","Compare a planned departure and landing with a surveyed obstacle file."),
        ("Secondary recorder","Preview live pointing requests for a separate camera. Requires a recorder adapter."),
    )),
    ("Analysis", (
        ("Session dashboard","Check recording quality, multiple detections and movement changes."),
        ("Flight review","Inspect distance control, visual loss, airspeed and battery trends."),
        ("Flock review","Review simultaneous bird detections, crossings and gaps."),
        ("Compare encounters","Compare candidate images across research sessions."),
        ("Environment review","Inspect scanner coverage and measured points around the flight path."),
    )),
    ("Record & review", (
        ("Camera setup","Choose a camera, add a trusted detector, pick a label and save a setup."),
        ("Field recorder","Record a new session and log sightings. The camera has no flight control."),
        ("Review & calibration","Analyse saved video, test distances, read flight logs or export clips."),
        ("Behaviour journal","Review motion and behaviour suggestions, edit the intervals and save annotations."),
        ("Digital framing","Export a smoother close-up and its original frame numbers from recorded footage."),
        ("Study report","Summarise the saved behaviour journal in a printable report and a CSV."),
    )),
    ("Map & aircraft", (
        ("Integrated survey","PX4, stereo and Livox. Pilot, runway or hand launch with belly landing. Bench use only."),
        ("Area search","Plan a survey, check scanner range or open the Livox monitor."),
        ("Survey lines","Draw separate observation lines inside a study area. Offline planning only."),
        ("Study area","View a local boundary or compare it with a disarmed PX4 controller."),
        ("Flight exercise","Try a fictional flight. This exercise cannot communicate with aircraft."),
        ("PX4 survey","Experimental panel with real flight requests. Keep propulsion disconnected."),
    )),
)

def environment_python():
    return ENV/("Scripts/python.exe" if sys.platform=="win32" else "bin/python")

def console_python():
    path=Path(sys.executable)
    if path.name.lower()=="pythonw.exe" and path.with_name("python.exe").is_file():
        return path.with_name("python.exe")
    return path

def selected_python():
    candidate=environment_python()
    return candidate if candidate.is_file() else console_python()

def missing():
    return [k for k in PACKAGE if find_spec(k) is None]

def install_commands(full):
    requirements=APP/("requirements.txt" if full else "requirements-bench.txt")
    commands=[]
    if not environment_python().is_file():
        commands.append([str(console_python()),"-m","venv",str(ENV)])
    commands.append([str(environment_python()),"-m","pip","install","--disable-pip-version-check","-r",str(requirements)])
    return commands

def launch(title, absent):
    script,required=TOOLS[title]
    needed=[PACKAGE[k] for k in required if k in absent]
    if needed:
        raise ValueError("Missing "+", ".join(needed)+". Open Setup and install the "+
                         ("full" if any(k in required for k in ("ultralytics","lap")) else "desktop")+" tools.")
    return [str(selected_python()),str(APP/script)]

def main():
    import tkinter as tk
    from tkinter import ttk,messagebox
    root=tk.Tk()
    root.title("Raptor Bench 5.5 experimental")
    root.minsize(720,550)
    ink,green,paper="#17363c","#04685a","#f2f6f3"
    root.configure(background=paper)
    style=ttk.Style(root)
    style.theme_use("clam")
    style.configure(".",background=paper,foreground=ink,font=("TkDefaultFont",10))
    style.configure("TButton",padding=(10,9))
    style.configure("TNotebook.Tab",padding=(13,9))
    style.map("TNotebook.Tab",background=[("selected","#c9e6d9")])
    for name,color in (("Main",green),("Warn","#983f1e")):
        style.configure(name+".TButton",background=color,foreground="white")
        style.map(name+".TButton",background=[("active",ink),("disabled","#78928e")])
    head=tk.Frame(root,bg=ink,padx=22,pady=16)
    head.pack(fill="x")
    tk.Label(head,text="Raptor Bench",bg=ink,fg="white",font=("TkDefaultFont",19,"bold")).pack(side="left")
    tk.Label(head,text="5.5     /     EXPERIMENTAL",bg=ink,fg="#bde3d5",font=("TkDefaultFont",10,"bold")).pack(side="right")
    main_area=ttk.Frame(root,padding=(20,15))
    main_area.pack(fill="both",expand=True)
    notebook=ttk.Notebook(main_area)
    notebook.pack(fill="both",expand=True)
    messages=Queue()
    state={"absent":set(PACKAGE),"busy":True,"installing":False}
    buttons=[]

    def open_tool(title):
        try:
            if title in PAGES:
                path=PAGES[title]
                if not path.is_file() or not webbrowser.open(path.as_uri()):
                    raise ValueError("Open this page directly in your browser.\n"+str(path))
                return
            if state["busy"]:
                raise ValueError("Please wait for setup to finish checking packages.")
            if title in ("PX4 survey","Area search","Integrated survey") and not messagebox.askokcancel("Open experimental panel?",
                    "This panel includes real flight requests. Keep propulsion disconnected. "
                    "Opening the panel alone sends no commands.",
                    default="cancel",parent=root):
                return
            command=launch(title,state["absent"])
            proc=subprocess.Popen(command,cwd=APP,**process_options())
            def check_exit():
                code=proc.poll()
                if code is None:
                    root.after(1000,check_exit)
                elif code:
                    messagebox.showerror(title, "This tool closed with an error. Check Setup. To see the error, run the following from the app folder.\n"+
                                         "python "+TOOLS[title][0],parent=root)
            root.after(900,check_exit)
        except Exception as exc:
            messagebox.showerror("Could not open "+title,str(exc),parent=root)

    for name,rows in PANELS:
        pane=ttk.Frame(notebook,padding=(16,14))
        notebook.add(pane,text=name)
        pane.columnconfigure(1,weight=1)
        for i,(title,description) in enumerate(rows):
            pane.rowconfigure(i,weight=1)
            theme="Warn." if title in ("PX4 survey","Integrated survey") else ("Main." if i==0 else "")
            b=ttk.Button(pane,text=title,width=21,style=theme+"TButton",command=lambda t=title:open_tool(t))
            b.grid(row=i,column=0,padx=(0,16),pady=6,sticky="ew")
            if title in TOOLS:
                buttons.append(b)
            ttk.Label(pane,text=description,justify="left",wraplength=390).grid(row=i,column=1,sticky="w")
        if name=="Start here":
            ttk.Label(pane,text="First visit? Setup installs video support. The practice journal also works with timestamps alone.",
                      wraplength=590,foreground=green).grid(row=len(rows),columnspan=2,sticky="w",pady=(15,5))
    setup=ttk.Frame(notebook,padding=(18,15))
    notebook.add(setup,text="Setup")
    ttk.Label(setup,text="Install on this computer",font=("TkDefaultFont",14,"bold")).pack(anchor="w")
    ttk.Label(setup,text="Desktop includes video playback, stereo, maps and PX4 tools. Full adds YOLO and flight log import. "
              "Both use the same local .venv folder. You can upgrade to Full later. Model files are separate.",
              wraplength=590).pack(anchor="w",pady=8)
    bar=ttk.Frame(setup)
    bar.pack(fill="x")
    for title,full in (("Install desktop",False),("Install full",True)):
        b=ttk.Button(bar,text=title,command=lambda f=full:install(f))
        b.pack(side="left",padx=(0,8))
        buttons.append(b)
    log=tk.Text(setup,height=8,width=65,wrap="word",background="white",fg=ink,font=("TkFixedFont",9),state="disabled")
    log.pack(fill="both",expand=True,pady=(12,0))
    status=tk.StringVar(value="Checking installed packages…")
    ttk.Label(main_area,textvariable=status,wraplength=670,foreground=green).pack(anchor="w",pady=(12,0))

    def process_options():
        return {"creationflags":subprocess.CREATE_NO_WINDOW} if sys.platform=="win32" else {}

    def set_busy(active):
        state["busy"]=active
        for button in buttons:
            button.configure(state="disabled" if active else "normal")

    def append(line):
        log.configure(state="normal")
        log.insert("end",line+'\n')
        log.see("end")
        log.configure(state="disabled")

    def worker(commands):
        try:
            for cmd in commands:
                proc=subprocess.Popen(cmd,cwd=BASE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                      text=True,errors="replace",**process_options())
                with proc.stdout as lines:
                    for line in lines:
                        messages.put(("log",line.rstrip()))
                if proc.wait():
                    raise RuntimeError("Installation failed. See the last lines above. Check Python, venv support, disk space and network access.")
            result=subprocess.check_output([str(selected_python()),str(APP/"home.py"),"--check"],
                    cwd=APP,text=True,timeout=25,**process_options())
            messages.put(("done",set(result.strip().split())))
        except Exception as exc:
            messages.put(("error",str(exc)))

    def install(full):
        if state["busy"]:
            return
        if not messagebox.askokcancel("Install packages?",
                "This downloads Python packages into the .venv folder beside the app. Full setup can use several GB. "
                "Close the other Raptor Bench tools first. Keep this window open until the installation finishes.",
                parent=root):
            return
        set_busy(True)
        state["installing"]=True
        status.set("Installing packages. Leave this window open.")
        threading.Thread(target=worker,args=(install_commands(full),),daemon=True).start()

    def poll():
        for _ in range(120):
            try:
                kind,data=messages.get_nowait()
            except Empty:
                break
            if kind=="log":
                append(data)
                continue
            set_busy(False)
            state["installing"]=False
            if kind=="error":
                append(data)
                status.set("Setup needs attention. Check the Setup tab.")
            else:
                state["absent"]=data
                note=("Missing packages – "+", ".join(PACKAGE[k] for k in PACKAGE if k in data)) if data else "All listed packages found."
                append(note+"\nPackage check only. No camera, model or aircraft was tested.")
                if not data:
                    status.set("Full tools detected. This page never connects to equipment.")
                elif data <= {"ultralytics","lap","pyulog"}:
                    status.set("Desktop installed. Use Setup → Install full for YOLO and flight logs.")
                else:
                    status.set("Some tools need packages. Open Setup to install them.")
        root.after(110,poll)
    def close():
        if state["installing"]:
            messagebox.showinfo("Installation running","Wait for installation to finish before closing this window.")
        else:
            root.destroy()
    root.protocol("WM_DELETE_WINDOW",close)
    set_busy(True)
    threading.Thread(target=worker,args=([],),daemon=True).start()
    root.after(110,poll)
    root.mainloop()


if __name__=="__main__":
    if sys.argv[1:]==["--check"]:
        print(" ".join(missing()))
    else:
        main()
