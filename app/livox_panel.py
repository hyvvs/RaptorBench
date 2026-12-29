"""Receive-only Livox desktop diagnostics. Nothing opens until Connect is pressed."""
from __future__ import annotations

import math
import time

if __package__:
    from .livox_input import ROSFeed, MAX_AGE
else:
    from livox_input import ROSFeed, MAX_AGE


DISPLAY_M = 45
INK, TEAL, ALERT, PAPER = "#17363c","#01695b","#9a3515","#f3f6f2"
HIT, NEAR, UNKNOWN = "#167565","#c6491b","#707f80"


def settings(topic,frame,device,threshold):
    try:
        metres=float(threshold.strip().replace(",","."))
        if not 0 < metres <= DISPLAY_M:
            raise ValueError
    except (ValueError,TypeError,AttributeError):
        raise ValueError("Choose a warning distance above zero and up to 45 metres.") from None
    if not device.strip().isdecimal() or len(device.strip())>3 or int(device)>255:
        raise ValueError("Enter the numeric Livox device ID from 0 to 255.")
    return ROSFeed(topic.strip(),frame.strip(),int(device)),metres


def describe(result,limit):
    readings=result.ranges
    if (len(readings)!=72 or any(d is not None and (not math.isfinite(d) or d<0) for d in readings)):
        raise ValueError("Invalid sector readings. Check the sensor feed.")
    missing=readings.count(None)
    nearest=result.nearest_m
    if nearest is not None and (not math.isfinite(nearest) or nearest<0):
        raise ValueError("Invalid nearest reading.")
    detail=(f"Cloud {result.ordinal:,}    •    {result.count:,} returns\n"
            f"{missing} of 72 sectors unknown\n"
            f"{result.uncertain:,} tagged    •    {result.invalid:,} invalid")
    if nearest is None:
        return "Unknown",detail,"No usable range. Check coverage and alignment.",True
    value=f"{nearest:.2f} m"
    if nearest<=limit:
        return value,detail,f"Near return within the {limit:g} m warning distance.",True
    if missing or result.invalid or result.uncertain:
        return value,detail,"Missing or uncertain data. Unseen space remains unknown.",True
    return value,detail,"Receiving measurements. A reading cannot establish a clear path.",False


def render(canvas,ranges=None,threshold=None):
    """North on screen is sensor forward. Unknown bins are rim ticks, never range dots."""
    canvas.delete("all")
    w,h=canvas.winfo_width(),canvas.winfo_height()
    if min(w,h)<200:
        return
    cx,cy=w*.5,h*.5
    scale=(min(w,h)*.5-40)/DISPLAY_M
    def point(bearing,distance):
        a=math.radians(bearing)
        return cx+math.sin(a)*distance*scale,cy-math.cos(a)*distance*scale
    def circle(distance,**attrs):
        size=distance*scale
        canvas.create_oval(cx-size,cy-size,cx+size,cy+size,**attrs)
    for d in (15,30,45):
        circle(d,outline="#b1cdc4")
        canvas.create_text(*point(315,d),text=f"{d} m",fill="#325957",font=("TkDefaultFont",9))
    for angle,label in [(0,"Front"),(90,"Right"),(180,"Back"),(270,"Left")]:
        canvas.create_line(cx,cy,*point(angle,45),fill="#ceded8")
        canvas.create_text(*point(angle,45+22/scale),text=label,fill=INK,font=("TkDefaultFont",10,"bold"))
    if threshold is not None:
        circle(threshold,outline=NEAR,dash=(4,4),width=2)
    if ranges is None:
        canvas.create_text(cx,cy,text="Waiting for live data",fill=INK,font=("TkDefaultFont",11,"bold"))
        return
    canvas.create_polygon(cx,cy-7,cx-5,cy+5,cx+5,cy+5,fill=INK)
    for i,distance in enumerate(ranges):
        angle=i*5
        if distance is None:
            canvas.create_line(*point(angle,45+3/scale),*point(angle,45+10/scale),width=2,fill=UNKNOWN)
        elif distance<=DISPLAY_M:
            x,y=point(angle,distance)
            close=threshold is not None and distance<=threshold
            size=4 if close else 3
            canvas.create_oval(x-size,y-size,x+size,y+size,fill=NEAR if close else HIT,outline="")


def snapshot_proposal(sensor,template,values):
    if __package__:
        from . import livox_map
    else:
        import livox_map
    try:
        kwargs={k:float(values[k].strip().replace(",",".")) for k in
                ("lat","lon","heading_deg","min_z_m","padding_m")}
        if not all(math.isfinite(v) for v in kwargs.values()):
            raise ValueError
    except (ValueError,KeyError,AttributeError,TypeError):
        raise ValueError("Check all five surveyed ground setup values.") from None
    cloud=sensor.snapshot()
    if not 0<=time.monotonic()-cloud.received<=MAX_AGE-cloud.span_s-cloud.delivery_s:
        raise ValueError("Ground scan expired. Check the sensor connection.")
    return livox_map.propose(cloud,template,**kwargs)

def ground_window(parent,sensor,active):
    """Freeze a new scan only on the explicit request. No telemetry or upload."""
    import tkinter as tk
    from tkinter import filedialog,ttk,messagebox
    from pathlib import Path
    if not sensor:
        messagebox.showwarning("Ground mapping","Connect to the stationary sensor first.",parent=parent)
        return
    window=tk.Toplevel(parent)
    window.title("Ground survey   /   Map a fixed obstacle")
    window.transient(parent)
    window.configure(background=PAPER)
    body=ttk.Frame(window,padding=18)
    body.pack(fill="both",expand=True)
    def label(text,bold=False):
        ttk.Label(body,text=text,justify="left",wraplength=510,
                  font=("TkDefaultFont",11,"bold") if bold else ("TkDefaultFont",10)).pack(anchor="w",pady=(0,8))
    label("Stationary ground scan only",True)
    label("Level the scanner on a surveyed reference near the obstacle. Enter the sensor position and true heading. Never use a moving or airborne scan here.")
    template=tk.StringVar()
    def choose():
        value=filedialog.askopenfilename(parent=window,title="Fence with home and no waypoints",
                                         filetypes=[("QGroundControl","*.plan")])
        if value:
            template.set(value)
    ttk.Button(body,text="Choose a fence template…",command=choose).pack(fill="x")
    ttk.Label(body,textvariable=template,wraplength=510).pack(anchor="w",pady=6)
    entries={}
    for k,title in (("lat","Sensor latitude (degrees)"),("lon","Sensor longitude (degrees)"),
                    ("heading_deg","Sensor forward bearing (° true)"),
                    ("min_z_m","Lowest included height relative to sensor (m)"),
                    ("padding_m","Extra radius for uncertainty and hidden extent (m)")):
        row=ttk.Frame(body)
        row.pack(fill="x",pady=3)
        ttk.Label(row,text=title).pack(side="left")
        e=ttk.Entry(row,width=17)
        e.pack(side="right")
        entries[k]=e
    label("All measured points at or above the height you enter go inside one exclusion circle. Account for the hidden side and position errors. Inspect the new fence and build the route separately.")
    def capture():
        try:
            if sensor is not active():
                raise ValueError("Sensor connection changed. Close this window and start again.")
            if not template.get():
                raise ValueError("Choose a fence template.")
            proposal=snapshot_proposal(sensor,Path(template.get()),{k:e.get() for k,e in entries.items()})
            if not messagebox.askokcancel("Review proposed exclusion",proposal.message+
                     "\n\nSave a new planning template for review? No mission is uploaded.",
                     parent=window,default="cancel"):
                return
            path=filedialog.asksaveasfilename(parent=window,title="Save new fence template",
                              defaultextension=".plan",filetypes=[("QGroundControl","*.plan")])
            if path:
                proposal.save(Path(path))
                messagebox.showinfo("Template saved","Open the new fence in Area search → Build route. "
                                    "Inspect the exclusion, survey and recovery before use.",parent=window)
                window.destroy()
        except Exception as exc:
            messagebox.showwarning("Check ground survey",str(exc),parent=window)
    ttk.Button(body,text="Capture current scan and review exclusion…",command=capture).pack(fill="x")
    window.grab_set()

def main():
    import tkinter as tk
    from tkinter import ttk
    root=tk.Tk()
    root.title("Raptor Bench   /   Livox scanner")
    root.minsize(800,590)
    root.configure(background=PAPER)
    style=ttk.Style(root)
    style.theme_use("clam")
    style.configure(".",background=PAPER,foreground=INK,font=("TkDefaultFont",10))
    style.configure("TButton",padding=(10,8))
    top=tk.Frame(root,bg=INK,padx=19,pady=13)
    top.pack(fill="x")
    tk.Label(top,text="Livox Mid-360L",bg=INK,fg="white",font=("TkDefaultFont",17,"bold")).pack(side="left")
    tk.Label(top,text="BENCH MONITOR    /    NO FLIGHT COMMANDS",bg=INK,fg="#bde3d5").pack(side="right")
    main_area=ttk.Frame(root,padding=16)
    main_area.pack(fill="both",expand=True)
    left=ttk.Frame(main_area)
    left.pack(side="left",fill="y",padx=(0,16))
    right=ttk.Frame(main_area)
    right.pack(side="left",fill="both",expand=True)
    ttk.Label(left,text="ROS 2 input",font=("TkDefaultFont",12,"bold")).pack(anchor="w")
    ttk.Label(left,text="Start the Livox ROS Driver 2 with CustomMsg output. Match the topic, frame and ID exactly.",
              wraplength=295,justify="left").pack(anchor="w",pady=7)
    entries=[]
    for title,value in [("Topic","/livox/lidar"),("Frame","livox_frame"),("Device ID",""),("Warning (m)","")]:
        line=ttk.Frame(left)
        line.pack(fill="x",pady=4)
        ttk.Label(line,text=title).pack(side="left")
        e=ttk.Entry(line,width=19)
        e.insert(0,value)
        e.pack(side="right")
        entries.append(e)
    action=ttk.Button(left,text="Connect to scanner")
    action.pack(fill="x",pady=8)
    ttk.Button(left,text="Map a fixed obstacle from the ground…",
               command=lambda:ground_window(root,feed,lambda:feed)).pack(fill="x",pady=(0,4))
    ttk.Separator(left,orient="horizontal").pack(fill="x",pady=9)
    ttk.Label(left,text="Nearest horizontal return",font=("TkDefaultFont",11,"bold")).pack(anchor="w")
    number=tk.Label(left,text="—",font=("TkDefaultFont",21,"bold"),bg=PAPER,fg=INK)
    number.pack(anchor="w")
    detail=ttk.Label(left,text="No data yet",justify="left",wraplength=300)
    detail.pack(anchor="w",pady=3)
    ttk.Label(right,text="Horizontal view    •    72 sectors",font=("TkDefaultFont",12,"bold")).pack(anchor="w")
    canvas=tk.Canvas(right,width=410,height=360,bg="white",highlightthickness=0)
    canvas.pack(fill="both",expand=True,pady=6)
    ttk.Label(right,text="Orange dots are near returns. Green dots are farther returns. Grey rim marks are unknown sectors. "
              "Points beyond 45 m are outside this chart.",wraplength=425,justify="left").pack(anchor="w")
    alert=tk.Label(root,text="Disconnected. A 360° view can still miss obstacles.",anchor="w",wraplength=750,
                   padx=14,pady=10,bg="#e1efe9",fg=INK,justify="left")
    alert.pack(fill="x",padx=16,pady=(0,13))
    feed=limit=data=last=None
    def banner(text,alarm):
        alert.configure(text=text,bg="#ffead5" if alarm else "#e1efe9",fg=ALERT if alarm else INK)
    def draw(*_):
        render(canvas,data.ranges if data is not None else None,limit)
    canvas.bind("<Configure>",draw)
    def reset():
        nonlocal data,last
        data=last=None
        number.configure(text="—",fg=INK)
        detail.configure(text="No current data")
        draw()
    def stop():
        nonlocal feed,limit
        if feed:
            feed.close()
        feed=limit=None
        reset()
        action.configure(text="Connect to scanner")
        for entry in entries:
            entry.configure(state="normal")
        banner("Disconnected. A 360° view can still miss obstacles.",False)
    def toggle():
        nonlocal feed,limit
        if feed:
            stop()
            return
        try:
            sensor,distance=settings(*(e.get() for e in entries))
            sensor.start()
        except Exception as exc:
            banner(str(exc),True)
            return
        feed,limit=sensor,distance
        for entry in entries:
            entry.configure(state="disabled")
        action.configure(text="Disconnect")
        banner("Waiting for two fresh clouds.",False)
        draw()
    def poll():
        nonlocal data,last
        if feed:
            try:
                cloud=feed.snapshot()
                if last!=cloud.ordinal:
                    if __package__:
                        from .livox_guard import summary
                    else:
                        from livox_guard import summary
                    current=summary(cloud)
                    value,stats,text,alarm=describe(current,limit)
                    if time.monotonic()-cloud.received+cloud.span_s+cloud.delivery_s>MAX_AGE:
                        raise ValueError("Data expired during processing. Check the sensor and computer.")
                    data,last=current,cloud.ordinal
                    number.configure(text=value,fg=ALERT if alarm else INK)
                    detail.configure(text=stats)
                    banner(text,alarm)
                    draw()
            except Exception as exc:
                if last is not None:
                    reset()
                banner(str(exc),True)
        root.after(65,poll)
    def close():
        stop()
        root.destroy()
    action.configure(command=toggle)
    root.protocol("WM_DELETE_WINDOW",close)
    poll()
    root.mainloop()


if __name__=="__main__":
    main()
