"""Offline five-item QGroundControl plan for hand launch and belly landing.

No devices, file uploads, mission writes to PX4, or inferred field values.
Open interactively or supply a fence and saved measurements on the CLI.
"""
from __future__ import annotations

import argparse
import errno
from dataclasses import asdict, dataclass, field
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import tempfile

if __package__:
    from . import field_area, field_plan, local_guidance
    from .survey_map import _angles, _number
    from .transects import _inverse
else:
    import field_area, field_plan, local_guidance
    from survey_map import _angles, _number
    from transects import _inverse


FORMAT = "RaptorBench/site-builder-v1"
FIELDS = (
    ("launch_lat", "Launch latitude (°)"),
    ("launch_lon", "Launch longitude (°)"),
    ("launch_amsl", "Launch elevation (m AMSL)"),
    ("hold_m", "Launch to hold centre (m)"),
    ("hold_radius_m", "Signed hold radius (m)"),
    ("land_lat", "Touchdown latitude (°)"),
    ("land_lon", "Touchdown longitude (°)"),
    ("approach_deg", "Final bearing (° true)"),
    ("approach_amsl", "Final orbit exit (m AMSL)"),
    ("approach_m", "Exit to touchdown (m)"),
    ("approach_radius_m", "Signed landing radius (m)"),
)


@dataclass(frozen=True)
class Survey:
    launch_lat: float
    launch_lon: float
    launch_amsl: float
    hold_m: float
    hold_radius_m: float
    land_lat: float
    land_lon: float
    approach_deg: float
    approach_amsl: float
    approach_m: float
    approach_radius_m: float

    def __post_init__(self):
        for key, label in FIELDS:
            _number(getattr(self, key), label)
        _angles((self.launch_lat, self.launch_lon), "Hand release")
        _angles((self.land_lat, self.land_lon), "Touchdown")
        if not (0 <= self.approach_deg < 360 and 0 < self.hold_m <= 10000
                and 0 < self.approach_m <= 10000
                and 0 < abs(self.hold_radius_m) <= 10000
                and 0 < abs(self.approach_radius_m) <= 10000):
            raise ValueError("Check final bearing, surveyed distances and signed orbit radii.")


@dataclass(frozen=True)
class Measurements:
    survey: Survey
    limits: local_guidance.Limits
    field: field_plan.Site

    def __post_init__(self):
        if not (isinstance(self.survey, Survey) and isinstance(self.limits, local_guidance.Limits)
                and isinstance(self.field, field_plan.Site)):
            raise ValueError("Enter the survey, aircraft limits and hand-launch settings.")
        self.field.check(self.limits)

    def save(self, path):
        if Path(path).suffix.lower() != ".json":
            raise ValueError("Save the measurements in a new .json file.")
        data = dict(format=FORMAT, **asdict(self))
        if not self.field.terrain_glide:
            del data["field"]["terrain_glide"]
        _new_file(path, _encode(data))


def _encode(doc):
    return (json.dumps(doc, allow_nan=False, indent=2)+"\n").encode()


def _new_file(path, data):
    with open(path, "xb", opener=lambda p, f: os.open(p, f, 0o600)) as stream:
        stream.write(data)


def _parse(kind, fields, data, **options):
    if not isinstance(data, dict) or set(data) != {key for key, _ in fields}:
        raise ValueError("Use a complete numeric profile with the expected field names.")
    return kind(**{key: _number(data[key], label) for key, label in fields},**options)


def _read_json(path):
    def unique(pairs):
        obj = dict(pairs)
        if len(obj) != len(pairs):
            raise ValueError("Duplicate measurement field.")
        return obj
    with Path(path).open("rb") as stream:
        raw = stream.read(65537)
    if len(raw) > 65536:
        raise ValueError("Use a measurement file no larger than 64 KiB.")
    doc = json.loads(raw, object_pairs_hook=unique)
    if not isinstance(doc, dict):
        raise ValueError("Choose a JSON object with measured settings.")
    return doc


def _measurements(data):
    if set(data) != {"format","limits","field","survey"} or data["format"] != FORMAT:
        raise ValueError("Choose a Site builder measurements file.")
    if not isinstance(data["field"],dict):
        raise ValueError("Use a complete hand-launch profile.")
    field_values = data["field"].copy()
    terrain = field_values.pop("terrain_glide",False)
    if type(terrain) is not bool:
        raise ValueError("Invalid terrain-relative glide selection.")
    return Measurements(_parse(Survey, FIELDS, data["survey"]),
                        _parse(local_guidance.Limits, local_guidance.FIELDS, data["limits"]),
                        _parse(field_plan.Site, field_plan.FIELDS, field_values,terrain_glide=terrain))


def load_measurements(path):
    return _measurements(_read_json(path))


def _read_source(path):
    if path.suffix.lower() != ".plan" or not path.is_file():
        raise ValueError("Choose a QGroundControl .plan containing the surveyed fence.")
    with path.open("rb") as stream:
        return stream.read(1048577)


@dataclass(frozen=True)
class Draft:
    area: field_area.Area
    settings: Measurements
    plan: field_plan.Plan
    takeoff_m: float
    source: Path
    fingerprint: str
    _data: bytes = field(repr=False)

    @property
    def digest(self):
        return sha256(self._data).hexdigest()

    @property
    def document(self):
        return json.loads(self._data)

    def save(self, path):
        target = Path(path).expanduser().absolute()
        if target.suffix.lower() != ".plan":
            raise ValueError("Save the checked mission as a new .plan file.")
        if sha256(_read_source(self.source)).hexdigest() != self.fingerprint:
            raise ValueError("Fence file changed. Preview the mission again.")
        # Validate the exact candidate bytes on disk before publishing them.
        # Hard linking within one directory tree prevents partial exports and
        # can never replace an existing plan, including a symlink.
        with tempfile.TemporaryDirectory(dir=target.parent) as folder:
            candidate = Path(folder)/"site.plan"
            _new_file(candidate, self._data)
            review = field_plan.load(candidate, self.area, self.settings.limits, self.settings.field)
            if review != self.plan:
                raise ValueError("Plan changed after preview. Review the geometry again.")
            try:
                os.link(candidate, target)
            except OSError as exc:
                # A removable drive may not support hard links. Exclusive
                # creation still forbids replacing a pre-existing plan.
                if exc.errno not in (errno.EPERM, errno.ENOTSUP, errno.ENOSYS):
                    raise
                _new_file(target, self._data)
        return target


def _offset(origin, bearing, along, right=0.):
    """Signed local offset, with local east and north in WGS84 metres."""
    a = math.radians(bearing)
    position = _inverse(origin)(along*math.sin(a)+right*math.cos(a),
                                along*math.cos(a)-right*math.sin(a))
    return [round(v, 7) for v in position]


def _nav(index, command, first, position, relative):
    return dict(type="SimpleItem", autoContinue=True, doJumpId=index, command=command,
                frame=3, AltitudeMode=1, Altitude=relative, AMSLAltAboveTerrain=None,
                params=[*first, *position, relative])


def build(path, settings):
    """Prepare a separate plan using only the source geofence."""
    if not isinstance(settings, Measurements):
        raise ValueError("Supply the surveyed measurements.")
    # Canonical float measurements make CLI and form exports byte-identical.
    settings = _measurements(dict(format=FORMAT, **asdict(settings)))
    source = Path(path).expanduser().absolute()
    raw = _read_source(source)
    area = field_area.parse_area(raw)
    doc = json.loads(raw.decode("utf-8-sig"))
    if doc.get("rallyPoints", {"version":1,"points":[]}) not in (
            {"version":1,"points":[]}, {"version":2,"points":[]}):
        raise ValueError("Use a surveyed fence without competing rally points.")
    q, limits, site = settings.survey, settings.limits, settings.field
    home = [q.launch_lat, q.launch_lon]
    land = [round(q.land_lat, 7), round(q.land_lon, 7)]
    if not site.landing_height_m < q.approach_amsl < limits.survey_amsl:
        raise ValueError("Place the orbit exit above touchdown and below the survey elevation.")
    # Centre the takeoff item in the permitted interval between finishing
    # the measured climb and the near side of the hold minus response travel.
    gradient = min(math.tan(math.radians(site.climb_deg)), limits.max_climb/limits.max_ground)
    if gradient <= 0 or q.launch_amsl + site.height_error_m >= limits.low_amsl:
        raise ValueError("Check the measured climb gradient and release elevation.")
    climb = limits.survey_amsl - q.launch_amsl
    earliest = site.launch_distance_m + site.start_error_m + max(10., (climb+site.height_error_m)/gradient)
    latest = q.hold_m - abs(q.hold_radius_m) - limits.lead
    if earliest >= latest:
        raise ValueError("Surveyed hold leaves insufficient room for the climb and response distance.")
    distance = (earliest+latest)/2
    takeoff = _offset(home, site.heading_deg, distance)
    hold = _offset(home, site.heading_deg, q.hold_m)
    # To follow a clockwise orbit the centre is right of the inbound line.
    centre = _offset(land, q.approach_deg, -q.approach_m, q.approach_radius_m)
    items = [
        _nav(1, 22, [0,0,0,None], takeoff, climb),
        _nav(2, 17, [0,0,q.hold_radius_m,None], hold, climb),
        dict(type="SimpleItem", autoContinue=True, doJumpId=3, command=189, frame=2, params=[0]*7),
        _nav(4, 31, [1,q.approach_radius_m,0,1], centre, q.approach_amsl-q.launch_amsl),
        _nav(5, 21, [0,0,0,0], land, site.landing_height_m-q.launch_amsl),
    ]
    mission = dict(version=2, firmwareType=12, vehicleType=1,
                   globalPlanAltitudeMode=1, cruiseSpeed=limits.cruise_eas,
                   hoverSpeed=0., plannedHomePosition=[*home,q.launch_amsl], items=items)
    data = _encode(dict(fileType="Plan", version=1, groundStation="QGroundControl",
                        mission=mission, geoFence=doc["geoFence"],
                        rallyPoints=dict(version=1, points=[])))
    with tempfile.TemporaryDirectory() as folder:
        preview = Path(folder)/"site.plan"
        _new_file(preview, data)
        plan = field_plan.load(preview, area, limits, site)
    angle = math.remainder(plan.approach_deg-q.approach_deg, 360.)
    if abs(plan.approach_m-q.approach_m)+abs(math.radians(angle))*q.approach_m > site.start_error_m:
        raise ValueError("Approach shifted beyond position tolerance at mission precision.")
    return Draft(area, settings, plan, distance, source, sha256(raw).hexdigest(), data)


def draw(canvas, draft):
    """North-up diagram of the measured axes, approach, orbits and boundary."""
    canvas.delete("all")
    w, h = canvas.winfo_width(), canvas.winfo_height()
    if not draft or w < 200 or h < 180:
        return
    a, p, f = draft.area, draft.plan, draft.settings.field
    boundary = a._include
    if boundary.radius is None:
        xy = boundary.points
    else:
        x, y = boundary.points[0]
        r = boundary.radius
        xy = [(x-r,y-r),(x+r,y+r)]
    xs, ys = zip(*xy)
    scale = min((w-94)/(max(xs)-min(xs)), (h-60)/(max(ys)-min(ys)))
    x0 = (w-(max(xs)+min(xs))*scale)/2
    y0 = (h+(max(ys)+min(ys))*scale)/2

    def project(coord):
        x,y = a._project(coord[:2], "Plan preview")
        return x0+x*scale,y0-y*scale

    def circle(pos, radius, **kwargs):
        x,y = project(pos)
        r = radius*scale
        canvas.create_oval(x-r,y-r,x+r,y+r,**kwargs)

    base = dict(outline="#428078",fill="#deeee5",width=2)
    if boundary.radius is not None:
        circle(a.shapes[0].points[0],boundary.radius,**base)
    else:
        canvas.create_polygon(*[v for x,y in xy for v in (x0+x*scale,y0-y*scale)],**base)
    blue, rust = "#184b9e", "#a13e18"
    circle(p.anchor,p.radius_m,outline=blue,width=2)
    circle(p.approach,p.approach_radius_m,outline=rust,width=2)
    canvas.create_line(*project(p.start),*project(p.anchor),fill=blue,width=2,arrow="last")

    def final(along, right=0.):
        return project(_offset(p.land[:2],p.approach_deg,along,right))
    corners = [final(y,x*f.approach_width_m/2) for x,y in (
        (-1,-f.patch_before_m),(1,-f.patch_before_m),(1,f.patch_after_m),(-1,f.patch_after_m))]
    canvas.create_polygon(*[v for pt in corners for v in pt],fill="#ffcc91",outline=rust)
    canvas.create_line(*final(-p.approach_m),*project(p.land),fill=rust,width=2,arrow="last")
    for pos, title, colour in ((p.start,"Release",blue),(p.takeoff,"Climb",blue),
                               (p.anchor,"Hold",blue),(p.approach,"Orbit",rust),(p.land,"Land",rust)):
        x,y = project(pos)
        canvas.create_oval(x-3,y-3,x+3,y+3,fill=colour,outline="")
        canvas.create_text(x,y-14,text=title,fill=colour,font=("TkDefaultFont",10,"bold"))
    canvas.create_text(16,16,text="N ↑",anchor="w",fill="#17363c")
    metres = 10.**math.floor(math.log10(115./scale))
    canvas.create_line(16,h-18,16+metres*scale,h-18,fill="#17363c",width=3)
    canvas.create_text(16,h-32,text=f"{metres:g} m",anchor="w",fill="#17363c")


def show(parent=None, *, source="", limits=None, site=None):
    """Standalone window or modal editor returning the reviewed plan to the caller."""
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    root = tk.Tk() if parent is None else tk.Toplevel(parent)
    root.title("Raptor Bench   /   Hand-launch site builder")
    container = ttk.Frame(root,padding=14)
    container.pack(fill="both",expand=True)
    ttk.Label(container,text="Hand launch and belly landing   /   Offline plan",
              font=("TkDefaultFont",14,"bold")).pack(anchor="w")
    ttk.Label(container,text="Only the fence is copied. Existing mission items stay in the original file. "
              "This tool cannot connect to an aircraft.",wraplength=790).pack(anchor="w",pady=(4,9))
    path = tk.StringVar(root,value=str(source))
    feedback = tk.StringVar(root,value="Enter measurements for this aircraft and site, then preview the new plan.")
    chosen = None
    draft = None
    tools = ttk.Frame(container)
    tools.pack(fill="x",pady=4)
    ttk.Label(container,textvariable=path,wraplength=810).pack(anchor="w")
    tabs = ttk.Notebook(container)
    tabs.pack(fill="both",expand=True,pady=8)
    terrain_glide = tk.BooleanVar(root,value=(site or {}).get("terrain_glide") is True)
    groups = []
    for title, fields, data in [
            ("Surveyed positions", FIELDS, {}), ("Tested limits",local_guidance.FIELDS,limits or {}),
            ("Hand + belly",field_plan.FIELDS,site or {})]:
        tab = ttk.Frame(tabs,padding=12)
        tabs.add(tab,text=title)
        variables = {}
        groups.append(variables)
        half = (len(fields)+1)//2
        for i,(key,label) in enumerate(fields):
            row, col = i%half, (i//half)*2
            variables[key] = tk.StringVar(root,value=str(data.get(key,"")))
            ttk.Label(tab,text=label,wraplength=260).grid(row=row,column=col,sticky="w",pady=3)
            ttk.Entry(tab,width=15,textvariable=variables[key]).grid(
                row=row,column=col+1,sticky="ew",padx=(8,18),pady=3)
        if fields is FIELDS:
            ttk.Label(tab,text="Use a positive radius for clockwise travel or a negative one for counterclockwise. "
                      "Measure the distance to the hold centre along the throw bearing. Measure approach length from "
                      "the tangent exit to the intended touchdown. Enter the patch elevation under Hand + belly.",
                      wraplength=735,justify="left").grid(row=half+1,column=0,columnspan=4,pady=16,sticky="w")
        elif fields is field_plan.FIELDS:
            ttk.Checkbutton(tab,variable=terrain_glide,
                            text="Terrain-relative glide over a surveyed level final approach (FW_LND_USETER = 2)"
                            ).grid(row=half+1,column=0,columnspan=4,pady=8,sticky="w")
    review = ttk.Frame(tabs,padding=8)
    tabs.add(review,text="Plan review")
    diagram = tk.Canvas(review,width=740,height=320,background="#f3f6f2",highlightthickness=0)
    diagram.pack(fill="both",expand=True)
    diagram.bind("<Configure>",lambda _:draw(diagram,draft))
    ttk.Label(review,text="Blue shows the launch axis and hold. Orange shows the orbit, tangent and patch. "
              "The return path depends on where the survey ends.",wraplength=765).pack(anchor="w")
    ttk.Label(container,textvariable=feedback,wraplength=800,justify="left").pack(anchor="w",pady=(2,6))
    actions = ttk.Frame(container)
    actions.pack(fill="x")

    def alert(error):
        messagebox.showwarning("Check the site measurements",str(error),parent=root)

    def reset(*_):
        nonlocal draft
        draft = None
        save_button.configure(state="disabled")
        diagram.delete("all")
        feedback.set("Preview again after changing the measurements or fence.")

    def choose():
        filename = filedialog.askopenfilename(parent=root,filetypes=[("QGroundControl plan","*.plan")])
        if filename:
            try:
                field_area.load_area(filename)
                terrain_glide.set(False)
                path.set(filename)
            except Exception as exc:
                alert(exc)

    def collect():
        typed = []
        for variables,kind,fields in zip(groups,(Survey,local_guidance.Limits,field_plan.Site),
                                         (FIELDS,local_guidance.FIELDS,field_plan.FIELDS)):
            values = {}
            for key, label in fields:
                try:
                    values[key] = _number(float(variables[key].get().strip().replace(",",".")),label)
                except ValueError as exc:
                    raise ValueError(f"Enter a number for {label}.") from exc
            if kind is field_plan.Site:
                values["terrain_glide"] = terrain_glide.get()
            typed.append(kind(**values))
        return Measurements(*typed)

    def measurements(save):
        opts = dict(parent=root,filetypes=[("Local measurements","*.json")])
        try:
            if save:
                profile = collect()
                filename = filedialog.asksaveasfilename(defaultextension=".json",**opts)
                if filename:
                    profile.save(filename)
                return
            filename = filedialog.askopenfilename(**opts)
            if not filename:
                return
            data = _read_json(filename)
            if "format" in data:
                m = _measurements(data)
                terrain_glide.set(m.field.terrain_glide)
                assignments = zip(groups,(m.survey,m.limits,m.field))
            else:
                assignments = [(groups[1],_parse(local_guidance.Limits,local_guidance.FIELDS,data))]
            for variables,obj in assignments:
                for key,var in variables.items():
                    var.set(str(getattr(obj,key)))
        except Exception as exc:
            alert(exc)

    def preview():
        nonlocal draft
        reset()
        try:
            draft = build(path.get(),collect())
            tabs.select(review)
            draw(diagram,draft)
            feedback.set(f"{draft.plan.report} Takeoff item {draft.takeoff_m:.1f} m from release. "
                         "Review the complete site, wind and obstacle clearance independently.")
            save_button.configure(state="normal")
        except Exception as exc:
            alert(exc)

    def save():
        nonlocal chosen
        if draft is None:
            return
        try:
            name = filedialog.asksaveasfilename(parent=root,filetypes=[("QGroundControl plan","*.plan")],
                                                defaultextension=".plan")
            if name:
                target = draft.save(name)
                chosen = target,draft
                messagebox.showinfo("Local plan saved",f"{target}\nReview and upload separately in QGroundControl. "
                                    "PX4 mission, fence and parameter checks are still required.",parent=root)
                root.destroy()
        except Exception as exc:
            alert(exc)

    for name, action in (("Choose fence…",choose),("Open measurements or limits…",lambda:measurements(False)),
                         ("Save measurements as…",lambda:measurements(True))):
        ttk.Button(tools,text=name,command=action).pack(side="left",padx=(0,8))
    ttk.Button(actions,text="Preview and check",command=preview).pack(side="left")
    save_button = ttk.Button(actions,text="Save new plan…",command=save,state="disabled")
    save_button.pack(side="left",padx=8)
    ttk.Button(actions,text="Cancel",command=root.destroy).pack(side="right")
    for variable in (path, terrain_glide, *(v for group in groups for v in group.values())):
        variable.trace_add("write", reset)
    if parent is None:
        root.mainloop()
    else:
        root.transient(parent)
        root.wait_visibility()
        root.grab_set()
        parent.wait_window(root)
    return chosen


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fence", type=Path)
    parser.add_argument("--measurements", type=Path)
    parser.add_argument("--output", type=Path)
    options = parser.parse_args(args)
    if not any(vars(options).values()):
        show()
        return
    if not options.fence or not options.measurements:
        parser.error("Provide --fence and --measurements together. Omit --output for a preview.")
    try:
        draft = build(options.fence, load_measurements(options.measurements))
        print(draft.plan.report)
        if options.output:
            print("Saved",draft.save(options.output))
    except (OSError,ValueError,RecursionError,OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
