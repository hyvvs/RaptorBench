"""Plan independent survey lines inside a local research area, offline.

This exports an observation layer for GIS. It contains no ordering for flight,
altitudes, turn paths, bird data, aircraft interface or executable mission.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

if __package__:
    from . import area_preview
    from .field_area import load_area
    from .survey_map import _angles, _earth, _positive
else:
    import area_preview
    from field_area import load_area
    from survey_map import _angles, _earth, _positive


def _inverse(first):
    """Inverse of survey_map._plane on the near side of the WGS84 ellipsoid."""
    lat, lon = _angles(first, "Origin")
    origin = _earth(lat, lon)
    sp, cp, sl, cl = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    east, north, up = (-sl,cl,0.), (-sp*cl,-sp*sl,cp), (cp*cl,cp*sl,sp)
    ratio = (1 - 1 / 298.257223563) ** 2

    def inner(p, q):
        return p[0]*q[0] + p[1]*q[1] + p[2]*q[2] / ratio

    a = inner(up, up)

    def convert(x, y):
        p = tuple(o+x*e+y*n for o,e,n in zip(origin,east,north))
        b, c = inner(p,up), inner(p,p) - 6378137.**2
        height = -c / (b + math.sqrt(b*b - a*c))
        X,Y,Z = (v+height*t for v,t in zip(p,up))
        return math.degrees(math.atan2(Z,ratio*math.hypot(X,Y))), math.degrees(math.atan2(Y,X))
    return convert


@dataclass(frozen=True)
class Layout:
    lines: tuple
    spacing: float
    margin: float
    direction: str
    length_m: float

    def geojson(self):
        features = []
        for i, line in enumerate(self.lines, 1):
            # Avoid a spurious line across the globe in readers that cannot
            # unwrap the dateline. The local canvas still displays this area.
            if abs(line[0][1] - line[1][1]) > 180:
                raise ValueError("A line crosses the date line. Split the study area before GIS export.")
            features.append(dict(type="Feature", properties={
                "observation_line": i, "spacing_m": self.spacing, "margin_m": self.margin,
                "axis": self.direction, "purpose": "independent survey sample"},
                geometry=dict(type="LineString", coordinates=[[lon,lat] for lat,lon in line])))
        return dict(type="FeatureCollection", features=features)

    def save(self, path):
        if Path(path).suffix.lower() != ".geojson":
            raise ValueError("Use a new .geojson file.")
        payload = json.dumps(self.geojson(), allow_nan=False, indent=2)
        with Path(path).open("x", encoding="utf-8") as stream:
            stream.write(payload+"\n")


def plan(area, spacing, margin, direction="E–W"):
    from shapely.geometry import LineString, Point, Polygon
    spacing = _positive(spacing,"Line spacing")
    margin = _positive(margin,"Map margin")
    if direction not in ("E–W", "N–S"):
        raise ValueError("Choose E–W or N–S.")
    if margin >= 10000:
        raise ValueError("The margin is too large for this study area.")
    along_x = direction == "E–W"
    inverse = _inverse(next(s.points[0] for s in area.shapes if s.inclusion))

    def region(shape, outside):
        # Round arcs in a GEOS buffer are polygonal. Compensate for chord
        # sagitta on the forbidden side. Recheck every complete line below.
        q = 48
        sec = 1. / math.cos(math.pi/(4*q))
        if shape.radius is not None:
            r = (shape.radius+margin+.05)*sec if outside else shape.radius-margin-.05
            return Point(*shape.points[0]).buffer(r, quad_segs=q)
        distance = (margin+.05)*sec
        return Polygon(shape.points).buffer(distance if outside else -distance, quad_segs=q)

    study = region(area._include, False)
    for hole in area._holes:
        study = study.difference(region(hole, True))
    if study.is_empty or not study.area:
        raise ValueError("No survey space remains inside the requested margin.")
    left,bottom,right,top = study.bounds
    low, high = (bottom, top) if along_x else (left, right)
    if spacing < (high-low)/500.:
        raise ValueError("This exceeds 500 rows. Increase spacing or split the area.")
    rows = math.ceil((high-low)/spacing)
    start = low + ((high-low)-(rows-1)*spacing)/2.
    lines, lengths = [], []

    def parts(geometry):
        if geometry.geom_type == "LineString" and geometry.length > 1e-4:
            yield geometry
        for child in getattr(geometry, "geoms", ()):
            yield from parts(child)

    for i in range(rows):
        offset = start + i*spacing
        ends = ((left-1,offset),(right+1,offset)) if along_x else ((offset,bottom-1),(offset,top+1))
        for section in parts(LineString(ends).intersection(study)):
            if len(lines) >= 1000:
                raise ValueError("More than 1,000 separate lines. Split this study area.")
            pair = tuple(inverse(*section.coords[k]) for k in (0,-1))
            area.check_route(pair, margin)
            lines.append(pair)
            lengths.append(section.length)
    if not lines:
        raise ValueError("No lines fit these settings. Change spacing or direction.")
    return Layout(tuple(lines), spacing, margin, direction, math.fsum(lengths))


def main():
    import tkinter as tk
    from tkinter import filedialog, ttk, messagebox
    root = tk.Tk()
    root.title("Raptor Bench   /   Survey lines")
    root.minsize(720,550)
    root.geometry("860x640")
    frame = ttk.Frame(root,padding=16)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame,text="Plan observation lines",font=("TkDefaultFont",16,"bold")).pack(anchor="w")
    ttk.Label(frame,text="Start with a QGroundControl study boundary. No flight route or bird location is needed.",
              wraplength=670).pack(anchor="w",pady=(4,12))
    bar = ttk.Frame(frame)
    bar.pack(fill="x")
    spacing,margin,direction = tk.StringVar(),tk.StringVar(),tk.StringVar(value="E–W")
    note = tk.StringVar(value="Open a .plan with one inclusion area and optional exclusions.")
    area = layout = path = None

    def refresh(*_):
        area_preview.draw(canvas,area,passes=layout.lines if layout else ())

    def clear(*_):
        nonlocal layout
        layout = None
        save_button.configure(state="disabled")
        note.set((path.name+"    •    Enter distances in metres and press Draw.") if path else "Choose a .plan.")
        refresh()

    def choose():
        nonlocal area, path
        selected = filedialog.askopenfilename(filetypes=[("QGroundControl plan","*.plan")])
        if not selected:
            return
        try:
            area = load_area(selected)
            path = Path(selected)
        except Exception as exc:
            area = path = None
            messagebox.showerror("Could not read the area",str(exc),parent=root)
        clear()

    def preview():
        nonlocal layout
        clear()
        if area is None:
            return
        try:
            layout = plan(area,float(spacing.get().replace(",",".")),
                          float(margin.get().replace(",",".")),direction.get())
        except Exception as exc:
            note.set("Check the two positive distances and study area. "+str(exc))
            return
        save_button.configure(state="normal")
        note.set(f"{path.name}    •    {len(layout.lines)} independent lines    •    {layout.length_m:,.1f} m in total")
        refresh()

    def save():
        value = layout
        if not value:
            return
        name = filedialog.asksaveasfilename(defaultextension=".geojson", filetypes=[("GIS data","*.geojson")])
        if name:
            try:
                value.save(name)
            except Exception as exc:
                messagebox.showerror("Use a new GIS file",str(exc),parent=root)
            else:
                note.set("Saved "+Path(name).name+"    •    Contains location coordinates.")

    ttk.Button(bar,text="Open area…",command=choose).pack(side="left")
    for title,var in (("Spacing (m)",spacing),("Margin (m)",margin)):
        ttk.Label(bar,text=title).pack(side="left",padx=(10,4))
        ttk.Entry(bar,width=7,textvariable=var).pack(side="left")
    ttk.Combobox(bar,textvariable=direction,state="readonly",values=("E–W","N–S"),width=5).pack(side="left",padx=9)
    ttk.Button(bar,text="Draw",command=preview).pack(side="left")
    save_button = ttk.Button(bar,text="Save GIS layer…",command=save,state="disabled")
    save_button.pack(side="right")
    ttk.Label(frame,textvariable=note,wraplength=665).pack(anchor="w",pady=8)
    canvas = tk.Canvas(frame,highlightthickness=0)
    canvas.pack(fill="both",expand=True)
    canvas.bind("<Configure>",refresh)
    for var in (spacing,margin,direction):
        var.trace_add("write",clear)
    ttk.Label(frame,text="Each blue line is a separate sample. The margin applies to mapped horizontal boundaries only. "
              "Connecting turns, terrain, wind, obstacle sensing and flight commands are outside this map.",
              wraplength=670).pack(anchor="w",pady=(8,0))
    root.mainloop()


if __name__ == "__main__":
    main()
