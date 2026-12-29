"""Offline screening of a field plan against a separately measured survey.

Usage: python corridor_review.py STATION.json MISSION.plan SURVEY.csv REPORT.html
Without arguments, use the local file picker. Never changes flight settings.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from hashlib import sha256
from html import escape
import io
import json
import math
import os
from pathlib import Path
import sys

from shapely import get_num_coordinates, union_all
from shapely.geometry import LineString, Point, Polygon

if __package__:
    from . import field_area, field_plan, local_guidance, station_preset
    from .survey_map import _plane
else:
    import field_area, field_plan, local_guidance, station_preset
    from survey_map import _plane


HEADER = ("kind","lat","lon","top_amsl_m","radius_m","xy_error_m","z_error_m")
TYPES = ("terrain","obstacle","survey")
# Circumscribe flight geometry. Inscribe positive coverage so rounding a
# circular survey footprint never adds measured area outside the radius.
_FACTOR = 1/math.cos(math.pi/64)


@dataclass(frozen=True)
class Sample:
    row: int
    kind: str
    lat: float
    lon: float
    top_amsl_m: float
    radius_m: float
    xy_error_m: float
    z_error_m: float


def _read(path, limit):
    path = Path(path)
    if not path.is_file():
        raise ValueError(f"Choose a local file for {path.name}.")
    with path.open("rb") as f:
        data = f.read(limit+1)
    if len(data)>limit:
        raise ValueError(f"File too large for this review. Check {path.name}.")
    return data


def measurements(raw):
    stream = csv.reader(io.StringIO(raw.decode("utf-8-sig"),newline=""),strict=True)
    if tuple(next(stream,[]))!=HEADER:
        raise ValueError("Expected survey columns in this order. "+", ".join(HEADER))
    rows = []
    for line in stream:
        number = stream.line_num
        try:
            if len(line)!=len(HEADER) or line[0] not in TYPES:
                raise ValueError
            values = tuple(map(float,line[1:]))
            s = Sample(number,line[0],*values)
            if (not all(map(math.isfinite,values)) or abs(s.lat)>80 or abs(s.lon)>180
                    or not -1000<=s.top_amsl_m<=20000
                    or not all(0<=x<=10000 for x in values[3:])):
                raise ValueError
        except ValueError as exc:
            raise ValueError(f"Check survey row {number}, coordinates, heights and uncertainties.") from exc
        rows.append(s)
        if len(rows)>20000:
            raise ValueError("Use a local survey with at most 20,000 rows.")
    if not rows:
        raise ValueError("The survey has no measurements.")
    return rows


@dataclass(frozen=True)
class Phase:
    name: str
    area: object
    low: tuple  # XY at the lower end of the height profile
    high: tuple
    low_z: float
    high_z: float
    surface: bool = False

    def floor(self, point, reach):
        """Lowest nominal altitude along the expanded sample's projection."""
        if self.high_z == self.low_z:
            return self.low_z
        distance = math.dist(self.low,self.high)
        along = sum((x-a)*(b-a) for x,a,b in zip(point,self.low,self.high))/distance
        fraction = min(1.,max(0.,(along-reach)/distance))
        return self.low_z + fraction*(self.high_z-self.low_z)


def _ray(point, bearing, length):
    direction = math.radians(bearing)
    return (point[0]+length*math.sin(direction),point[1]+length*math.cos(direction))


def _strip(a,b,half):
    return LineString((a,b)).buffer(half*_FACTOR,quad_segs=16)


def _disc(centre,radius):
    return Point(centre).buffer(radius*_FACTOR,quad_segs=16)


def phases(plan,site,limits):
    """Two tangent planes, each centred on its ground endpoint."""
    zero = (0.,0.)
    d = limits.half_height_m + site.height_error_m
    m = plan.margin_m
    project = _plane(plan.start[:2])
    release = _ray(zero,site.heading_deg,site.launch_distance_m + site.start_error_m)
    top = project(plan.takeoff[:2],"Takeoff")
    hold = project(plan.anchor[:2],"Survey hold")
    hold_area = _disc(hold,plan.radius_m + m)
    link = _disc(top,m).union(hold_area).convex_hull
    half = site.launch_width_m/2+m
    height = plan.anchor[2]-d
    departure = (
        Phase("Release",_strip(zero,release,half),zero,release,plan.start[2],plan.start[2],True),
        Phase("Climb",_strip(release,top,half),release,top,plan.start[2]-d,plan.takeoff[2]-d),
        Phase("Hold entry",link,top,hold,height,height),
        Phase("Hold orbit",hold_area,hold,hold,height,height))
    yield "Launch", project, departure

    project = _plane(plan.land[:2])
    centre = project(plan.approach[:2],"Recovery orbit")
    exit_point = _ray(zero,plan.approach_deg,-plan.approach_m)
    before = _ray(zero,plan.approach_deg,-site.patch_before_m)
    after = _ray(zero,plan.approach_deg,site.patch_after_m)
    width = site.approach_width_m/2
    patch = Polygon([_ray(p,plan.approach_deg+90,offset)
                     for p,offset in ((before,width),(after,width),(after,-width),(before,-width))])
    land_z = min(site.landing_height_m,plan.land[2])
    height = plan.approach[2]-d
    recovery = (
        Phase("Approach orbit",_disc(centre,plan.approach_radius_m+width+m),
              centre,centre,height,height),
        Phase("Final approach",_strip(exit_point,zero,width+m),zero,exit_point,land_z-d,height),
        Phase("Touchdown and slide",patch.buffer(m*_FACTOR,quad_segs=16),
              before,after,site.landing_height_m,site.landing_height_m,True))
    yield "Touchdown", project, recovery


def _diagram(shape, unknown, impacts):
    """Local ENU footprints, north up. All text here is numeric or static."""
    if get_num_coordinates(unknown)>32000 or len(impacts)>1000:
        return "Map omitted for a dense survey. Review the numeric table."
    xmin,ymin,xmax,ymax = shape.bounds
    scale = min(340/(xmax-xmin),155/(ymax-ymin))

    def pixel(x,y):
        return 185+scale*(x-(xmax+xmin)/2), 90-scale*(y-(ymax+ymin)/2)

    def path(obj):
        if obj.is_empty:
            return ""
        if obj.geom_type=="Polygon":
            return "".join("M"+" ".join("%.2f,%.2f"%pixel(x,y) for x,y in ring.coords)+"Z"
                           for ring in (obj.exterior,*obj.interiors))
        return "".join(path(item) for item in getattr(obj,"geoms",()))

    markers = "".join('<circle cx="%.2f" cy="%.2f" r="3" fill="#9d2025"/>'%pixel(x,y)
                      for x,y in impacts)
    border = path(shape)
    return ('<svg viewBox="0 0 370 180" role="img" aria-label="Local survey footprint">'
            f'<path fill="#9acdc9" d="{border}"/><path fill-rule="evenodd" fill="#ffdb99" '
            f'd="{path(unknown)}"/><path fill="none" stroke="#173538" d="{border}"/>'
            f'{markers}</svg>')


def _screen(phase, points, site):
    covered, flags = [], []
    impacts = []
    count = 0
    for s,xy in points:
        reach = s.radius_m+s.xy_error_m
        centre = Point(xy)
        if phase.area.distance(centre)>reach:
            continue
        count += 1
        # Always check the full expanded hazard even for a rejected survey disc.
        if s.kind=="survey" and s.radius_m>s.xy_error_m:
            disc = centre.buffer(s.radius_m-s.xy_error_m,quad_segs=16)
            covered.append(phase.area.intersection(disc))
        floor = phase.floor(xy,reach+site.scatter_m+site.start_error_m)
        upper = s.top_amsl_m+s.z_error_m
        note = ""
        if phase.surface:
            if s.kind=="obstacle":
                note = "Object overlaps a ground footprint"
            elif upper>floor+site.height_error_m:
                note = "Possible protrusion above surface tolerance"
            elif s.kind=="terrain" and s.top_amsl_m-s.z_error_m<floor-site.height_error_m:
                note = "Possible depression below surface tolerance"
        elif upper>=floor:
            note = "Upper elevation reaches nominal flight band"
        if note:
            flags.append(dict(row=s.row,kind=s.kind,upper=upper,reference=floor,reason=note))
            if len(impacts)<=1000:
                # Mark the closest point of this footprint to the record.
                hit = centre if phase.area.covers(centre) else phase.area.exterior.interpolate(
                    phase.area.exterior.project(centre))
                impacts.append((hit.x,hit.y))
    unknown = phase.area.difference(union_all(covered)) if covered else phase.area
    sample = unknown.representative_point() if not unknown.is_empty else None
    return dict(name=phase.name,area_m2=phase.area.area,unknown_m2=unknown.area,
                example_unknown_xy=None if sample is None else (sample.x,sample.y),
                contacts=count,flags=flags,diagram=_diagram(phase.area,unknown,impacts))


def review(station,mission,survey):
    """Only numeric geometry and the plan fingerprint are needed from a preset.

    Explicit paths allow offline review before camera/bridge installation. Never
    follow embedded device, executable, weight or camera paths from the JSON.
    """
    raw = _read(station,65536)
    info = json.loads(raw,object_pairs_hook=station_preset._unique)
    if (not isinstance(info,dict) or info.get("format")!=station_preset.FIELD_FORMAT
            or not isinstance(info.get("files"),dict)):
        raise ValueError("Choose a saved Hand + belly station.")
    station_preset._numbers(info.get("limits"),local_guidance.FIELDS)
    station_preset._numbers(info.get("field"),field_plan.FIELDS)
    limits = local_guidance.Limits(**info["limits"])
    site = field_plan.Site(**info["field"])
    digest = sha256(_read(mission,2_097_152)).hexdigest()
    if digest!=info["files"].get("fence"):
        raise ValueError("The mission file does not match the saved station fingerprint.")
    area = field_area.load_area(mission)
    plan = field_plan.load(mission,area,limits,site)
    if sha256(_read(mission,2_097_152)).hexdigest()!=digest:
        raise ValueError("The mission changed during review.")
    data = _read(survey,8_388_608)
    rows = measurements(data)
    result = []
    for origin,project,group in phases(plan,site,limits):
        points = [(row,project((row.lat,row.lon),f"Survey row {row.row}")) for row in rows]
        result.extend(dict(_screen(p,points,site),origin=origin) for p in group)
    return dict(station_sha256=sha256(raw).hexdigest(),plan_sha256=digest,
                survey_sha256=sha256(data).hexdigest(),rows=len(rows),phases=result,
                tolerance_m=site.height_error_m)


def render(result):
    chunks = ["""<!doctype html><html lang="en"><meta charset="utf-8">
<title>Raptor Bench · Field corridor review</title>
<style>body{font:16px/1.5 system-ui;color:#163536;max-width:980px;margin:3rem auto;padding:0 1rem}
h1,h2{color:#145c54}table{border-collapse:collapse;width:100%}td,th{text-align:left;padding:.45rem;
border-bottom:1px solid #d5dedc}th{background:#eef6f4}strong{color:#873607}code{overflow-wrap:anywhere}
section{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:1rem}
figure{margin:0;border:1px solid #d5dedc;padding:.5rem;break-inside:avoid}
svg{width:100%;display:block}
</style><body><h1>Field corridor review</h1>
<strong>Offline survey screening only. No flight clearance.</strong>
<p>Inspect each flagged row and each unknown area. Even full mapped coverage depends on the accuracy,
scope and date of your survey. Footprints can overlap. Do not sum their areas.</p>
<table><tr><th>Phase</th><th>Area m²</th><th>Unknown m²</th><th>Unknown sample, east / north (m)</th>
<th>Rows touching</th><th>Flags</th></tr>"""]
    for phase in result["phases"]:
        xy = phase["example_unknown_xy"]
        where = f'{xy[0]:+.2f} / {xy[1]:+.2f} from {phase["origin"].lower()}' if xy else "—"
        area = phase["unknown_m2"]
        unknown = f"{area:.2f}" if not 0<area<.01 else "&lt;0.01"
        chunks.append(f'<tr><td>{escape(phase["name"])}</td><td>{phase["area_m2"]:.1f}</td>'
                      f'<td>{unknown}</td><td>{where}</td><td>{phase["contacts"]}</td>'
                      f'<td>{len(phase["flags"])}</td></tr>')
    chunks.append(f"""</table><p>Unknown means outside a declared full survey disc after horizontal
error. Point samples, bare terrain and individual obstacles cannot establish coverage. The example
is one location in the gap. Ground elevation tolerance is ±{result["tolerance_m"]:g} m.
References are either nominal ground levels or the lower edge of a modelled flight band.
The final approach and climb bands may intersect the ground near contact.</p>""")
    chunks.append("""<h2>Survey footprints</h2><p>North is up. Each footprint has its own scale.
Amber shows unknown coverage. Teal shows declared survey coverage. Red dots indicate flagged
measurements at their nearest footprint location. Dots can overlap.</p><section>""")
    for phase in result["phases"]:
        chunks.append(f'<figure><figcaption>{escape(phase["name"])}</figcaption>{phase["diagram"]}</figure>')
    chunks.append("</section>")
    for p in result["phases"]:
        if p["flags"]:
            chunks.append(f'<h2>{escape(p["name"])}</h2><table><tr><th>CSV line</th><th>Kind</th>'
                          '<th>Upper m AMSL</th><th>Reference m AMSL</th><th>Review reason</th></tr>')
            for f in p["flags"]:
                chunks.append(f'<tr><td>{f["row"]}</td><td>{escape(f["kind"])}</td>'
                              f'<td>{f["upper"]:.3f}</td><td>{f["reference"]:.3f}</td>'
                              f'<td>{escape(f["reason"])}</td></tr>')
            chunks.append("</table>")
    chunks.append("""<p>Verify the surface and dynamic hazards separately. This model omits wind, flare,
PX4 acceptance tolerances, touchdown nudges, return transit, aborts and actual flight paths.
See CORRIDOR_REVIEW.md for the geometry and CSV definitions.</p>""")
    chunks.append(f'<h2>Input fingerprints</h2><p>{result["rows"]} survey rows</p>')
    for key in ("station","plan","survey"):
        chunks.append(f'<p>{key.title()} SHA-256 <code>{escape(result[key+"_sha256"])}</code></p>')
    return "".join(chunks)+"</body></html>"


def export(station,mission,survey,output):
    output = Path(output)
    if output.suffix.lower()!=".html":
        raise ValueError("Choose a new .html file.")
    report = render(review(station,mission,survey))
    with open(output,"x",encoding="utf-8",opener=lambda p,f:os.open(p,f,0o600)) as stream:
        stream.write(report)
    return output


def desktop():
    from tkinter import Tk, filedialog, messagebox, ttk
    from concurrent.futures import ThreadPoolExecutor
    root = Tk()
    root.withdraw()
    try:
        paths = []
        for title,pattern in (("Choose saved Hand + belly station","*.json"),
                              ("Choose matching original mission and fence","*.plan"),
                              ("Choose measured survey","*.csv")):
            selected = filedialog.askopenfilename(parent=root,title=title,filetypes=[(title,pattern)])
            if not selected:
                return
            paths.append(selected)
        output = filedialog.asksaveasfilename(parent=root,title="Save as a new private report",
                                              defaultextension=".html",filetypes=[("New report","*.html")])
        if not output:
            return
        root.title("Field corridor review")
        ttk.Label(root,text="Checking coverage and measured heights…",padding=22).pack()
        root.protocol("WM_DELETE_WINDOW",lambda:None)
        root.deiconify()
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(export,*paths,output)
            def done():
                if result.done():
                    root.quit()
                else:
                    root.after(100,done)
            root.after(100,done)
            root.mainloop()
            destination = result.result()
        messagebox.showinfo("Field corridor review",f"Review the offline report in\n{destination}",parent=root)
    except Exception as exc:
        messagebox.showerror("Could not review the corridor",str(exc),parent=root)
    finally:
        root.destroy()


def main(argv=None):
    if argv is None:
        argv = sys.argv[1:]
    if not argv:
        return desktop()
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("station","mission","survey","output"):
        parser.add_argument(name,type=Path)
    args = parser.parse_args(argv)
    try:
        print(export(args.station,args.mission,args.survey,args.output))
    except (OSError,ValueError,csv.Error) as exc:
        parser.error(str(exc))


if __name__=="__main__":
    main()
