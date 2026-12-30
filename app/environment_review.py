"""Offline inspection of Raptor Bench guidance logs.

The user can supply a reference terrain grid for the same local XY frame.
Nothing in this module contacts devices, infers free space or drives flight.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import tempfile
import webbrowser

GRID = 2.0
MAX_CELLS = 100_000
TERRAIN_HEADER = ('east_m','north_m','terrain_amsl_m')


def number(v, low, high):
    if type(v) not in (int,float) or not low <= v <= high:
        raise ValueError("Invalid or missing numeric measurement.")
    return v


def integer(v, low, high):
    if type(v) is not int:
        raise ValueError("Invalid measurement count.")
    return number(v, low, high)


def tile(east, north):
    return math.floor(east/GRID),math.floor(north/GRID)


def terrain_file(path):
    """Match only the same measured tile. Do not interpolate absent heights."""
    if path is None:
        return {}
    values = {}
    if Path(path).stat().st_size>16_000_000:
        raise ValueError("Terrain CSV too large for this review.")
    with Path(path).open(encoding="utf-8-sig",newline="") as stream:
        rows=csv.reader(stream,strict=True)
        if tuple(next(rows,[]))!=TERRAIN_HEADER:
            raise ValueError("Expected "+", ".join(TERRAIN_HEADER))
        for row in rows:
            east,north,height=map(float,row)
            key=tile(number(east,-1e6,1e6),number(north,-1e6,1e6))
            if key in values or len(values)>=MAX_CELLS:
                raise ValueError("Use a single terrain reference per 2 m tile, at most 100,000 tiles.")
            values[key]=number(height,-1000,20000)
    if not values:
        raise ValueError("Missing terrain measurements.")
    return values


@dataclass
class Cell:
    points: int = 0
    tagged: int = 0
    scans: int = 0
    first: int = 0
    last: int = 0
    low: float = math.inf
    high: float = -math.inf

    def add(self, sweep, altitude, tagged):
        self.points+=1
        self.tagged+=int(bool(tagged))
        self.low=min(self.low,altitude)
        self.high=max(self.high,altitude)
        if sweep!=self.last:
            self.scans+=1
            self.first=self.first or sweep
            self.last=sweep


@dataclass
class Review:
    terrain: dict = field(default_factory=dict)
    voxels: dict = field(default_factory=dict)
    path: list = field(default_factory=list)
    # How often each relative bearing fell short of the entire local horizon.
    short: list = field(default_factory=lambda:[0]*72)
    available: int = 0
    known: int = 0
    missing: int = 0
    raw: int = 0
    null: int = 0
    tagged: int = 0
    nearest: float | None = None
    lowest_known: int = 72
    rejected: int = 0

    def update(self, row):
        if 'rejected' in row:
            self.rejected+=1
        elif 'seq' not in row:
            return  # Phase record, launch or recovery observation.
        pose=row['pose']
        sweep=integer(row['sweep'],1,10**12)
        known=integer(row['sampled_sectors'],0,72)
        dist=row['nearest_m']
        if dist is not None:
            number(dist,0,100.1)
            self.nearest=dist if self.nearest is None else min(dist,self.nearest)
        if self.path:
            previous=self.path[-1][0]
            if sweep<=previous:
                raise ValueError("Use one continuous guidance log.")
            self.missing+=sweep-previous-1
        stamp=number(pose['stamp'],0,1e12)
        dt=number(row['scan_mid_s'],0,1e12)-stamp
        if abs(dt)>.15:
            raise ValueError("Pose and sweep times disagree.")
        # First-order translation to the estimated sweep midpoint. Attitude
        # already levelled by the scanner. No per-pulse motion compensation.
        def shifted(axis,speed):
            return number(pose[axis],-1e6,1e6)+dt*number(pose[speed],-1000,1000)
        east=shifted('east','east_mps')
        north=shifted('north','north_mps')
        altitude=shifted('alt','climb')
        yaw=number(pose['yaw'],-math.tau,math.tau)
        c,s=math.cos(yaw),math.sin(yaw)
        self.known+=known
        self.lowest_known=min(self.lowest_known,known)
        self.path.append([sweep,round(east,2),round(north,2),round(altitude,2),known,dist,None])
        rec=row.get('environment')
        if rec is None:
            return
        if integer(rec['schema'],1,1)!=1:
            raise ValueError("Unknown scanner schema.")
        total=integer(rec['total'],0,50000)
        null=integer(rec['nulls'],0,total)
        tagged=integer(rec['tagged'],0,total-null)
        horizon=number(rec['horizon_m'],.001,45.)
        limit=number(rec['limit_m'],horizon,45.)
        number(rec['half_height_m'],.001,limit)
        samples=rec['samples_fru_cm_tag']
        ranges=rec['ranges_cm']
        if (not isinstance(ranges,list) or len(ranges)!=72 or
                not isinstance(samples,list) or len(samples)>min(216,total-null)):
            raise ValueError("Incomplete coverage or excess map samples.")
        self.available+=1
        self.raw+=total
        self.null+=null
        self.tagged+=tagged
        supported=0
        for i,value in enumerate(ranges):
            if integer(value,0,math.ceil(limit*100))<horizon*100:
                self.short[i]+=1
            else:
                supported+=1
        if supported>known:
            raise ValueError("Scanner counts disagree.")
        self.path[-1][-1]=supported
        for sample in samples:
            if not isinstance(sample,list) or len(sample)!=4:
                raise ValueError("Invalid scanner sample.")
            f,r,h=(integer(x,-4500,4500)/100 for x in sample[:3])
            tag=integer(sample[3],0,255)
            if math.hypot(f,r,h)>limit+.01:
                raise ValueError("Map sample beyond logged range.")
            e,n,z=east+f*s+r*c,north+f*c-r*s,altitude+h
            key=(*tile(e,n),math.floor(z))
            if key not in self.voxels:
                if len(self.voxels)>=MAX_CELLS:
                    raise ValueError("Review a shorter segment with at most 100,000 occupied cells.")
                self.voxels[key]=Cell()
            self.voxels[key].add(sweep,z,tag)

    def cells(self):
        for (i,j,k),cell in sorted(self.voxels.items()):
            ground=self.terrain.get((i,j))
            above=None if ground is None else round(cell.high-ground,2)
            yield [(i+.5)*GRID,(j+.5)*GRID,k+.5,cell.points,cell.tagged,cell.scans,
                   cell.first,cell.last,round(cell.low,2),round(cell.high,2),ground,above]


def read(path,terrain=None):
    """Handle a bounded local log without evaluating any recorded strings."""
    path=Path(path)
    if not path.is_file() or path.stat().st_size>512*1024*1024:
        raise ValueError("Select a local guidance log no larger than 512 MiB.")
    survey=Review(terrain_file(terrain))
    with path.open('rb') as stream:
        line=0
        while raw:=stream.readline(65537):
            line+=1
            if len(raw)>65536 or len(survey.path)>=100000:
                raise ValueError("Log exceeds the review limits. Use a shorter recorded segment.")
            try:
                row=json.loads(raw)
                if not isinstance(row,dict):
                    raise ValueError("Unexpected log row.")
                survey.update(row)
            except (ValueError,TypeError,KeyError,OverflowError,RecursionError) as exc:
                raise ValueError(f"Check scanner and pose evidence at line {line}.") from exc
    if not survey.path:
        raise ValueError("No guidance observations found.")
    return survey


def save(review,folder):
    """Only numeric data goes into the portable report. Preserve the source."""
    folder=Path(folder)
    folder.mkdir()
    with (folder/'coverage.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['sweep','east_m','north_m','altitude_amsl_m','sampled_sectors',
                         'nearest_horizontal_bound_m','sectors_to_horizon'])
        writer.writerows(review.path)
    cells=list(review.cells())
    with (folder/'cells.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['centre_east_m','centre_north_m','centre_amsl_m','samples','tagged',
                         'sweeps','first_sweep','last_sweep','low_amsl_m','high_amsl_m',
                         'terrain_amsl_m','highest_minus_terrain_m'])
        writer.writerows(cells)
    if cells:
        with (folder/'cells.ply').open('x',encoding='ascii') as stream:
            stream.write('ply\nformat ascii 1.0\ncomment Cell centres in metres, local east north AMSL\n')
            stream.write(f'element vertex {len(cells)}\nproperty double x\nproperty double y\nproperty double z\n')
            stream.write('property int samples\nproperty int tagged\nend_header\n')
            for cell in cells:
                stream.write(' '.join(map(str,cell[:5]))+'\n')
    data=dict(cells=cells,path=review.path,short=review.short,available=review.available,
              raw=review.raw,nulls=review.null,tagged=review.tagged,missing=review.missing,
              rejected=review.rejected,known=review.known,lowest=review.lowest_known,nearest=review.nearest)
    output=folder/'environment.html'
    output.write_text(PAGE.replace('@@DATA@@',json.dumps(data,allow_nan=False,separators=(',',':'))),
                      encoding='utf-8')
    return output


PAGE="""<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Environment review · Raptor Bench</title>
<style>
*{box-sizing:border-box}body{max-width:1120px;margin:32px auto;padding:0 20px;font:16px/1.5 system-ui;color:#17364a;background:#edf3f4}
article{padding:1.2rem;border-radius:12px;background:white;margin-top:18px}h1,h2{line-height:1.2;margin:.4rem 0}p{margin:.65rem 0}
small{color:#38675d;letter-spacing:1.5px;font-weight:bold}canvas{display:block;width:100%;margin:12px 0}
select,input{font:inherit;vertical-align:middle}label{margin-right:1rem;display:inline-block}output{font-variant-numeric:tabular-nums}
#location{display:block;min-height:3em;font-size:.95rem}summary{cursor:pointer}a{color:#045e58}
</style>
<small>RAPTOR BENCH &nbsp; / &nbsp; SCANNER REVIEW</small>
<h1>What the scanner recorded</h1>
<p>Offline estimates from guidance records, including previews. Empty space on this map means unknown.
The scanner cannot tell vegetation, wires, animals and terrain apart.</p>
<article><h2>Coverage</h2><p id="quality"></p>
<canvas id="coverage" width="1000" height="174" aria-label="Percentage of logged scans falling short of the local horizon in each relative direction"></canvas>
<p id="sectors"></p></article>
<article><h2>Measured surfaces</h2><p id="stats"></p>
<label>View <select id="plane"><option>North up</option><option>East and height</option><option>North and height</option></select></label>
<label>Colour <select id="shade"><option>Elevation</option><option>Difference from terrain</option><option>Repeated observations</option></select></label>
<label><input id="tag" type="checkbox" checked> Include tagged cells</label>
<canvas width="1000" height="500" id="map" aria-label="Scanner cells and aircraft observations in local metres"></canvas>
<output id="location" aria-live="polite"></output><p id="legend"></p>
<p>The black dots show aircraft positions at logged sweeps. Orange shows cells containing tagged returns.
Select a point for the nearest measured cell or use <a href="cells.csv">cells.csv</a> and <a href="coverage.csv">coverage.csv</a>.</p></article>
<article><details><summary>How to read this map</summary>
<p>Each local cell is 2 m east by 2 m north by 1 m high. Each logged sweep stores a selection of close echoes at different heights.
A point represents a cell centre. The cell's low and high values are extrema across the session. A cell can include several objects.
The terrain comparison uses a separately measured reference in the same horizontal tile when supplied.
Negative differences may indicate survey, timing or alignment error. Height is in metres above mean sea level.</p>
<p>Sampling, occlusion, motion, pose error and sensor timing can distort the map. Missing records can include sweeps
with no guidance transmission. Do not use the report for route planning or inferring safe clearance.</p></details></article>
<script>
const data=@@DATA@@, el=id=>document.getElementById(id), count=data.path.length, N=data.available;
const percent=(n,d)=>d?(100*n/d).toFixed(1)+'%':'unknown';
el('quality').textContent=count+' logged sweeps · '+data.rejected+' planner rejections · '+data.missing+' intervening sweeps absent · '+(data.known/count).toFixed(1)+' of 72 sectors sampled on average · '+data.lowest+' minimum · nearest horizontal bound '+(data.nearest===null?'unknown':data.nearest.toFixed(2)+' m');
const ctx=el('coverage').getContext('2d');
ctx.font='16px system-ui';ctx.textAlign='center';
if(N){
 for(let i=0;i<72;i++){
  const h=data.short[(i+36)%72]*110/N;
  ctx.fillStyle='#dce6e6';ctx.fillRect(32+13*i,8,12,110);
  ctx.fillStyle='#ab4424';ctx.fillRect(32+13*i,118-h,12,h);
 }
 ctx.fillStyle='#17364a';
 ['Back','Left','Forward','Right','Back'].forEach((label,i)=>ctx.fillText(label,38+i*232,148));
 el('sectors').textContent='Red shows how often each relative bearing fell short of the full horizon over '+N+' logged profiles. Taller bars indicate poorer coverage. Forward was short in '+percent(data.short[0],N)+' of profiles. A sampled sector alone cannot establish a clear path.';
}else{
 el('coverage').hidden=true;el('coverage').style.display='none';
 el('sectors').textContent='No directional profiles in this older log. Only overall coverage and positions are available.';
}
const m=el('map'),g=m.getContext('2d');
el('stats').textContent=data.cells.length+' cells · '+data.raw+' raw points · '+data.nulls+' nulls · '+data.tagged+' tagged nonzero returns';
let drawn=[];
function render(){
 let view=el('plane').selectedIndex,kind=el('shade').selectedIndex;
 let i=view===2?1:0,j=view===0?1:2;
 let pts=data.cells.filter(p=>el('tag').checked||p[4]===0);
 let vals=p=>kind===0?p[2]:kind===1?p[11]:p[5];
 let a=Infinity,b=-Infinity,c=Infinity,d=-Infinity,lo=Infinity,hi=-Infinity;
 function bounds(p,k){a=Math.min(a,p[i+k]);b=Math.max(b,p[i+k]);c=Math.min(c,p[j+k]);d=Math.max(d,p[j+k]);}
 for(let p of data.path)bounds(p,1);
 for(let p of pts){bounds(p,0);let v=vals(p);if(v!==null){lo=Math.min(lo,v);hi=Math.max(hi,v);}}
 let scale=Math.min(930/Math.max(1,b-a),420/Math.max(1,d-c));
 let x=u=>500+(u-(a+b)/2)*scale,y=v=>250-(v-(c+d)/2)*scale;
 g.fillStyle='#f0f5f5';g.fillRect(0,0,1000,500);drawn=[];
 for(let p of pts){
   let v=vals(p);g.fillStyle=p[4]?'#cc571d':v===null?'#a1aeb3':'hsl('+(211-103*(v-lo)/Math.max(.001,hi-lo))+',61%,37%)';
   let u=x(p[i]),w=y(p[j]);g.fillRect(u-3,w-3,6,6);drawn.push([u,w,p]);
 }
 g.fillStyle='#142d39';
 for(let p of data.path)g.fillRect(x(p[i+1])-1,y(p[j+1])-1,2,2);
 g.font='16px system-ui';let axis=['east','north','AMSL'];
 g.fillText('Across  '+a.toFixed(1)+' to '+b.toFixed(1)+' m '+axis[i]+'      Up  '+c.toFixed(1)+' to '+d.toFixed(1)+' m '+axis[j],16,484);
 el('legend').textContent=lo===Infinity?'No measurements for this layer. Grey means missing reference.':'Blue to green spans '+lo+' to '+hi+(kind===2?' sweeps':' m')+'. Grey means missing reference.';
 el('location').textContent=pts.length?'Choose a coloured cell.':'No mapped returns in this view.';
}
m.addEventListener('click',e=>{
 let box=m.getBoundingClientRect(),u=(e.clientX-box.left)*1000/box.width,v=(e.clientY-box.top)*500/box.height;
 let best=14,cell=null;
 for(let [x,y,p] of drawn){let d=Math.hypot(u-x,v-y);if(d<=best){cell=p;best=d;}}
 el('location').textContent=cell?'East '+cell[0]+' m · North '+cell[1]+' m · Elevation '+cell[8]+' to '+cell[9]+' m · '+cell[5]+' sweeps · '+cell[4]+' tagged · Difference from terrain '+(cell[11]===null?'unknown':cell[11]+' m'):'No cell nearby.';
});
for(let id of ['plane','shade','tag'])el(id).addEventListener('change',render);
render();
</script></html>"""


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log',type=Path,nargs='?')
    parser.add_argument('--terrain',type=Path)
    parser.add_argument('--output',type=Path,help="New directory for report files")
    args=parser.parse_args()
    root=None
    if args.log is None:
        from tkinter import Tk,filedialog,messagebox
        root=Tk()
        root.withdraw()
        selected=filedialog.askopenfilename(parent=root,title="Choose the integrated guidance log",
                                            filetypes=[("Guidance log","*.jsonl")])
        if not selected:
            return
        args.log=Path(selected)
        if args.terrain is None and messagebox.askyesno("Measured terrain",
                "Add a terrain CSV measured in this study’s local east and north coordinates?",parent=root):
            selected=filedialog.askopenfilename(parent=root,title="Choose measured terrain",
                                                filetypes=[("Terrain grid","*.csv")])
            if not selected:
                return
            args.terrain=Path(selected)
    try:
        review=read(args.log,args.terrain)
        if args.output is None:
            args.output=Path(tempfile.mkdtemp(prefix='Environment_',dir=args.log.parent))/'review'
        result=save(review,args.output)
        if root:
            messagebox.showinfo("Environment review",f"Saved the local report in\n{result}",parent=root)
            webbrowser.open(result.resolve().as_uri())
        else:
            print(result)
    except (OSError,ValueError,csv.Error) as exc:
        if root:
            messagebox.showerror("Could not review the environment",str(exc),parent=root)
        else:
            parser.error(str(exc))
    finally:
        if root:
            root.destroy()


if __name__=='__main__':
    main()
