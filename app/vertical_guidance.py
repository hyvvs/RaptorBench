"""Measured-altitude clearance and bounded altitude changes for local survey."""
import math

import numpy as np
from shapely import points

if __package__:
    from . import horizon_scan
else:
    import horizon_scan


class VerticalMap:
    """Retain a conservative height interval per occupied horizontal cell.

    A new sweep can enlarge a column but cannot clear it. A tagged return or
    one outside the tested slant range vetoes the whole column. The separate
    return-to-base map and motion veto never discount contacts by height.
    """

    def __init__(self, limits):
        self.l = limits
        self.columns = {}
        self.flat = False
        self.goal = self.key = self.sign = None

    def _remember(self, scan, at, contacts):
        l = self.l
        size = l.cell_m
        uncertainty = abs(at.stamp-scan.midpoint) if scan.midpoint is not None else 0.
        radius = size/math.sqrt(2)+l.uncertainty_m+uncertainty*l.max_ground
        error = l.uncertainty_m+uncertainty*l.max_climb
        hits = horizon_scan.occupied(scan)
        if not len(hits):
            return
        f,r,h,veto = hits.T
        c,s = math.cos(at.yaw), math.sin(at.yaw)
        x = np.rint((at.east+f*s+r*c)/size)
        y = np.rint((at.north+f*c-r*s)/size)
        # Reduce all returns, including multiple heights within one sector.
        cells, index = np.unique(np.column_stack([x,y]),axis=0,return_inverse=True)
        index = index.reshape(-1)
        low, high = np.full(len(cells),math.inf), np.full(len(cells),-math.inf)
        np.minimum.at(low,index,np.where(veto,-math.inf,at.alt+h-error))
        np.maximum.at(high,index,np.where(veto,math.inf,at.alt+h+error))
        for (i,j),a,b in zip(cells,low,high):
            key = int(i),int(j)
            lower,upper,old = self.columns.get(key,(math.inf,-math.inf,0.))
            self.columns[key] = min(lower,float(a)),max(upper,float(b)),max(old,radius)
            contacts[key] = max(contacts.get(key,0.),radius)
        if len(contacts)>20000:
            raise ValueError("Local obstacle map capacity reached.")

    def _goal(self, p, course, nominal):
        l = self.l
        s,c = math.sin(course),math.cos(course)
        need = {}
        for key,(low,high,radius) in self.columns.items():
            x,y = key[0]*l.cell_m-p.east,key[1]*l.cell_m-p.north
            along, across = x*s+y*c,abs(x*c-y*s)
            width = radius+l.margin_m
            if along < -width or along > l.scan_range_m+radius:
                continue
            if across > width+l.cell_m and key!=self.key:
                continue
            if key==self.key and (self.sign==1 and high<p.alt or self.sign==-1 and low>p.alt):
                need[key] = (self.sign,self.goal)
            # Do not infer the upper or lower extent of an obstacle that
            # straddles the aircraft. Keep the ordinary lateral veto.
            if high<p.alt and high>=min(nominal,p.alt)-l.half_height_m:
                need[key] = (1,high+1.4*l.half_height_m)
            elif low>p.alt and low<=max(nominal,p.alt)+l.half_height_m:
                need[key] = (-1,low-1.4*l.half_height_m)
            elif low<=p.alt<=high:
                return None
        if not need or len({sign for sign,_ in need.values()})!=1:
            return None
        key = max(need,key=lambda k:need[k][0]*need[k][1])
        sign, goal = need[key]
        if not l.low_amsl+l.half_height_m<=goal<=l.high_amsl-l.half_height_m:
            return None
        return key,sign,goal

    def _contacts(self,p,bottom,top):
        l = self.l
        near = [(i*l.cell_m,j*l.cell_m,r) for (i,j),(lo,hi,r) in self.columns.items()
                if hi>=bottom-l.half_height_m and lo<=top+l.half_height_m and
                math.hypot(i*l.cell_m-p.east,j*l.cell_m-p.north)<=l.horizon_m+l.margin_m+r+1]
        if not near:
            return None
        a = np.array(near)
        return points(a[:,:2]),a[:,2]

    def plan(self, p, at, course, scan, remembered, horizontal, base, nominal, dt):
        l = self.l
        if scan.vertical is None:
            # Never lose the height-independent veto of an older flat scan.
            self.flat |= bool(remembered)
        else:
            self._remember(scan,at,remembered)
        if scan.vertical is None or self.flat:
            if self.flat and scan.vertical is not None:
                rows = [(x*l.cell_m,y*l.cell_m,r) for (x,y),r in remembered.items()]
                a = np.array(rows)
                horizontal = points(a[:,:2]),a[:,2]
            return nominal,scan,horizontal,None,None
        choice = self._goal(p,course,nominal)
        self.key = self.sign = self.goal = None
        lower = max(l.low_amsl+l.half_height_m,p.alt-l.half_height_m/2,base-l.max_climb*dt)
        upper = min(l.high_amsl-l.half_height_m,p.alt+l.half_height_m/2,base+l.max_climb*dt)
        if lower>upper+1e-8:
            raise ValueError("Insufficient height response reserve.")
        action = None
        # Leave one scan-to-pose interval of vertical travel in reserve
        # while following. At the exact edge of the old half-band limit,
        # even a small change in measured altitude can put the *previous*
        # command beyond the next sweep. Keep the slew envelope on release.
        reserve = min(l.half_height_m/4,.15*l.max_climb)
        reach = l.half_height_m/2-reserve
        alt = min(upper,max(lower,min(p.alt+reach,max(p.alt-reach,nominal))))
        if choice:
            self.key,self.sign,self.goal = choice
            alt = min(upper,max(lower,self.goal))
            action = "CLIMB" if self.sign==1 else "DESCEND"
            if self.sign*(self.goal-p.alt)<=.05:
                action = "HOLD"
        projected = p.alt+p.climb*l.response_s
        def screen(target):
            bottom = min(p.alt,at.alt,projected,base,target)
            top = max(p.alt,at.alt,projected,base,target)
            if bottom<l.low_amsl+l.half_height_m or top>l.high_amsl-l.half_height_m:
                raise ValueError("Response leaves the screened altitude band.")
            band = horizon_scan.layer(scan,float(bottom-at.alt),float(top-at.alt))
            return band,self._contacts(p,bottom,top)
        band,contacts = screen(alt)
        hold = max(lower,min(upper,p.alt))
        if not band.known and abs(hold-alt)>1e-6:
            # No blind altitude change on inadequate vertical coverage.
            alt = hold
            band,contacts = screen(alt)
            action = "HOLD"
        return alt,band,contacts,action,self.goal
