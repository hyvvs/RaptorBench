"""Flight evidence and early return budget. No commands or device access."""
from collections import deque
import math


class Budget:
    """Use observations of the lower of two battery reports.
    Estimates may only shorten the survey. Keep reserve and return floors.
    """
    def __init__(self):
        self.history=deque(maxlen=240)
        self.report={}
        self.triggered=False

    def update(self,now,pct,reserve,return_floor,recovery_s,reported_s=None):
        if not (math.isfinite(now) and 0<=pct<=100 and 0<reserve<return_floor<100
                and 0<recovery_s<math.inf):
            raise ValueError('Invalid return budget input.')
        if self.history and (now<self.history[-1][0] or now-self.history[-1][0]>4.):
            self.history.clear()
        if not self.history or now-self.history[-1][0]>=.5:
            self.history.append((now,pct))
        while self.history and now-self.history[0][0]>120:
            self.history.popleft()
        # Ignore short transients and a single quantised percent change.
        # Take the greater of long and recent rates including rounding error.
        rates=[]
        for window in (30,120):
            recent=[(t,x) for t,x in self.history if t>=now-window]
            if not recent:
                continue
            t0,start=recent[0]
            elapsed=now-t0
            if elapsed>=20 and start-pct>=2:
                rates.append((start-pct+1)/elapsed)
        rate=max(rates,default=None)
        estimates=[]
        if rate:
            estimates.append(max(0.,(pct-reserve)/rate))
        if reported_s is not None and 0<reported_s<math.inf and pct>0:
            estimates.append(max(0.,reported_s*(pct-reserve)/pct))
        available=min(estimates,default=None)
        self.triggered |= pct<=return_floor or (available is not None and available<=recovery_s)
        self.report=dict(remaining_pct=pct,draw_pct_min=rate*60 if rate else None,
                         time_to_reserve_s=available,recovery_budget_s=recovery_s,
                         survey_budget_s=max(0.,available-recovery_s) if available is not None else None,
                         return_due=self.triggered)
        return self.triggered


class LinkWatch:
    """One-session, pre-send watchdog. Reading its report grants no authority.

    Compare local receipt time against the PX4 boot clock separately for
    attitude and position. Only *extra* latency relative to the quickest
    observed packet is measurable, without assuming synchronized clocks.
    """
    def __init__(self, deadlines):
        self.deadlines = dict(deadlines)
        self._previous = {}
        self._source = {}
        self._seq = self._now = None
        self.failure = self.report = None

    def _stop(self, reason):
        self.failure = "Survey watchdog stopped. " + reason
        self.report = dict(state='stop', reason=reason)
        raise ValueError(self.failure)

    def check(self, pilot, channel, now, oldest, response_s):
        if self.failure:
            raise ValueError(self.failure)
        def finite(x):
            return type(x) in (float, int) and math.isfinite(x)
        if not (finite(now) and finite(response_s) and response_s>0
                and (self._now is None or now>=self._now)):
            self._stop('Invalid companion clock or response budget.')
        if (type(channel.seq) is not int or
                channel.seq != (0 if self._seq is None else self._seq+1)):
            self._stop('Missing or repeated guidance transmission.')
        margins, delays, tight = {}, {}, []

        def check_age(name, stamp, budget, extra=0., exclusive=False):
            if not (finite(stamp) and self._previous.get(name, stamp)<=stamp<=now):
                self._stop(f'{name} missing or timestamp reversed.')
            age = now-stamp+extra
            if age>budget or (exclusive and age>=budget):
                self._stop(f'{name} age {age*1000:.2f} ms exceeds available {budget*1000:g} ms.')
            self._previous[name] = stamp
            margins[name] = budget-age
            if age>=.8*budget:
                tight.append(name)

        check_age('bridge', channel.received, .35)
        check_age('evidence', oldest, min(.35, response_s))
        if channel.seq:
            check_age('guidance', channel.sent, .25, exclusive=True)
            if channel.sent < self._now:
                self._stop('Guidance timestamp precedes its review.')
        seen = getattr(getattr(pilot, 'link', None), 'seen', None)
        if not isinstance(seen, dict):
            self._stop('No MAVLink observations.')
        for kind, budget in self.deadlines.items():
            row = seen.get(kind)
            if not (isinstance(row, tuple) and len(row)==3 and finite(row[0])
                    and type(row[1]) is int and row[1]>0 and row[2] is not None):
                self._stop(f'{kind} observation missing or invalid.')
            stamp, counter, packet = row
            delay = 0.
            if kind in ('ATTITUDE', 'GLOBAL_POSITION_INT'):
                boot = getattr(packet, 'time_boot_ms', None)
                if type(boot) is not int or not 0<=boot<=0xffffffff:
                    self._stop(f'{kind} missing source clock.')
                offset = stamp-boot/1000.
                prior = self._source.get(kind)
                if prior:
                    last_count, last_boot, best = prior
                    if (counter<last_count or
                            (counter==last_count and (boot!=last_boot or stamp!=self._previous[kind])) or
                            (counter>last_count and boot<=last_boot)):
                        self._stop(f'{kind} inconsistent source clock.')
                    best = min(offset, best)
                else:
                    best = offset
                self._source[kind] = counter, boot, best
                delay = offset-best
                delays[kind] = round(delay*1000, 3)
                budget = min(budget, response_s)
            check_age(kind, stamp, budget, delay)
        limiting = min(margins, key=margins.get)
        self.report = dict(state='tight' if tight else 'within',
                           limiting=limiting, margin_ms=round(margins[limiting]*1000, 3),
                           tight=tight, extra_delay_ms=delays)
        self._seq, self._now = channel.seq, now


def diagnostics(pilot,now,pose,scan_mid,camera_time,*,watchdog=None):
    """Report available fields only. Missing optional sensors yield no reading."""
    seen=getattr(getattr(pilot,'link',None),'seen',{})
    def sample(kind):
        row=seen.get(kind)
        return row[2] if row and 0<=now-row[0]<=2.5 else None
    def number(msg,field,lo,hi,scale=1.):
        x=getattr(msg,field,None)
        return x*scale if type(x) in (float,int) and lo<=x<=hi else None
    vib=sample("VIBRATION")
    gps=sample("GPS_RAW_INT")
    battery=sample("BATTERY_STATUS")
    sys=sample("SYS_STATUS")
    wind=sample("WIND_COV")
    esc=sample("ESC_STATUS")
    result=dict(camera_age_ms=round((now-camera_time)*1000,1),
                scan_age_ms=round((now-scan_mid)*1000,1),
                telemetry_age_ms=round((now-pose.stamp)*1000,1),
                ground_mps=math.hypot(pose.east_mps,pose.north_mps),
                airspeed_mps=pose.eas,bank_deg=math.degrees(pose.roll),
                battery_pct=number(battery,'battery_remaining',0,100),
                voltage_v=number(sys,'voltage_battery',1,65534,.001),
                current_a=number(battery,'current_battery',0,32767,.01),
                battery_temperature_c=number(battery,'temperature',-8000,20000,.01),
                gps_error_m=number(gps,'h_acc',1,4294967294,.001),
                satellites=number(gps,'satellites_visible',0,254),
                wind_north_mps=number(wind,'wind_x',-150,150),
                wind_east_mps=number(wind,'wind_y',-150,150),
                vibration_xyz=[number(vib,'vibration_'+axis,0,1e6) for axis in 'xyz'],
                esc_index=number(esc,'index',0,255),
                energy=getattr(getattr(pilot,'budget',None),'report',None))
    if result['voltage_v'] is not None and result['current_a'] is not None:
        result['electrical_w']=result['voltage_v']*result['current_a']
    if watchdog is not None:
        result['watchdog']=watchdog
    timing = getattr(pilot, 'settle_trace', None)
    if timing is not None:
        result['settle'] = timing.report()
    return result
