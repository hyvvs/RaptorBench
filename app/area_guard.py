"""Horizontal boundary status. This monitor never sends a steering command.

Only the serial worker mutates state. The panel reads immutable snapshots.
Coordinates are kept in memory and omitted from event messages.
"""
from dataclasses import dataclass
from hashlib import sha256
import math
from pathlib import Path
import time

from pymavlink.dialects.v20 import common as c

if __package__:
    from .field_area import parse_area
else:
    from field_area import parse_area


@dataclass(frozen=True)
class Boundary:
    state: str
    message: str
    point: tuple | None = None
    gap_m: float | None = None
    serial: int = 0


def margin_metres(number):
    if type(number) is str:
        try:
            number = float(number.strip().replace(",","."))
        except ValueError:
            number = None
    if type(number) not in (int,float) or not math.isfinite(number) or not 0 < number < 10000:
        raise ValueError("Enter a positive study-area margin in metres, under 10 km.")
    return float(number)


class AreaGuard:
    age_limit = 1.5

    def __init__(self, path, margin, *, fence_health=None):
        self.margin = margin_metres(margin)
        if fence_health is not None and not callable(fence_health):
            raise ValueError("Invalid fence status provider.")
        self._fence_health = fence_health
        self.path = Path(path)
        if self.path.suffix.lower() != ".plan" or not self.path.is_file():
            raise ValueError("Choose a local QGroundControl .plan file.")
        raw = self._read()
        self.area = parse_area(raw)
        self.digest = sha256(raw).digest()
        self.status = Boundary("unknown", "Waiting for position and PX4 health.")
        self.readback = None
        self._position = None
        self._geometry = None
        self._source_ms = None
        self._bad_clock = False
        self._generation = 0
        self._permit = None

    def _read(self):
        with self.path.open("rb") as f:
            data = f.read(1048577)
        if len(data) > 1048576:
            raise ValueError("The study area plan must be 1 MiB or smaller.")
        return data

    def check_file(self, raw=None):
        data = self._read() if raw is None else raw
        if sha256(data).digest() != self.digest:
            raise ValueError("Study area file changed. Reload the plan and repeat the check.")

    def check_route(self, raw, points):
        self.check_file(raw)
        self.area.check_route(points,self.margin)
        return (f"{self.area.describe()} Margin {self.margin:g} m. Straight segments only. "
                "Turns, actual approach and recovery path are unchecked.")

    def verify(self, link):
        if __package__:
            from .area_readback import verify_fence
        else:
            from area_readback import verify_fence
        self.readback = None
        self.check_file()
        proof = verify_fence(link, self.area)
        self.check_file()
        self.readback = proof
        return proof

    def invalidate(self):
        """Invalidate an open pilot review even if the next packet restores health."""
        self._generation += 1

    def _set(self, state, message, point=None, gap=None):
        if state != "inside" and self.status.state == "inside":
            self.invalidate()
        self.status = Boundary(state,message,point,gap,self._generation)
        return self.status

    def observe(self, link, message, now):
        """Check each incoming position, including short excursions in one serial read."""
        if message.get_type() == "GLOBAL_POSITION_INT":
            stamp = int(message.time_boot_ms)
            if self._position is not None and not 0 <= now-self._position[0] <= self.age_limit:
                self.invalidate()
            if self._source_ms is not None:
                step = (stamp-self._source_ms) % (1 << 32)
                if step == 0:
                    if (message.lat,message.lon) != self._position[1:]:
                        self._bad_clock = True
                    return self.refresh(link,now)
                if step >= 1 << 31:
                    self._bad_clock = True
                if step > 1000*self.age_limit:
                    self.invalidate()
            self._source_ms = stamp
            self._position = (now,message.lat,message.lon)
        return self.refresh(link,now)

    def fence_problem(self, sys):
        """Only an independent live check can cover an unreported MAVLink bit.

        PX4 v1.17 does not publish MAV_SYS_STATUS_GEOFENCE. If configured,
        require a fresh, clear FailsafeFlags report as well as any available
        SYS_STATUS evidence. A contradictory report always revokes review.
        """
        masks = (sys.onboard_control_sensors_present, sys.onboard_control_sensors_enabled,
                 sys.onboard_control_sensors_health)
        flags = tuple(bool(m & c.MAV_SYS_STATUS_GEOFENCE) for m in masks)
        if not all(flags) and (any(flags) or self._fence_health is None):
            return "PX4 geofence must report present, active and healthy."
        if self._fence_health is not None and self._fence_health() is not True:
            return "PX4 geofence status unavailable, stale or breached."
        return None

    def clearance(self, point):
        """Reuse only a geometric calculation for the same immutable area and point."""
        cached = self._geometry
        if cached is not None and cached[0] is self.area and cached[1] == point:
            return cached[2]
        gap = self.area.clearance(point)
        if not math.isfinite(gap):
            raise ValueError("No usable boundary distance.")
        self._geometry = self.area, tuple(point), gap
        return gap

    def refresh(self, link, now=None):
        now = time.monotonic() if now is None else now
        if link.fence_breached:
            return self._set("unknown","PX4 reported a fence breach. Take pilot control and verify before reconnecting.")
        if self._bad_clock:
            return self._set("unknown","PX4 clock changed. Reconnect and verify the fence.")
        if self._position is None or not 0 <= now-self._position[0] <= self.age_limit:
            return self._set("unknown","No recent position. Boundary unknown.")
        try:
            link.fresh("HEARTBEAT")
            sys = link.fresh("SYS_STATUS")
            ok = sys.onboard_control_sensors_present & sys.onboard_control_sensors_enabled & sys.onboard_control_sensors_health
            if not ok & c.MAV_SYS_STATUS_SENSOR_GPS:
                raise ValueError("GPS unavailable or unhealthy.")
            problem = self.fence_problem(sys)
            if problem:
                raise ValueError(problem)
            if self._position[1:] == (0,0):
                raise ValueError("No usable position.")
            point = (self._position[1]/1e7,self._position[2]/1e7)
            gap = self.clearance(point)
        except ValueError as exc:
            return self._set("unknown",str(exc))
        if gap <= 0:
            return self._set("outside", f"At or outside allowed area • edge distance {abs(gap):.1f} m",point,gap)
        if gap <= self.margin:
            return self._set("margin", f"Inside boundary margin • {gap:.1f} m to edge",point,gap)
        return self._set("inside",f"Inside study area • {gap:.1f} m to nearest edge",point,gap)

    def require(self,link,token=None):
        status = self.refresh(link)
        if not self.readback:
            raise ValueError("Check the onboard fence against the study area first.")
        if status.state != "inside":
            raise ValueError(status.message)
        if token is not None and status.serial != token:
            raise ValueError("Study area check interrupted. Pilot review required.")
        return status.serial

    def approve(self,link,token):
        if type(token) is not int:
            raise ValueError("Missing pilot boundary review.")
        self._permit = self.require(link,token)

    def veto_check(self,link):
        if self._permit is None:
            raise ValueError("Study area review required.")
        self.require(link,self._permit)
