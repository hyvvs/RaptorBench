"""Loss of trustworthy scene measurements invalidates prior permissions.

This module only inhibits. It does not choose a route, safe distance, or action
for a vehicle. Times are local capture receipt times, not sensor exposures.
"""
from dataclasses import dataclass
from math import isfinite
from threading import Lock


@dataclass(frozen=True)
class Status:
    state: str
    message: str
    version: int
    nearest_m: float | None = None

    @property
    def usable(self):
        return self.state == "observed"


def valid_number(x):
    return type(x) in (float, int) and isfinite(x)


class SceneWatch:
    max_age = .4
    needed = 3

    def __init__(self, limit_m):
        if not valid_number(limit_m) or not 0 < limit_m <= 1e100:
            raise ValueError("Enter a positive forward warning distance in metres.")
        self.limit_m = float(limit_m)
        self._lock = Lock()
        self._last = None
        self._count = 0
        self._version = 0
        self._status = Status("unknown", "Waiting for stereo images.", 0)
        self._last_trip = None
        self._last_near = None

    def _trip(self, state, message, nearest=None):
        self._count = 0
        self._version += 1
        self._status = Status(state, message, self._version, nearest)
        self._last_trip = self._status
        if state == "near":
            self._last_near = self._status
        return self._status

    def update(self, received, reading, now):
        with self._lock:
            if (not valid_number(received) or not valid_number(now) or received < 0
                    or not 0 <= now-received <= self.max_age
                    or (self._last is not None and received <= self._last)):
                return self._trip("unknown", "Stereo sample late or out of order.")
            if self._last is not None and received-self._last > self.max_age:
                self._trip("unknown", "Stereo stream interrupted.")
            self._last = received
            distance = reading.nearest_m
            if reading.state == "near":
                return self._trip("near", reading.message, distance)
            if reading.state != "observed":
                return self._trip("unknown", reading.message)
            if not valid_number(distance) or distance <= 0:
                return self._trip("unknown", "No usable foreground distance.")
            if distance <= self.limit_m:
                return self._trip("near", "Surface within warning distance.", distance)
            self._count += 1
            if self._count < self.needed:
                self._status = Status("waiting", f"Checking stereo samples {self._count}/{self.needed}.",
                                      self._version, distance)
            else:
                self._status = Status("observed", reading.message, self._version, distance)
            return self._status

    def snapshot(self, now):
        with self._lock:
            if self._last is not None and (not valid_number(now) or not 0 <= now-self._last <= self.max_age):
                if self._status.state in ("waiting","observed"):
                    return self._trip("unknown", "Forward view stale. Check camera.")
                if self._status.state == "near":
                    return Status("near","Last alert still active. Forward view is stale.",
                                  self._version, self._status.nearest_m)
            return self._status

    def trip_since(self, version):
        with self._lock:
            if self._last_near and self._last_near.version > version:
                return self._last_near
            return self._last_trip if self._last_trip and self._last_trip.version > version else None

    def require(self, now, version=None):
        status = self.snapshot(now)
        if not status.usable:
            raise ValueError(f"Forward view • {status.message}")
        if version is not None and status.version != version:
            raise ValueError("Forward view was interrupted. New pilot approval required.")
        return status.version
