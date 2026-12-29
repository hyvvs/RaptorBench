"""Compare saved observations with a completed flight_log.py speeds CSV.

The caller supplies the PX4 boot clock reading at video elapsed time zero.
This assumes a constant offset. The export cannot measure clock drift, camera
latency or the age of airspeed readings with publication-only timestamps.

Choose the nearest sample within 100 ms (ties go to the earlier sample).
That tolerance covers half a 5 Hz sample period. It is an offline display
choice, not a sensor accuracy claim. Never extrapolate, interpolate, or
bridge a gap flagged by the exporter or longer than one second.
"""
from bisect import bisect_left
import csv
import math
from pathlib import Path

if __package__:
    from . import flight_log as fl
else:
    import flight_log as fl

TOLERANCE_MS = 100
_MISSING = (None, None)


def _uint(text):
    if not text.isascii() or not text.isdecimal() or len(text) > 20 or int(text) >= 2**64:
        raise ValueError("Invalid integer field.")
    return int(text)


def _seconds(value):
    seconds = fl.number(value)
    if isinstance(value, bool) or seconds is None or not 0 <= seconds < 2**64 / 1e6:
        raise ValueError("Supply both elapsed time and the boot clock at video zero in nonnegative seconds.")
    return seconds


def _metrics(row, air):
    values = {}
    for field in fl.METRICS:
        if not row[field]:
            continue
        value = fl.number(row[field])
        if value is None or (value < 0 and field != "climb_rate_m_s"):
            raise ValueError("Invalid speed.")
        if (field in fl.AIR_FIELDS) != air:
            raise ValueError("Speed does not belong to this topic.")
        values[field] = value
    expected = ("1", "2", "3") if air else ("",)
    if not values or row["airspeed_sensor"] not in expected:
        raise ValueError("Missing or invalid sensor data.")
    # Keep rows where only other measurements were valid. A nearby sample
    # must not silently replace a blank calibrated or horizontal speed.
    return values.get("calibrated_airspeed_m_s" if air else "ground_speed_m_s")


class _Stream:
    def __init__(self):
        self.instance = self.publication_only = self.last_publication = None
        self.times = []
        self.speeds = []
        self.gaps = set()

    def append(self, row):
        instance = _uint(row["instance"])
        if self.instance is not None and self.instance != instance:
            raise ValueError(f"Multiple instances of {row['topic']}. Provide a single instance per topic.")
        self.instance = instance
        air = row["topic"] == fl.AIR
        pub = _uint(row["timestamp_us"])
        if not pub or row["gap_before"] not in ("0", "1"):
            raise ValueError("Invalid publication time or gap flag.")
        gap = row["gap_before"] == "1"
        if self.last_publication is None:
            if gap or row["interval_ms"]:
                raise ValueError("Unexpected gap or interval before the first publication.")
        else:
            delta = pub - self.last_publication
            if delta <= 0 or fl.number(row["interval_ms"]) != delta / 1000:
                raise ValueError("Duplicate, reordered or inconsistent publication times.")
            gap = gap or delta > 1_000_000
        self.last_publication = pub

        if row["timing"] == "publication_only" and air:
            if row["sample_us"] or row["age_ms"]:
                raise ValueError("Unexpected sample time for publication-only airspeed.")
            sample = pub
        elif row["timing"] == "age_checked":
            sample = _uint(row["sample_us"])
            age = pub - sample
            if not sample or not 0 <= age <= 500_000 or fl.number(row["age_ms"]) != age / 1000:
                raise ValueError("Inconsistent sample time or sample more than 500 ms old.")
        else:
            raise ValueError("Unexpected clock source.")
        publication_only = row["timing"] == "publication_only"
        if self.publication_only is not None and self.publication_only != publication_only:
            raise ValueError("The clock source changed within one topic.")
        self.publication_only = publication_only
        if self.times:
            delta = sample - self.times[-1]
            if delta <= 0:
                raise ValueError("Duplicate or reordered sample times.")
            if gap or delta > 1_000_000:
                self.gaps.add(len(self.times))
        self.times.append(sample)
        self.speeds.append(_metrics(row, air))

    def nearest(self, when):
        if not self.times or not self.times[0] <= when <= self.times[-1]:
            return _MISSING
        index = bisect_left(self.times, when)
        if self.times[index] != when:
            if index in self.gaps:
                return _MISSING
            if when - self.times[index-1] <= self.times[index] - when:
                index -= 1
        skew = self.times[index] - when
        speed = self.speeds[index]
        if speed is None or abs(skew) > TOLERANCE_MS * 1000:
            return _MISSING
        return speed, skew / 1000


class SpeedTimeline:
    """Read one export with at most one instance per topic."""

    def __init__(self, path):
        self._ground, self._air = _Stream(), _Stream()
        streams = {fl.POSITION: self._ground, fl.AIR: self._air}
        with Path(path).open("r", encoding="utf-8-sig", newline="") as src:
            rows = csv.DictReader(src, strict=True)
            try:
                fields = rows.fieldnames or ()
                if len(fields) != len(fl.FIELDS) or set(fields) != set(fl.FIELDS):
                    raise ValueError("Choose the speeds CSV exported by PX4 speeds.")
                for row in rows:
                    if None in row or None in row.values() or row["topic"] not in streams:
                        raise ValueError("Unexpected speed row or topic.")
                    streams[row["topic"]].append(row)
            except (csv.Error, ValueError) as exc:
                raise ValueError(f"Speed CSV near line {rows.line_num}. {exc}") from exc
        if not any(value is not None for stream in streams.values() for value in stream.speeds):
            raise ValueError("No horizontal ground speed or calibrated airspeed in this export.")

    def at(self, elapsed_s, boot_at_zero_s):
        """Return m/s and signed skew in ms. Positive skew means a later reading.

        Missing numbers are None. air_publication_only is True only for a
        matched calibrated airspeed that lacks a separate sample timestamp.
        """
        when = round((_seconds(boot_at_zero_s) + _seconds(elapsed_s)) * 1_000_000)
        ground, g_skew = self._ground.nearest(when)
        air, a_skew = self._air.nearest(when)
        return dict(ground_mps=ground, air_mps=air,
                    air_publication_only=air is not None and self._air.publication_only,
                    ground_skew_ms=g_skew, air_skew_ms=a_skew)
