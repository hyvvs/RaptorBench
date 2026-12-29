"""Experimental, one-dimensional range feedback on ONE approved level survey leg.

No steering, trajectory generation, throttle, target prediction or autonomous
reacquisition. Every speed in the operator's band must be safe if retained.
"""
from collections import deque
from dataclasses import dataclass
import math


def number(v):
    return type(v) in (int, float) and math.isfinite(v)


def validate_profile(cfg):
    if (type(cfg.source) != int or cfg.source < 0 or cfg.selection is None
            or not cfg.calibration or cfg.classifier):
        raise ValueError("Save a live stereo camera setup with one detector, selected label and no extra classifier.")
    if not (number(cfg.minimum) and number(cfg.desired) and 0 < cfg.minimum < cfg.desired):
        raise ValueError("Choose your minimum and a larger desired distance in the camera setup.")


@dataclass(frozen=True)
class Sample:
    received: float
    width: int
    height: int
    row: dict

    def timely(self, now):
        return number(self.received) and 0 <= now-self.received <= .4

    def check(self, cfg, now):
        if not self.timely(now):
            raise ValueError("Camera data missing or late.")
        r = self.row
        if (r['state'] != 'tracking' or r['count'] != 1 or r['track_id'] is None
                or r['detector_sha256'] != cfg.selection.digest
                or r['detector_class_id'] != cfg.selection.class_id):
            raise ValueError("Need one uninterrupted track for the selected bird.")
        if not all(number(r[f]) for f in ('range_m','near_m','far_m','detection_score',
                                           'x1','y1','x2','y2','stereo_score','stereo_matches')):
            raise ValueError("Missing range, confidence or box.")
        if not (0 < r['near_m'] <= r['range_m'] <= r['far_m']):
            raise ValueError("Invalid range interval.")
        if r['near_m'] <= cfg.minimum:
            raise ValueError("Minimum reached or uncertain. Pilot action required.")
        if (r['detection_score'] < .8 or r['stereo_score'] < .9 or r['stereo_matches'] < 5
                or r['far_m']-r['near_m'] > min(cfg.desired-cfg.minimum, .2*r['range_m'])):
            raise ValueError("Range or label confidence insufficient.")
        if not (0 < r['x1'] < r['x2'] < self.width and 0 < r['y1'] < r['y2'] < self.height
                and abs((r['x1']+r['x2'])/self.width - 1) <= .4
                and abs((r['y1']+r['y2'])/self.height - 1) <= .4):
            raise ValueError("Bird outside central view. No steering issued.")
        return r['segment'], r['track_id']


class Pace:
    """Range deadband and limited speed increments. No extrapolation across missed samples."""
    def __init__(self, cfg, floor, ceiling, max_step):
        validate_profile(cfg)
        if not (all(map(number, (floor, ceiling, max_step))) and 0 < floor < ceiling
                and 0 < max_step <= ceiling-floor):
            raise ValueError("Enter tested lower and upper airspeeds and a step within that band, all in m/s.")
        self.cfg, self.floor, self.ceiling, self.step = cfg, floor, ceiling, max_step
        self.window = deque(maxlen=150)
        self.last_sent = None
        self.last_value = None
        self.last_actual = None
        self.identity = None

    def observe(self, sample, now):
        key = sample.check(self.cfg, now)
        if self.identity is not None and key != self.identity:
            raise ValueError("Track changed. Review identity.")
        self.identity = key
        if self.window:
            prev = self.window[-1]
            if (sample.row['frame'] != prev.row['frame']+1
                    or not 0 < sample.received-prev.received <= .4):
                raise ValueError("Interrupted vision stream.")
        self.window.append(sample)
        while sample.received - self.window[0].received > 1.5:
            self.window.popleft()

    def request(self, now, actual, *, measured_at=None):
        if not self.window or not self.window[-1].timely(now):
            raise ValueError("Live vision stream interrupted.")
        if not number(actual) or not self.floor <= actual <= self.ceiling:
            raise ValueError("Reported airspeed outside the approved band.")
        if len(self.window) < 5 or self.window[-1].received-self.window[0].received < 1:
            return None
        if self.last_sent is not None:
            if now-self.last_sent < 2:
                return None
            # A command ACK alone says nothing about the measured response.
            # Require a newer reading at least halfway closer to the request.
            fresh = (number(measured_at) and measured_at > self.last_sent
                     and 0 <= now-measured_at <= 1)
            tolerance = abs(self.last_value-self.last_actual) / 2
            if not fresh or abs(self.last_value-actual) > tolerance:
                if now-self.last_sent >= 6:
                    raise ValueError("Requested airspeed has not been confirmed by the instrument.")
                return None
        goal = self.cfg.desired
        recent = list(self.window)[-5:]
        # Move only when 5 entire error intervals agree on the side of the goal.
        # Avoid accelerating while already closing or slowing while already opening.
        near = min(s.row['near_m'] for s in recent)
        far = max(s.row['far_m'] for s in recent)
        first, last = self.window[0], self.window[-1]
        delta = last.row['range_m']-first.row['range_m']
        rate = delta/(last.received-first.received)
        if near > goal and rate >= 0:
            error = near-goal
        elif far < goal and rate <= 0:
            error = far-goal
        else:
            return None
        change = max(-self.step, min(self.step, error/10 + rate*.5))
        value = max(self.floor, min(self.ceiling, actual+change))
        if abs(value-actual) < .05:
            return None
        self.last_value = value
        self.last_actual = actual
        self.last_sent = now
        return value
