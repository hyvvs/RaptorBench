"""Build a read-only timeline from observations, recorded USB reports or a PX4 speed export.

The report embeds no absolute file paths, video, geographic coordinates or pilot commands.
There is no vehicle connection. The HTML has a separate synthetic fixed-wing exercise.
Either use an explicitly aligned ULog for the whole report, or display unverified
USB HUD samples already recorded by the camera station. Never mix the sources.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import re
from tempfile import TemporaryDirectory

if __package__:
    from .postflight import SpeedTimeline
else:
    from postflight import SpeedTimeline

REQUIRED = {"frame", "elapsed_s", "segment", "state", "track_id", "detector_sha256",
            "detector_label", "detector_class_id", "range_m", "relative_range_rate_mps"}
SPEED = ("ground_mps", "air_mps", "ground_skew_ms", "air_skew_ms", "air_publication_only")
USB_INFO = ("px4_system_id", "px4_hud_age_ms")
USB_SOURCE = "usb_hud_unverified"
CODE = '<script id="recording" type="application/json">null</script>'


def number(value, name, optional=False, low=None):
    if optional and value in ("", None):
        return None
    try:
        n = float(value)
        if math.isfinite(n) and (low is None or n >= low):
            return n
    except (ValueError, TypeError, OverflowError):
        pass
    raise ValueError(f"Invalid {name}. Check the original file and settings.")


def identifier(raw, field):
    if not isinstance(raw, str) or not re.fullmatch(r"[0-9]{1,14}", raw):
        raise ValueError(f"Missing or invalid {field} in the observations.")
    return int(raw)


def usb_hud(row):
    """Keep only fresh USB speeds already present on this camera frame.

    Receipt age measures elapsed host time since arrival, not flight sensor
    latency. Missing or unusable readings never inherit the preceding frame.
    """
    if row.get("px4_link") != "receiving":
        return {}
    try:
        system = identifier(row.get("px4_system_id"), "PX4 system")
        age = number(row.get("px4_hud_age_ms"), "USB receipt age", low=0)
    except ValueError:
        return {}
    if not 1 <= system <= 255 or age > 1000:
        return {}
    speeds = {}
    for key in ("ground_mps", "air_mps"):
        try:
            speeds[key] = number(row.get("px4_hud_" + key), key, low=0)
        except ValueError:
            continue
    if not speeds:
        return {}
    return dict(px4_system_id=system, px4_hud_age_ms=age, **speeds)


def read_tracks(path, speeds=None, boot_at_zero_s=None, progress=None, cancel=None):
    if (speeds is None) != (boot_at_zero_s is None):
        raise ValueError("Provide both a speed export and PX4 boot seconds at camera start, or neither.")
    if speeds is not None:
        boot_at_zero_s = number(boot_at_zero_s, "clock alignment", low=0)
        timeline = SpeedTimeline(speeds)
    tracks = {}
    identity = preferences = usb_system = None
    total = matched = measured = rejected = 0
    prev = (-1, -1.0)
    with Path(path).open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        keys = reader.fieldnames or []
        if not REQUIRED.issubset(keys) or len(set(keys)) != len(keys):
            raise ValueError("Choose birds.csv or observations.csv from Raptor Bench 2.1 or later.")
        station = "near_m" in keys
        # A recorded-video review is never a source of simultaneous USB telemetry.
        use_usb = speeds is None and station and "distance_check" in keys and "px4_link" in keys
        for line, row in enumerate(reader, 1):
            if cancel and cancel.is_set():
                raise InterruptedError("Review stopped.")
            if progress and line % 200 == 0:
                progress(line)
            if None in row or None in row.values():
                raise ValueError("Truncated or malformed input. Use the original CSV.")
            f = identifier(row["frame"], "frame number")
            t = number(row["elapsed_s"], "camera time", low=0)
            if not (f > prev[0] and t > prev[1]) and (station or (f,t) != prev):
                raise ValueError("Camera times and frame numbers must increase together.")
            prev = f,t
            if row["state"] != "tracking":
                rejected += 1
                continue
            fingerprint = row["detector_sha256"]
            cid = identifier(row["detector_class_id"], "class number")
            label = row["detector_label"]
            if not re.fullmatch("[0-9a-f]{64}", fingerprint) or not label.strip() or len(label)>257:
                raise ValueError("Missing or invalid model information. Select a model in the app and record again.")
            if identity is None:
                identity = fingerprint, cid, label
            if (fingerprint, cid, label) != identity:
                raise ValueError("The chosen detector or class changed. Review each recording separately.")
            goal = number(row.get("desired_m"), "desired distance", optional=True, low=0)
            threshold = number(row.get("user_minimum_m"), "minimum distance", optional=True, low=0)
            if goal == 0 or threshold == 0 or (goal and threshold and goal <= threshold):
                raise ValueError("Invalid recorded distances.")
            if preferences is None:
                preferences = goal, threshold
            elif preferences != (goal,threshold):
                raise ValueError("Distance preferences changed within the recording.")
            seg = identifier(row["segment"], "segment")
            track = identifier(row["track_id"], "track ID")
            if seg < 1:
                raise ValueError("Segment numbers start at 1.")
            group = tracks.setdefault(seg, {"segment":seg, "track":track, "samples":[]})
            samples = group["samples"]
            if group["track"] != track or (samples and (
                    samples[-1]["frame"]+1 != f or not 0 < t-samples[-1]["t"] <= 1)):
                raise ValueError(f"Segment {seg} has a break, duplicate or ID change. "
                                 "Use an uninterrupted segment from the original output.")
            distance = number(row["range_m"], "stereo range", optional=True, low=0)
            if distance == 0:
                distance = None
            near = number(row.get("near_m"), "near estimate", optional=True, low=0)
            if station and distance and (near is None or near > distance):
                raise ValueError("Camera station range has no valid near estimate.")
            rate = number(row["relative_range_rate_mps"], "separation rate", optional=True)
            data = dict.fromkeys((*SPEED, *USB_INFO))
            if speeds is not None:
                data.update(timeline.at(t, boot_at_zero_s))
            elif use_usb:
                hud = usb_hud(row)
                if hud:
                    if usb_system is not None and usb_system != hud["px4_system_id"]:
                        raise ValueError("PX4 system changed. Review each camera session separately.")
                    usb_system = hud["px4_system_id"]
                    data.update(hud)
            matched += data["ground_mps"] is not None or data["air_mps"] is not None
            samples.append(dict(frame=f, t=t, range_m=distance, near_m=near if distance else None, rate=rate if distance else None, **data))
            total += 1
            measured += distance is not None
            if total > 250000:
                raise ValueError("More than 250,000 tracked detections. Review a shorter clip.")
    if not tracks:
        raise ValueError("No uninterrupted track was found. Check the selected label and footage.")
    if speeds is not None and not matched:
        raise ValueError("No matching speed samples. Check the synchronization event or omit both speed fields.")
    return dict(label=identity[2], class_id=identity[1], detector_sha256=identity[0],
                desired_m=preferences[0], minimum_m=preferences[1],
                source="Camera station" if station else "Recording review",
                speed_source="ulog" if speeds is not None else USB_SOURCE if usb_system else "none",
                boot_at_zero_s=boot_at_zero_s, tracks=list(tracks.values()),
                rows=total, matched=matched, ranged=measured, skipped=rejected)


def build_report(observations, out, speeds=None, boot_at_zero_s=None, progress=None, cancel=None):
    report = read_tracks(observations, speeds, boot_at_zero_s, progress, cancel)
    template = Path(__file__).with_name("Flight_lab.html").read_text(encoding="utf-8")
    if template.count(CODE) != 1:
        raise RuntimeError("Missing flight review template. Extract the complete package again.")
    payload = (json.dumps(report, ensure_ascii=True, separators=(",", ":"), allow_nan=False)
               .replace("<", r"\u003c").replace(">", r"\u003e").replace("&", r"\u0026"))
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    with TemporaryDirectory(dir=out) as folder:
        csv_file = Path(folder) / "aligned.csv"
        page = Path(folder) / "Flight_review.html"
        with csv_file.open("x", encoding="utf-8", newline="") as dest:
            w = csv.writer(dest)
            w.writerow(["detector_sha256","class_id","segment","track_id","frame","elapsed_s",
                        "range_m","near_m","relative_range_rate_mps","px4_boot_at_zero_s",*SPEED,
                        "speed_source", *USB_INFO])
            for group in report["tracks"]:
                for s in group["samples"]:
                    if cancel and cancel.is_set():
                        raise InterruptedError("Review stopped.")
                    w.writerow([report["detector_sha256"], report["class_id"], group["segment"],
                                group["track"], s["frame"], s["t"], s["range_m"], s["near_m"], s["rate"],
                                report["boot_at_zero_s"], *(s[k] for k in SPEED),
                                report["speed_source"], *(s[k] for k in USB_INFO)])
        page.write_text(template.replace(CODE, CODE.replace(">null<", ">"+payload+"<")), encoding="utf-8")
        csv_file.rename(out/csv_file.name)
        page.rename(out/page.name)
    return {k: report[k] for k in ("rows","matched","ranged","skipped","speed_source")}
