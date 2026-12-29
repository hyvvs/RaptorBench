"""Score a saved camera-station run against independently measured bench data.

From this directory run
    python accuracy.py observations.csv reference.csv --out report.json

Use one stationary camera setup, one inanimate test object and one recording
per run. Reference CSV columns are frame,true_range_m with optional
true_rate_mps,segment,track_id. Use zero-based frame numbers from observations.csv.
Use straight-line distance from the reference used by the source to the feature
in metres. ZED uses the left eye. The V2 stereo matcher uses the lens midpoint. Positive rate means opening. Supply the reference mean
rate over the same interval used by the station. Leave unknown rates blank.
For example, a stationary target held for several frames can have records
    frame,true_range_m,true_rate_mps,segment,track_id
    0,15.2,,1,7
    1,15.2,,1,7
    2,15.2,0,1,7

Every reference row counts toward range coverage, including missing estimates.
Each logged rate is eligible only with continuous same-ID and same-segment
range history. No interpolation, extrapolation or replacement of missing rates.
P95 uses nearest rank. Bias is estimate minus reference. Accuracy statistics
exclude missing values. Fraction fields run from zero to one.

Warnings use near_m <= minimum, with --minimum-m overriding logged user_minimum_m.
Unknown estimates inside the boundary are counted separately from explicit
misses and included in missed_or_unavailable. This is a retrospective test,
not a flight or wildlife-safety assessment. No GPS, imagery or notes are read
into the report. Omitting --out prints the JSON report to the terminal.
"""
from __future__ import annotations

import argparse
from collections import Counter, deque
import csv
from dataclasses import dataclass
import json
from math import ceil, isfinite
from pathlib import Path
from statistics import median, mean

_REQUIRED = {"frame", "elapsed_s", "segment", "state", "track_id", "range_m", "near_m", "far_m"}


def _rows(path, required):
    with Path(path).open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.reader(handle, strict=True)
        headers = [field.strip() for field in next(reader, [])]
        if len(set(headers)) != len(headers) or "" in headers:
            raise ValueError("CSV headers must be unique and nonempty.")
        missing = required.difference(headers)
        if missing:
            raise ValueError("Missing CSV columns " + ", ".join(sorted(missing)))
        for row in reader:
            if not row:
                continue
            if len(row) != len(headers):
                raise ValueError(f"Incorrect number of values on line {reader.line_num}.")
            yield dict(zip(headers, (item.strip() for item in row)))


def _number(row, key, *, optional=False, integer=False, positive=False):
    text = row.get(key, "")
    if optional and not text:
        return None
    if integer:
        if not (text.isascii() and text.isdecimal()):
            raise ValueError(f"Expected a nonnegative integer for {key}.")
        return int(text)
    try:
        value = float(text)
    except ValueError:
        raise ValueError(f"Expected a number for {key}.") from None
    if not isfinite(value) or (positive and value <= 0):
        raise ValueError(f"Invalid value for {key}.")
    return value


@dataclass(frozen=True)
class _Reference:
    distance: float
    rate: float | None
    segment: int | None
    track: int | None


def _reference(path):
    truth = {}
    for row in _rows(path, {"frame", "true_range_m"}):
        frame = _number(row, "frame", integer=True)
        if frame in truth:
            raise ValueError(f"Duplicate reference for frame {frame}.")
        truth[frame] = _Reference(
            _number(row, "true_range_m", positive=True),
            _number(row, "true_rate_mps", optional=True),
            _number(row, "segment", optional=True, integer=True),
            _number(row, "track_id", optional=True, integer=True))
    if not truth:
        raise ValueError("No reference frames to score.")
    return truth


def _fraction(n, total):
    return n / total if total else None


def _summary(errors, total, failures):
    absolute = sorted(map(abs, errors))
    count = len(errors)
    return {
        "reference_frames": total, "scored_frames": count,
        "coverage": _fraction(count, total), "failures": dict(sorted(failures.items())),
        "bias": mean(errors) if errors else None,
        "median_absolute_error": median(absolute) if count else None,
        "p95_absolute_error": absolute[ceil(0.95 * count)-1] if count else None,
    }


def _sample(row, ref):
    if row["state"] != "tracking":
        return "not_tracking", None
    identity = tuple(_number(row, key, integer=True, optional=True)
                     for key in ("segment", "track_id"))
    if None in identity:
        return "missing_identity", None
    if ref and ((ref.segment is not None and ref.segment != identity[0]) or
                (ref.track is not None and ref.track != identity[1])):
        return "identity_mismatch", None
    values = tuple(_number(row, key, optional=True) for key in ("near_m", "range_m", "far_m"))
    if None in values:
        return "missing_range", None
    near, estimate, far = values
    if not 0 < near <= estimate <= far:
        return "invalid_interval", None
    return None, (identity, near, estimate, far)


def benchmark(observations, reference, minimum_m=None):
    """Return aggregate scores from paths to a station CSV and matching reference CSV."""
    if minimum_m is not None and (type(minimum_m) not in (int, float)
                                  or not isfinite(minimum_m) or minimum_m <= 0):
        raise ValueError("Minimum must be a positive, finite number.")
    refs = _reference(reference)
    total = len(refs)
    rate_total = sum(r.rate is not None for r in refs.values())
    range_errors, rate_errors = [], []
    range_failures, rate_failures = Counter(), Counter()
    warnings = dict.fromkeys(("correct_warning", "correct_clear", "missed", "false_warning",
                              "unknown_inside", "unknown_outside", "no_minimum"), 0)
    history = deque(maxlen=256)
    last_frame = last_time = last_id = None
    interval_hits = 0

    def warn(ref, minimum, near):
        if minimum is None:
            warnings["no_minimum"] += 1
        elif ref.distance <= minimum:
            key = "unknown_inside" if near is None else (
                "correct_warning" if near <= minimum else "missed")
            warnings[key] += 1
        else:
            key = "unknown_outside" if near is None else (
                "false_warning" if near <= minimum else "correct_clear")
            warnings[key] += 1

    for row in _rows(observations, _REQUIRED):
        frame = _number(row, "frame", integer=True)
        t = _number(row, "elapsed_s")
        if t < 0 or (last_frame is not None and (frame <= last_frame or t <= last_time)):
            raise ValueError("Expected strictly increasing frame indices and elapsed seconds.")
        ref = refs.pop(frame, None)
        reason, sample = _sample(row, ref)
        identity = sample[0] if sample else None
        # Mirror station timing checks. Require consecutive frame indices too.
        if (sample is None or identity != last_id or last_frame is None
                or frame != last_frame + 1 or t - last_time > 0.6):
            history.clear()
        if sample:
            while history and t - history[0] > 1.5:
                history.popleft()
            history.append(t)
        last_id, last_frame, last_time = identity, frame, t
        if ref is None:
            continue
        minimum = minimum_m if minimum_m is not None else _number(
            row, "user_minimum_m", optional=True, positive=True)
        warn(ref, minimum, sample[1] if sample else None)
        if reason:
            range_failures[reason] += 1
            if ref.rate is not None:
                rate_failures[reason] += 1
            continue
        _, near, estimate, far = sample
        range_errors.append(estimate - ref.distance)
        interval_hits += near <= ref.distance <= far
        if ref.rate is not None:
            rate = _number(row, "relative_range_rate_mps", optional=True)
            if rate is None:
                rate_failures["rate_unavailable"] += 1
            elif len(history) < 3 or t - history[0] < 0.5:
                rate_failures["insufficient_continuity"] += 1
            else:
                rate_errors.append(rate - ref.rate)

    for ref in refs.values():
        range_failures["missing_observation"] += 1
        if ref.rate is not None:
            rate_failures["missing_observation"] += 1
        warn(ref, minimum_m, None)
    warnings["missed_or_unavailable"] = warnings["missed"] + warnings["unknown_inside"]
    return {
        "range_m": _summary(range_errors, total, range_failures),
        "relative_rate_mps": _summary(rate_errors, rate_total, rate_failures),
        "interval_hit_fraction": _fraction(interval_hits, len(range_errors)),
        "minimum_override_m": minimum_m,
        "warnings": warnings,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("observations", type=Path, help="Camera station observations.csv")
    parser.add_argument("reference", type=Path, help="Bench reference CSV")
    parser.add_argument("--minimum-m", type=float, help="Override the logged minimum for this report")
    parser.add_argument("--out", type=Path, help="New JSON report file, otherwise print to terminal")
    args = parser.parse_args()
    try:
        result = benchmark(args.observations, args.reference, args.minimum_m)
        report = json.dumps(result, indent=2, allow_nan=False)
        if args.out:
            with args.out.open("x", encoding="utf-8") as file:
                file.write(report + "\n")
        else:
            print(report)
    except FileExistsError:
        parser.error("Choose a new report file. Existing results are never overwritten.")
    except (OSError, ValueError, csv.Error, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
