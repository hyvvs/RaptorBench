"""Export speeds from a completed local PX4 ULog. No vehicle connection.

    python -m pip install pyulog
    python flight_log.py bench.ulg speeds.csv

Rows are grouped by topic and instance, never joined or interpolated. Timestamps
are microseconds since PX4 boot. Climb rate is positive up. Blank metrics are
unavailable or invalid. Airspeed requires a sensor-selected airspeed_validated
message. Its publication time cannot prove the underlying sensor's freshness.

The default 500 ms maximum sample age and 1000 ms reporting gap are analysis
choices. A gap marks the first fresh row after a long interval between retained
publications in that stream. These thresholds do not apply to the vehicle.

PX4 message definitions:
https://docs.px4.io/v1.16/en/msg_docs/VehicleLocalPosition
https://docs.px4.io/v1.16/en/msg_docs/AirspeedValidated
https://docs.px4.io/main/en/msg_docs/AirspeedValidated
"""

import argparse
from collections import Counter
import csv
import math
from operator import index
from pathlib import Path
import shutil
import tempfile


POSITION, AIR = TOPICS = ("vehicle_local_position", "airspeed_validated")
AIR_FIELDS = ("indicated_airspeed_m_s", "calibrated_airspeed_m_s", "true_airspeed_m_s")
METRICS = ("ground_speed_m_s", "climb_rate_m_s", *AIR_FIELDS)
FIELDS = ("topic", "instance", "timestamp_us", "sample_us", "timing", "age_ms",
          "interval_ms", "gap_before", "airspeed_sensor", *METRICS)


def timestamp(value):
    """Reject missing, zero, float, or negative timestamps, accepting NumPy uint64."""
    try:
        n = index(value)
    except TypeError:
        return None
    return n if 0 < n < 2**64 else None


def number(value):
    try:
        n = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return n if math.isfinite(n) else None


def velocity(get):
    horizontal = vertical = None
    vx, vy, vz = (number(get(k)) for k in ("vx", "vy", "vz"))
    if get("v_xy_valid") == 1 and vx is not None and vy is not None:
        horizontal = number(math.hypot(vx, vy))
    if get("v_z_valid") == 1 and vz is not None:
        vertical = -vz   # PX4 NED uses positive down.
    return None, horizontal, vertical, None, None, None


def airspeed(get, data):
    if "airspeed_source" in data:
        source = get("airspeed_source")
    else:
        source = get("selected_airspeed_index")
        if get("airspeed_sensor_measurement_valid") != 1:
            return None
    if source not in (1, 2, 3):
        return None   # Excludes disabled, ground-minus-wind and synthetic values.
    if "airspeed_sensor_measurement_valid" in data and get("airspeed_sensor_measurement_valid") != 1:
        return None
    speeds = [number(get(k)) for k in AIR_FIELDS]
    return (int(source), None, None, *(v if v is not None and v >= 0 else None for v in speeds))


def samples(dataset, max_age_ms, gap_ms):
    name, data = dataset.name, dataset.data
    if name not in TOPICS:
        return
    if "timestamp" not in data or (name == POSITION and "timestamp_sample" not in data):
        return
    previous = last_publication = last_sample = None
    for i, raw in enumerate(data["timestamp"]):
        def get(key):
            return data[key][i] if key in data and i < len(data[key]) else None

        t = timestamp(raw)
        if t is None or (last_publication is not None and t <= last_publication):
            continue
        last_publication = t
        sample = age = None
        if "timestamp_sample" in data:
            sample = timestamp(get("timestamp_sample"))
            if sample is None or sample > t or (last_sample is not None and sample <= last_sample):
                continue
            age = (t - sample) / 1000
            if age > max_age_ms:
                continue
            last_sample = sample
        values = velocity(get) if name == POSITION else airspeed(get, data)
        if values is None or all(v is None for v in values[1:]):
            continue
        interval = (t - previous) / 1000 if previous is not None else None
        gap = int(interval is not None and interval > gap_ms)
        timing = "age_checked" if sample is not None else "publication_only"
        yield (name, int(dataset.multi_id), t, sample, timing, age, interval, gap, *values)
        previous = t


def export(log, destination, max_age_ms=500, gap_ms=1000):
    """Write a new CSV using only whitelisted speed fields from a parsed ULog."""
    if not all(math.isfinite(x) and x > 0 for x in (max_age_ms, gap_ms)):
        raise ValueError("Age and gap thresholds must be positive finite milliseconds.")
    if getattr(log, "file_corruption", False):
        raise ValueError("ULog parser reported corruption. No export created.")
    counts = Counter()
    with tempfile.SpooledTemporaryFile(max_size=4_000_000, mode="w+", encoding="utf-8", newline="") as staged:
        writer = csv.writer(staged)
        writer.writerow(FIELDS)
        for stream in log.data_list:
            for row in samples(stream, max_age_ms, gap_ms):
                writer.writerow(row)
                counts["rows"] += 1
                counts["gaps"] += row[7]
                counts["publication_only"] += int(row[4] == "publication_only")
                for key, value in zip(METRICS, row[-len(METRICS):], strict=True):
                    counts[key] += int(value is not None)
        if not counts["rows"]:
            raise ValueError("No usable velocity or sensor-validated airspeed rows. Check topics and validity flags.")
        staged.seek(0)
        with Path(destination).open("x", encoding="utf-8", newline="") as out:
            shutil.copyfileobj(staged, out)
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=Path, help="Local .ulg log")
    parser.add_argument("output", type=Path, help="New .csv file")
    parser.add_argument("--max-age-ms", type=float, default=500)
    parser.add_argument("--gap-ms", type=float, default=1000)
    args = parser.parse_args()
    if args.input.suffix.lower() != ".ulg" or not args.input.is_file():
        parser.error("Choose an existing local .ulg file.")
    if args.output.suffix.lower() != ".csv" or args.output.exists():
        parser.error("Choose a new .csv file. Existing results are never overwritten.")
    try:
        from pyulog import ULog
    except ImportError:
        parser.error("Install the optional parser with python -m pip install pyulog")
    try:
        with args.input.open("rb") as source:
            log = ULog(source, message_name_filter_list=list(TOPICS))
    except Exception:
        parser.error("Could not parse the file as a PX4 ULog.")
    try:
        counts = export(log, args.output, args.max_age_ms, args.gap_ms)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(f"Exported {counts['rows']} rows. Detected {counts['gaps']} stream gaps.")
    for key in METRICS:
        print(f"{key}    {counts[key]} samples")
    if counts["publication_only"]:
        print("Airspeed uses publication time only. Sensor age cannot be verified.")


if __name__ == "__main__":
    main()
