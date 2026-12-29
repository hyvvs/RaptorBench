"""Reframe one uninterrupted detection segment in an existing local video.

This is an offline viewing aid. It has no camera, network or aircraft interface.
The source is untouched. The derivative is silent and has a constant field size.
"""
from contextlib import contextmanager
import csv
from hashlib import sha256
from itertools import groupby
import json
from math import ceil, exp, isfinite
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

import numpy as np

if __package__:
    from .review import MODEL_FIELDS, _csv_text
else:
    from review import MODEL_FIELDS, _csv_text


def _check(cancel):
    if cancel is not None and cancel.is_set():
        raise InterruptedError("Follow clip cancelled.")


def _track(path, segment, cancel):
    manifest = path.with_name("summary.json")
    if not manifest.is_file():
        raise ValueError("Choose birds.csv in a completed review folder, alongside summary.json.")
    info = json.loads(manifest.read_text(encoding="utf-8"))
    required = ("frame", "elapsed_s", "segment", "state", "track_id",
                "left", "top", "right", "bottom", *MODEL_FIELDS)
    if (not isinstance(info, dict) or type(info.get("frames")) is not int
            or info["frames"] <= 0 or not all(k in info for k in MODEL_FIELDS)):
        raise ValueError("Invalid review summary. Run Review recording again.")
    metadata = tuple("" if info[k] is None else str(_csv_text(info[k])) for k in MODEL_FIELDS)
    selected, identity, last, count = [], None, -1, 0
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        names = reader.fieldnames or ()
        if not set(required).issubset(names) or len(set(names)) != len(names):
            raise ValueError("Choose birds.csv from Review recording.")
        for raw_index, group in groupby(reader, lambda r: r["frame"]):
            _check(cancel)
            if not raw_index or not raw_index.isdecimal():
                raise ValueError("Missing or malformed frame number in birds.csv.")
            frame = int(raw_index)
            if not last < frame < info["frames"]:
                raise ValueError("Invalid frame order in birds.csv.")
            last = frame
            rows = list(group)
            if any(None in r or None in r.values() for r in rows):
                raise ValueError("Truncated or malformed input. Use the original birds.csv.")
            count += len(rows)
            choices = [r for r in rows if r["segment"] == str(segment)]
            if not choices:
                continue
            row = choices[0]
            key = row["track_id"]
            if (len(choices) != 1 or row["state"] != "tracking" or not key or not key.isdecimal()
                    or sum(r["track_id"] == key for r in rows) != 1
                    or (identity is not None and key != identity)
                    or tuple(row[k] for k in MODEL_FIELDS) != metadata):
                raise ValueError("This segment contains an ambiguous or changed track or model.")
            identity = key
            t = float(row["elapsed_s"])
            if (not isfinite(t) or t < 0 or (selected and
                    (frame != selected[-1][0]+1 or not 0 < t-selected[-1][1] <= 1))):
                raise ValueError("A gap interrupts this segment. Choose a continuous sighting.")
            box = tuple(int(row[k]) for k in ("left", "top", "right", "bottom"))
            selected.append((frame, t, box))
    if count != info.get("sightings"):
        raise ValueError("Incomplete review. The rows do not match summary.json.")
    if not selected:
        raise ValueError("No matching segment. Use the segment number in check_ids.csv.")
    return info, selected


def _verify_source(source, signature, cancel):
    if signature is None:
        return False  # Older reports lack a recording fingerprint.
    h = sha256()
    with source.open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            _check(cancel)
            h.update(chunk)
    if signature != h.hexdigest():
        raise ValueError("This video does not match the reviewed file. Choose the original recording.")
    return True


def _windows(track, width, height, fps):
    """Fixed crop size with bidirectional smoothing inside this segment only."""
    if min(width, height) < 16 or not isfinite(fps) or fps <= 0:
        raise ValueError("Use a readable video with a known, constant frame rate.")
    scale = max(1/3, 32/min(width, height))
    centres = []
    for frame, t, (left, top, right, bottom) in track:
        if abs(frame / fps - t) > 0.001 or not (0 <= left < right <= width and 0 <= top < bottom <= height):
            raise ValueError("Video timing or size differs from the review. Choose the original file.")
        scale = max(scale, 1.8*(right-left)/width, 1.8*(bottom-top)/height)
        centres.append(((left+right)/2, (top+bottom)/2))
    # MPEG-4 requires even dimensions. Pad one edge pixel if the full image is odd.
    size = tuple(2*ceil(dim*min(scale, 1)/2) for dim in (width, height))
    gain = 1 - exp(-1 / (0.12 * fps))
    smooth = np.asarray(centres)
    for series in (smooth, smooth[::-1]):
        for i in range(1, len(series)):
            series[i] = gain*series[i] + (1-gain)*series[i-1]

    def origin(centre, low, high, extent, dim):
        # Even along the image edge the entire current detection must remain visible.
        return max(0, high-extent, min(round(centre-extent/2), low, dim-extent))

    positions = [(origin(x, l, r, size[0], width), origin(y, t, b, size[1], height))
                 for (x, y), (_, _, (l, t, r, b)) in zip(smooth, track, strict=True)]
    return size, positions


@contextmanager
def _opencv(cv, source, output, first, end, frame_count, cancel):
    cap = cv.VideoCapture(str(source))
    sink = None
    try:
        if not cap.isOpened():
            raise ValueError("Could not open the original video.")
        fps = float(cap.get(cv.CAP_PROP_FPS))
        reported = cap.get(cv.CAP_PROP_FRAME_COUNT)
        if reported > 0 and round(reported) != frame_count:
            raise ValueError("Video length differs from the review.")
        # Decode in review order. Keyframe seeks can silently start on another frame.
        for _ in range(first+1):
            _check(cancel)
            ok, image = cap.read()
            if not ok or image is None:
                raise ValueError("The clip ended before the selected sighting.")
        h, w = image.shape[:2]

        def read(index):
            if index == first:
                return image
            ok, frame = cap.read()
            if not ok or frame is None:
                raise ValueError("The clip ended during this sighting.")
            return frame

        def write(crop):
            nonlocal sink
            if sink is None:
                sink = cv.VideoWriter(str(output), cv.VideoWriter_fourcc(*"mp4v"),
                                      fps, (crop.shape[1], crop.shape[0]))
                if not sink.isOpened():
                    raise RuntimeError("The installed OpenCV cannot write MPEG-4 video.")
            sink.write(crop)

        yield w, h, fps, read, write
    finally:
        cap.release()
        if sink is not None:
            sink.release()

    # Some VideoWriter backends silently drop frames. Check the completed file.
    clip = cv.VideoCapture(str(output))
    try:
        for _ in range(first, end+1):
            _check(cancel)
            if not clip.read()[0]:
                raise RuntimeError("The output clip is incomplete. Check free space and video codecs.")
    finally:
        clip.release()


@contextmanager
def _ffmpeg(source, output, first, end, frame_count, cancel):
    """Optional offline backend when the desktop OpenCV package is unavailable."""
    if not all(shutil.which(x) for x in ("ffmpeg", "ffprobe")):
        raise ImportError("Follow clips require OpenCV, or both ffmpeg and ffprobe.", name="cv2")
    probe = subprocess.run(
        ["ffprobe", "-v", "error", "-protocol_whitelist", "file,pipe", "-select_streams", "v:0",
         "-show_entries", "stream=width,height,avg_frame_rate,nb_frames:stream_side_data=rotation",
         "-of", "json", str(source)], capture_output=True)
    streams = json.loads(probe.stdout or b"{}").get("streams", [])
    if probe.returncode or not streams:
        raise ValueError("Could not read the recorded video.")
    s = streams[0]
    if any(item.get("rotation", 0) for item in s.get("side_data_list", [])):
        raise ValueError("Use the desktop OpenCV installation for a rotated recording.")
    if s.get("nb_frames", "").isdigit() and int(s["nb_frames"]) != frame_count:
        raise ValueError("Video length differs from the review.")
    w, h = s["width"], s["height"]
    num, den = map(int, s["avg_frame_rate"].split("/"))
    if den <= 0 or num <= 0:
        raise ValueError("Choose a video with a known, constant frame rate.")
    tool = ["ffmpeg", "-v", "error", "-nostdin", "-threads", "1", "-filter_threads", "1"]
    decoder = subprocess.Popen(
        tool + ["-protocol_whitelist", "file,pipe", "-i", str(source), "-map", "0:v:0",
                "-frames:v", str(end+1), "-vsync", "0", "-f", "rawvideo", "-pix_fmt", "bgr24", "-"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    encoder = None
    try:
        def read(index):
            data = decoder.stdout.read(w*h*3)
            if len(data) != w*h*3:
                raise ValueError("The recording ended before the end of the selected sighting.")
            return np.frombuffer(data, np.uint8).reshape((h, w, 3))

        def write(crop):
            nonlocal encoder
            if encoder is None:
                encoder = subprocess.Popen(
                    tool + ["-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{crop.shape[1]}x{crop.shape[0]}",
                            "-r", s["avg_frame_rate"], "-i", "-", "-c:v", "mpeg4", "-q:v", "3",
                            "-pix_fmt", "yuv420p", "-n", str(output)],
                    stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
            encoder.stdin.write(crop.tobytes())

        for i in range(first):
            _check(cancel)
            read(i)
        yield w, h, num / den, read, write
        encoder.stdin.close()
        if encoder.wait() or decoder.wait():
            raise RuntimeError("Video conversion failed. Check free space and video codecs.")
    finally:
        for process in (decoder, encoder):
            if process is not None:
                if process.poll() is None:
                    process.kill()
                process.wait()
                if process.stdout:
                    process.stdout.close()
                if process.stdin:
                    process.stdin.close()


def render_follow_video(source, birds_csv, segment, destination, progress=None, cancel=None):
    """Export a new, silent MP4 showing only the chosen local review segment."""
    source = Path(source).expanduser().resolve()
    table = Path(birds_csv).expanduser().resolve()
    target = Path(destination).expanduser().absolute()
    if not source.is_file() or source.suffix.lower() not in (".mp4", ".avi"):
        raise ValueError("Choose the original local MP4 or AVI recording.")
    if not table.is_file() or table.suffix.lower() != ".csv":
        raise ValueError("Choose birds.csv in the original review folder.")
    if target.suffix.lower() != ".mp4" or not target.parent.is_dir():
        raise ValueError("Choose an existing folder and a new .mp4 filename.")
    if target.exists() or target.is_symlink():
        raise FileExistsError("Choose a new filename. Existing videos are never overwritten.")
    if not str(segment).isdecimal() or int(segment) <= 0:
        raise ValueError("Use a positive segment number from check_ids.csv.")
    _check(cancel)
    info, track = _track(table, int(segment), cancel)
    verified = _verify_source(source, info.get("source_sha256"), cancel)
    first, end = track[0][0], track[-1][0]
    with TemporaryDirectory(dir=target.parent) as tmp:
        staged = Path(tmp)/"clip.mp4"
        args = (source, staged, first, end, info["frames"], cancel)
        try:
            import cv2
        except ModuleNotFoundError as exc:
            if exc.name != "cv2":
                raise
            backend = _ffmpeg(*args)
        else:
            backend = _opencv(cv2, *args)
        with backend as (w, h, fps, read, write):
            (cw, ch), positions = _windows(track, w, h, fps)
            for i, (x, y) in enumerate(positions):
                _check(cancel)
                frame = read(first+i)
                if frame.shape != (h, w, 3):
                    raise ValueError("The decoded video changed dimensions inside this segment.")
                crop = frame[y:y+ch, x:x+cw]
                if crop.shape[:2] != (ch, cw):
                    crop = np.pad(crop, ((0, ch-crop.shape[0]), (0, cw-crop.shape[1]), (0, 0)), mode="edge")
                write(np.ascontiguousarray(crop))
                if progress:
                    progress(i+1)
        _check(cancel)
        if not staged.is_file() or not staged.stat().st_size:
            raise RuntimeError("No video was written.")
        with staged.open("rb") as src:
            out = target.open("xb")
            try:
                with out:
                    for part in iter(lambda: src.read(1024 * 1024), b""):
                        _check(cancel)
                        out.write(part)
            except BaseException:
                target.unlink(missing_ok=True)
                raise
    return dict(frames=len(track), start_frame=first, end_frame=end, source_verified=verified)
