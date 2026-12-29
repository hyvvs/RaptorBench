"""Create an offline practice study and open the behaviour journal.

All coordinates and labels are synthetic. No camera, models or aircraft are used.
"""
from __future__ import annotations

import csv
from hashlib import sha256
from pathlib import Path
import shutil
import tempfile

if __package__:
    from . import behaviour
    from .station import FIELDS
else:
    import behaviour
    from station import FIELDS


SIZE = (560, 300)
FPS = 12
LENGTH = 9 * FPS
LABEL = "SYNTHETIC practice shapes"
# The camera CSV expects an identifier for the source of the labels. Here it
# identifies the test pattern generator. No detector weights are present.
PATTERN_ID = sha256(b"Raptor Bench synthetic moving shapes v1").hexdigest()


def _point(frame):
    if frame < 4 * FPS:
        return 1, 68 + 9 * frame, 150
    if frame < 5 * FPS:
        return 0, None, None
    n = frame - 5 * FPS
    return 2, 491 - 9 * n, 221 - 6 * min(n, 47 - n)


def _records():
    for frame in range(LENGTH):
        segment, x, y = _point(frame)
        row = dict(frame=frame, elapsed_s=round(frame / FPS, 6), segment=segment or 1,
                   state="tracking" if segment else "lost", count=int(bool(segment)),
                   detector_model="SYNTHETIC generator", detector_sha256=PATTERN_ID,
                   detector_class_id=0, detector_label=LABEL, px4_link="off",
                   distance_check="Range unknown", range_trend="Unknown")
        if segment:
            row.update(track_id=segment, x1=x-14, y1=y-14, x2=x+15, y2=y+15)
        yield row


def _draw(cv, np, frame):
    width, height = SIZE
    segment, x, y = _point(frame)
    picture = np.full((height, width, 3), (49, 43, 16), dtype=np.uint8)
    for pos in range(0, width, 40):
        cv.line(picture, (pos, 50), (pos, 250), (65, 65, 34))
    for pos in range(50, 251, 40):
        cv.line(picture, (0, pos), (width-1, pos), (65, 65, 34))

    def text(label, point, colour, scale=.52):
        cv.putText(picture, label, point, cv.FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv.LINE_AA)

    mint, amber, white = (191, 237, 96), (90, 197, 255), (243, 244, 224)
    text("SYNTHETIC   /   PRACTICE ONLY", (18, 30), mint)
    text(f"{frame/FPS:05.2f} s", (469, 30), white)
    if segment:
        # The fading trail identifies the motion in a single paused frame.
        for lag in range(8, 0, -1):
            old, ox, oy = _point(max(0, frame - lag))
            if old == segment:
                cv.circle(picture, (ox, oy), 2, (160-lag*10, 160-lag*10, 90-lag*6), -1, cv.LINE_AA)
        if segment == 1:
            cv.circle(picture, (x, y), 14, mint, -1, cv.LINE_AA)
        else:
            corners = np.array([(x-14, y+13), (x, y-14), (x+14, y+13)], np.int32)
            cv.fillConvexPoly(picture, corners, amber, cv.LINE_AA)
        text(f"SIGHTING 0{segment}", (18, 282), white)
        text("Circle" if segment == 1 else "Triangle", (161, 282), mint if segment == 1 else amber)
    else:
        text("Gap between sightings", (183, 156), white)
    text(f"FRAME {frame:03}", (438, 282), white)
    return picture


def _video(book):
    import cv2
    import numpy as np
    # Keep incomplete or unreadable clips out of the practice session.
    with tempfile.TemporaryDirectory(dir=book.path.parent) as tmp:
        path = Path(tmp) / "pattern.avi"
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), FPS, SIZE)
        try:
            if not writer.isOpened():
                raise OSError("The MJPEG video encoder is unavailable.")
            for frame in range(LENGTH):
                writer.write(_draw(cv2, np, frame))
        finally:
            writer.release()
        clip = book.path.with_name("capture.avi")
        with path.open("rb") as src:
            dest = clip.open("xb")
            try:
                with dest:
                    shutil.copyfileobj(src, dest)
            except BaseException:
                clip.unlink(missing_ok=True)
                raise


def make_example(parent, video=True):
    """Create a fresh numbered subfolder. Return the log path and optional video warning."""
    parent = Path(parent).expanduser().resolve(strict=True)
    if not parent.is_dir():
        raise ValueError("Choose an existing folder for the practice study.")
    number = 1
    while True:
        folder = parent / ("Raptor_Practice" if number == 1 else f"Raptor_Practice_{number}")
        try:
            folder.mkdir()
            break
        except FileExistsError:
            number += 1
    log = folder / "observations.csv"
    with log.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(_records())
    book = behaviour.Journal(log)
    if video:
        try:
            _video(book)
        except FileExistsError:
            raise
        except Exception as exc:
            return log, f"Could not create the optional video. {exc}"
        clip = folder / "capture.avi"
        try:
            preview = behaviour.Preview(book, clip)
            try:
                preview.read(1, 0)
                preview.read(2, LENGTH - 1)
            finally:
                preview.close()
        except Exception as exc:
            clip.unlink(missing_ok=True)
            return log, f"Could not play the optional video. {exc}"
    return log, ""


def main():
    import tkinter as tk
    from tkinter import filedialog, messagebox

    root = tk.Tk()
    root.withdraw()
    try:
        folder = filedialog.askdirectory(title="Where should the new practice folder go?",
                                         parent=root, mustexist=True)
        if not folder:
            return
        try:
            log, warning = make_example(folder)
        except Exception as exc:
            messagebox.showerror("Could not create practice study", str(exc), parent=root)
            return
        instruction = ("Press Play to watch the circle move." if not warning else
                       f"{warning}\nYou can still practise using the frame slider.")
        messagebox.showinfo("Two synthetic sightings",
                            f"{instruction}\n\n"
                            "Leave species blank. Type Straight motion under Behaviour and click Save. "
                            "Choose Sighting 2 to label the triangle's turn.\n\n"
                            "To continue later, open observations.csv in the behaviour journal. "
                            f"Your practice folder is\n{log.parent}", parent=root)
    finally:
        root.destroy()
    behaviour.main(log)


if __name__ == "__main__":
    main()
