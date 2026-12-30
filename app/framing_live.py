"""Private pointing suggestions for a SEPARATE secondary recording camera.

No actuator, ROS, flight, network or camera interface. Never use these angles
to move the calibrated stereo pair. Run without arguments for the local UI.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import tempfile
import time

MAX_AGE = .25
SCOPE = "RaptorBench/secondary-recorder-v1"


@dataclass(frozen=True)
class Limits:
    yaw_limit: float
    pitch_low: float
    pitch_high: float
    rate: float

    def __post_init__(self):
        if not (0 < self.yaw_limit <= 180 and -90 <= self.pitch_low <= 0 <= self.pitch_high <= 90
                and self.pitch_low < self.pitch_high and 0 < self.rate < math.inf):
            raise ValueError("Check yaw, pitch bounds containing zero, and positive slew rate.")


@dataclass(frozen=True)
class AutoZoom:
    """Relative to the separate camera's widest lens setting."""
    reference_m: float
    max_x: float
    rate_x_s: float

    def __post_init__(self):
        if not (0 < self.reference_m < math.inf and 1 < self.max_x <= 4
                and 0 < self.rate_x_s < math.inf):
            raise ValueError("Enter a positive reference range and zoom rate, and a maximum above 1× up to 4×.")


class _Lens:
    def __init__(self,limits,now):
        self.limits = limits
        self.last = now
        self.zoom = 1.
        self.stable = 0

    def update(self,now,near):
        """Open up on uncertainty. Require three centred samples to narrow."""
        self.stable = self.stable+1 if near is not None else 0
        target = 1.
        if self.stable >= 3:
            target = min(self.limits.max_x,max(1.,near/self.limits.reference_m))
            if 1 < target < self.limits.max_x and abs(target-self.zoom) < .02:
                target = self.zoom
        elapsed = max(0.,now-self.last)
        # A long pause allows a return to wide but never a jump into zoom.
        if target > self.zoom:
            elapsed = min(.1,elapsed)
        step = self.limits.rate_x_s*elapsed
        self.zoom += max(-step,min(step,target-self.zoom))
        self.last = now
        return self.zoom


def _latest(path):
    """Read only the newest complete line of the bounded, single-line survey CSVs."""
    if not path.is_file():
        return None
    with path.open("rb") as file:
        header = file.readline(2048)
        if not header.endswith(b"\n"):
            return None
        first = file.tell()
        end = file.seek(0,2)
        file.seek(max(first,end-8192))
        tail = file.read(8192)
    if not tail.endswith(b"\n"):
        return None
    row = tail.splitlines()[-1]
    names,values = csv.reader((header.decode("utf-8"),row.decode("utf-8")),strict=True)
    return dict(zip(names,values,strict=True))


class Recorder:
    """Emit each measurement at most once. Timestamped silence is explicit."""
    def __init__(self,folder,limits,*,separate=False,auto_zoom=None):
        if separate is not True:
            raise ValueError("Confirm that the secondary camera is physically separate.")
        self.folder = Path(folder).expanduser().resolve(strict=True)
        if (not self.folder.is_dir() or (self.folder/"manifest.json").exists() or
                not all((self.folder/name).is_file() for name in ("association.csv","stereo_positions.csv"))):
            raise ValueError("Choose a live integrated survey folder after recording begins.")
        self.limits = limits
        self.sequence = 0
        self.last_frame = -1
        self.began = self.deadline = self.last_set = time.monotonic()
        self.previous = None
        self.yaw = self.pitch = 0.
        self.filtered = None
        self.lens = None if auto_zoom is None else _Lens(auto_zoom,self.began)
        self.output = tempfile.NamedTemporaryFile(mode="w",encoding="utf-8",dir=self.folder,
                                                   prefix="recorder_aim_",suffix=".jsonl",delete=False)
        self.path = Path(self.output.name)

    def _emit(self,now,reason,frame=None,stamp=None,encounter=None,angles=None,zoom_range=None):
        self.sequence += 1
        self.deadline = (stamp if angles is not None else now)+MAX_AGE
        if angles is None:
            self.filtered = None
            if reason != "acquiring":
                self.previous = None
        yaw,pitch = angles if angles is not None else (None,None)
        packet = dict(format=SCOPE,seq=self.sequence,emitted_s=now,frame=frame,capture_s=stamp,
                      encounter=encounter,valid_until_s=stamp+MAX_AGE if angles else now,
                      valid=angles is not None,reason=reason,yaw_deg=yaw,pitch_deg=pitch)
        if self.lens is not None:
            value = self.lens.update(now,zoom_range)
            packet.update(zoom_x=value if angles else None,
                          return_wide_x=None if angles else value,
                          zoom_rate_x_s=self.lens.limits.rate_x_s)
        self.output.write(json.dumps(packet,allow_nan=False)+"\n")
        self.output.flush()
        return packet

    def _wait(self,now):
        # A missing paired write may be temporary. Silence never extends expiry.
        if now >= self.deadline:
            return self._emit(now,"no_fresh_pair")
        return None

    def poll(self):
        if self.output.closed:
            raise RuntimeError("The recorder feed is closed.")
        if (self.folder/"manifest.json").exists():
            return self.close("survey_finished")
        try:
            position = _latest(self.folder/"stereo_positions.csv")
            image = _latest(self.folder/"association.csv")
            now = time.monotonic()
            if not position or not image or position["frame"]!=image["frame"]:
                return self._wait(now)
            frame = int(position["frame"])
            if frame == self.last_frame:
                return self._wait(now)
            if frame < 0 or frame < self.last_frame:
                return self._emit(now,"out_of_order")
            self.last_frame = frame
            stamp = float(position["capture_s"])
            if not math.isfinite(stamp) or stamp < self.began or not 0 <= now-stamp < MAX_AGE:
                return self._emit(now,"stale_or_future",frame)
            if (stamp != float(image["capture_s"]) or position["state"]!="tracking" or
                    image["state"]!="tracking" or image["decision"] not in ("new","continuous","matched")
                    or any(position[k]!=image[k] for k in ("segment","track_id","generation"))):
                return self._emit(now,"unconfirmed",frame,stamp)
            identity = tuple(int(image[k]) for k in ("encounter","generation","segment","track_id"))
            forward,right,down,distance,near,far = (
                float(position[k]) for k in ("forward_m","right_m","down_m","range_m","near_m","far_m"))
            if (min(identity)<0 or not identity[0] or not identity[2] or
                    not 0 < near <= distance <= far < math.inf or not 0 < forward or
                    not math.isclose(math.hypot(forward,right,down),distance,abs_tol=.02)):
                return self._emit(now,"invalid_position",frame,stamp)
        except (ValueError,KeyError,OverflowError,csv.Error):
            return self._emit(time.monotonic(),"invalid_record")
        prior = self.previous
        self.previous = (identity,frame,stamp)
        if (prior is None or prior[0]!=identity or frame!=prior[1]+1 or
                not 0 < stamp-prior[2] <= MAX_AGE):
            return self._emit(now,"acquiring",frame,stamp,identity[0])
        lim = self.limits
        yaw = math.degrees(math.atan2(right,forward))
        pitch = math.degrees(math.atan2(-down,math.hypot(forward,right)))
        # Smooth small frame-to-frame changes at the image cadence. Reduce
        # lag on larger movements, but always enforce the combined slew cap.
        if self.filtered is None:
            self.filtered = yaw,pitch
        else:
            y0,p0 = self.filtered
            delta = math.hypot(yaw-y0,pitch-p0)
            tau = .12/max(1.,delta/2.)
            alpha = -math.expm1(-(stamp-prior[2])/tau)
            self.filtered = y0+alpha*(yaw-y0),p0+alpha*(pitch-p0)
        fy,fp = self.filtered
        dy = min(lim.yaw_limit,max(-lim.yaw_limit,fy)) - self.yaw
        dp = min(lim.pitch_high,max(lim.pitch_low,fp)) - self.pitch
        # A long observation gap never buys an unbounded step.
        allowance = lim.rate*min(.1,max(0.,now-self.last_set))
        fraction = min(1.,allowance/max(1e-12,math.hypot(dy,dp)))
        self.last_set = now
        self.yaw += fraction*dy
        self.pitch += fraction*dp
        # Range is a framing proxy only after alignment. Widen during turns,
        # at a mechanical stop, or if the interval is too broad.
        centred = (now-prior[2] < MAX_AGE
                   and abs(yaw) <= lim.yaw_limit and lim.pitch_low <= pitch <= lim.pitch_high
                   and math.hypot(yaw-self.yaw,pitch-self.pitch) <= 1.
                   and far-near <= .15*distance)
        return self._emit(now,"measured",frame,stamp,identity[0],(self.yaw,self.pitch),
                          near if centred else None)

    def close(self,reason="stopped"):
        if not self.output.closed:
            try:
                return self._emit(time.monotonic(),reason)
            finally:
                self.output.close()


def desktop():
    import tkinter as tk
    from tkinter import filedialog,ttk
    root = tk.Tk()
    root.title("Raptor Bench · Secondary recorder")
    panel = ttk.Frame(root,padding=18)
    panel.pack(fill="both",expand=True)
    ttk.Label(panel,text="Local JSONL output only. Leave the calibrated stereo pair fixed.",
              wraplength=480).pack(anchor="w")
    def field(label):
        row = ttk.Frame(panel)
        row.pack(fill="x",pady=4)
        ttk.Label(row,text=label).pack(side="left")
        entry = ttk.Entry(row,width=12)
        entry.pack(side="right")
        return entry

    fields = [field(label) for label in ("Symmetric yaw limit (°)","Lowest pitch (°)",
                                         "Highest pitch (°)","Maximum slew (°/s)")]
    zoom = tk.BooleanVar(value=False)

    def toggle_zoom():
        for widget in zoom_fields:
            widget.configure(state="normal" if zoom.get() else "disabled")

    enable = ttk.Checkbutton(panel,variable=zoom,text="Suggest zoom for this recorder",
                             command=toggle_zoom)
    enable.pack(anchor="w",pady=(8,0))
    zoom_fields = [field(label) for label in ("Range for framing at 1× (m)","Maximum zoom (up to 4×)",
                                              "Maximum zoom change (×/s)")]
    toggle_zoom()
    separate = tk.BooleanVar(value=False)
    confirm = ttk.Checkbutton(panel,variable=separate,text="I have a separate secondary recording camera.")
    confirm.pack(anchor="w")
    status = tk.StringVar(value="Enter the recorder's limits. Pitch is positive upward.")
    buttons = ttk.Frame(panel)
    buttons.pack(fill="x",pady=8)
    ttk.Label(panel,textvariable=status,wraplength=460).pack(anchor="w")
    path = tk.StringVar()
    ttk.Entry(panel,textvariable=path,state="readonly",width=62).pack(fill="x")
    active = None

    def finish():
        nonlocal active
        message = "Pointing output stopped."
        if active:
            try:
                active.close()
            except OSError as error:
                message = str(error)
            active = None
        stop.configure(state="disabled")
        for widget in (*fields,enable,confirm,start):
            widget.configure(state="normal")
        toggle_zoom()
        status.set(message)

    def tick(feed):
        if active is not feed:
            return
        try:
            packet = feed.poll()
            if feed.output.closed:
                finish()
                return
            if packet:
                message = (f"Yaw {feed.yaw:.1f}°   Pitch {feed.pitch:.1f}°" if packet["valid"] else
                           "No angle issued · "+packet["reason"].replace("_"," "))
                if feed.lens:
                    message += (f"   Zoom {feed.lens.zoom:.2f}×"
                                if packet["valid"] else " · Return to wide")
                status.set(message)
        except Exception as error:
            finish()
            status.set(str(error))
            return
        root.after(15,tick,feed)

    def open_session():
        nonlocal active
        try:
            if not separate.get():
                raise ValueError("Confirm use of a separate secondary recorder.")
            limits = Limits(*(float(field.get().strip().replace(",",".")) for field in fields))
            lens = AutoZoom(*(float(f.get().strip().replace(",",".")) for f in zoom_fields)) if zoom.get() else None
            folder = filedialog.askdirectory(title="Choose the active survey_camera_… folder")
            if not folder:
                return
            active = Recorder(folder,limits,separate=True,auto_zoom=lens)
        except Exception as error:
            status.set(str(error))
            return
        for widget in (*fields,*zoom_fields,enable,confirm,start):
            widget.configure(state="disabled")
        stop.configure(state="normal")
        path.set(str(active.path))
        tick(active)

    start = ttk.Button(buttons,text="Choose active session and start",command=open_session)
    start.pack(side="left")
    stop = ttk.Button(buttons,text="Stop",command=finish,state="disabled")
    stop.pack(side="right")
    try:
        root.mainloop()
    finally:
        if active:
            active.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",nargs="?",help="Live survey_camera_… folder")
    parser.add_argument("--separate-recorder",action="store_true")
    for option in ("yaw-limit","pitch-low","pitch-high","rate"):
        parser.add_argument("--"+option,type=float)
    parser.add_argument("--zoom-reference-m",type=float,help="Range giving the desired composition at 1×")
    parser.add_argument("--zoom-max",type=float,help="Maximum magnification above 1× up to 4×")
    parser.add_argument("--zoom-rate",type=float,help="Maximum magnification change per second")
    args = parser.parse_args(argv)
    if not args.session:
        desktop()
        return
    if None in (args.yaw_limit,args.pitch_low,args.pitch_high,args.rate):
        parser.error("Supply yaw limit, both pitch limits and maximum slew rate.")
    zoom = args.zoom_reference_m,args.zoom_max,args.zoom_rate
    if 0 < zoom.count(None) < 3:
        parser.error("Supply all three zoom options together.")
    try:
        lens = AutoZoom(*zoom) if zoom[0] is not None else None
        feed = Recorder(args.session,Limits(args.yaw_limit,args.pitch_low,args.pitch_high,args.rate),
                        separate=args.separate_recorder,auto_zoom=lens)
    except (OSError,ValueError) as error:
        parser.error(str(error))
    print(feed.path,flush=True)
    try:
        while not feed.output.closed:
            feed.poll()
            time.sleep(.015)
    except KeyboardInterrupt:
        pass
    finally:
        feed.close()


if __name__ == "__main__":
    main()
