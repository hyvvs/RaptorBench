"""With a fixed USB stereo or ZED camera, compare a centred board to a tape measurement."""
import argparse
import csv
import json
import math
from pathlib import Path
if __package__:
    from .accuracy import benchmark
    from .measurements import centre_board, RangeTrend
else:
    from accuracy import benchmark
    from measurements import centre_board, RangeTrend


def board_report(samples,target_m,frames,out,progress=None,cancel=None,*,usb=False):
    if not math.isfinite(target_m) or target_m<=0 or type(frames) is not int or frames<=0:
        raise ValueError("Supply the measured positive distance and a positive frame count.")
    out=Path(out)
    out.mkdir(parents=True,exist_ok=False)
    obs,ref=out/"observations.csv",out/"reference.csv"
    history=RangeTrend()
    n=0
    with obs.open("x",encoding="utf-8",newline="") as a,ref.open("x",encoding="utf-8",newline="") as b:
        records,truth=csv.writer(a),csv.writer(b)
        records.writerow(["frame","elapsed_s","segment","state","track_id","range_m",
                          "near_m","far_m","relative_range_rate_mps","matched_patches" if usb else "valid_pixels"])
        truth.writerow(["frame","true_range_m","true_rate_mps"])
        for sample in samples:
            if cancel and cancel.is_set():
                raise InterruptedError("Cancelled. The incomplete output folder has no final report.")
            s=sample.surface if usb else centre_board(sample.xyz)
            rate=history.update(sample.time_s,s)
            stats=(s.distance,s.low,s.high,rate,s.pixels) if s else (None,)*5
            records.writerow([sample.index,sample.time_s,1,"tracking",1,*stats])
            truth.writerow([sample.index,target_m,0.0])
            n+=1
            if progress:progress(n)
            if n==frames:break
    if n==0:
        raise ValueError("No frames received.")
    report=benchmark(obs,ref)
    report.update(target_m=target_m,requested_frames=frames,received_frames=n,
                  spread_note="near_m and far_m are 10th and 90th pixel percentiles, not confidence limits.")
    if usb:
        report.update(camera="USB stereo", spread_note="Provisional pixel-error envelope. "
                      "No correction for calibration drift, depth bias or mismatched patches.",
                      reference_origin="midpoint of stereo lenses", region="central 51 by 51 pixels in left view")
    with (out/"report.json").open("x",encoding="utf-8") as file:
        json.dump(report,file,indent=2,allow_nan=False)
    return report


def measure(source,target_m,frames,out,progress=None,cancel=None):
    if __package__:
        from .zed_reader import ZedSource
    else:
        from zed_reader import ZedSource
    if Path(out).exists():raise FileExistsError("Choose a new results directory.")
    with ZedSource(source) as stream:
        return board_report(stream,target_m,frames,out,progress,cancel)


def measure_usb(camera, profile, target_m, frames, out, progress=None, cancel=None):
    """Measure an independent flat textured panel with a fixed USB rig. No YOLO model."""
    from types import SimpleNamespace
    if __package__:
        from .calibrate_pair import load_rig
        from .capture_device import Capture
        from .measurements import Surface
    else:
        from calibrate_pair import load_rig
        from capture_device import Capture
        from measurements import Surface
    if type(camera) is not int or camera<0:
        raise ValueError("Select a local USB camera number.")
    if Path(out).exists():
        raise FileExistsError("Choose a new results directory.")
    rig=load_rig(profile)
    if min(rig.width,rig.height)<51:
        raise ValueError("This camera mode is too small for the USB board test.")
    x,y=rig.width//2,rig.height//2
    box=x-25,y-25,x+26,y+26
    with Capture(source=camera,width=rig.width*2,height=rig.height) as cam:
        def readings():
            # Drop the initial frames while exposure settles.
            for i in range(frames+10):
                if cancel and cancel.is_set():
                    raise InterruptedError("Stopped the board test.")
                f=cam.read()
                if f is None:raise ValueError("The camera stopped before the test finished.")
                if i<10:continue
                l,r=rig.split(f.bgr)
                estimate=rig.estimate(l,r,box)
                value=(Surface(estimate.range_m,estimate.near_m,estimate.far_m,estimate.matches)
                       if estimate else None)
                yield SimpleNamespace(index=f.index,time_s=f.time_s,surface=value)
        return board_report(readings(),target_m,frames,out,progress,cancel,usb=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--live-board",action="store_true",help="Only use with a fixed test stand")
    mode.add_argument("--svo",type=Path)
    parser.add_argument("--target-m",type=float,required=True,help="Tape-measured distance from left camera to test board")
    parser.add_argument("--frames",type=int,default=120)
    parser.add_argument("--out",type=Path,required=True)
    args=parser.parse_args()
    try:
        result=measure(args.svo,args.target_m,args.frames,args.out)
        print(json.dumps(result["range_m"],indent=2))
    except (ValueError,OSError,RuntimeError,ImportError) as exc:
        parser.error(str(exc))


if __name__=="__main__":
    main()
