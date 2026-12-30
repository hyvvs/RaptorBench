"""Review-only motion and behaviour candidates. Never writes annotations.

Image changes include camera movement. Ground estimates use paired survey
records and a timing screen, without assuming exposure synchronization.
Scores and votes describe evidence within this interval only.
"""
from __future__ import annotations

from collections import Counter
import csv
from dataclasses import dataclass
import json
import math
from statistics import median
from types import SimpleNamespace

if __package__:
    from . import model_catalog
else:
    import model_catalog


@dataclass(frozen=True)
class Suggestion:
    label: str
    evidence: str


@dataclass(frozen=True)
class Interval:
    segment: int
    samples: list
    boxes: dict

    @property
    def span(self):
        return self.samples[-1]["t"]-self.samples[0]["t"]

    @property
    def complete(self):
        return (len(self.samples)>=10 and self.span>=.75 and
                all(0 < b["t"]-a["t"] <= .35 for a,b in zip(self.samples,self.samples[1:])))


def interval(book, segment, start, end):
    """Use only the original positions within one confirmed continuous track."""
    if model_catalog.file_digest(book.path) != book.digest:
        raise ValueError("The observations changed. Reopen the recording.")
    if segment not in book.groups or start > end:
        raise ValueError("Choose an ordered interval in one sighting.")
    rows = [s for s in book.groups[segment]["samples"] if start<=s["frame"]<=end]
    if len(rows) != end-start+1:
        raise ValueError("Choose frames within the sighting.")
    association = book.path.with_name("association.csv")
    if book.camera and association.exists():
        # A camera detection can predate a continuity veto in the survey.
        with association.open(encoding="utf-8-sig",newline="") as stream:
            track = book.groups[segment]["track"]
            identity, count = None, 0
            for record in csv.DictReader(stream):
                frame = int(record["frame"])
                if not start<=frame<=end:
                    continue
                key = record["generation"],record["encounter"]
                if (frame!=start+count or record["state"]!="tracking" or not all(key)
                        or record["segment"]!=str(segment) or record["track_id"]!=str(track)
                        or (identity and key!=identity)):
                    raise ValueError("Choose an uninterrupted interval within one visual encounter.")
                identity = key
                count += 1
            if count!=len(rows):
                raise ValueError("Incomplete visual encounter log.")
    boxes = {}
    fields = ("x1","y1","x2","y2") if book.camera else ("left","top","right","bottom")
    with book.path.open(encoding="utf-8-sig", newline="") as stream:
        for record in csv.DictReader(stream):
            if record["state"]!="tracking" or int(record["segment"])!=segment:
                continue
            frame = int(record["frame"])
            if not start<=frame<=end or not all(record.get(k) for k in fields):
                continue
            if record.get("count") and int(record["count"])!=1:
                continue
            box = tuple(int(record[k]) for k in fields)
            l,t,r,b = box
            if 0<=l<r and 0<=t<b:
                boxes[frame] = box
    if model_catalog.file_digest(book.path)!=book.digest:
        raise ValueError("The observations changed during analysis.")
    return Interval(segment,rows,boxes)


def _windows(timed):
    """Median positions in five equal elapsed-time bins, with no interpolation."""
    if len(timed)<10 or timed[-1][0]<=timed[0][0]:
        return []
    bins = [[] for _ in range(5)]
    for t,p in timed:
        i = min(4,int(5*(t-timed[0][0])/(timed[-1][0]-timed[0][0])))
        bins[i].append(p)
    if min(map(len,bins))<2:
        return []
    return [tuple(map(median,zip(*values))) for values in bins]


def _path(pts, scale, unit, source):
    if not pts:
        return []
    steps = [(b[0]-a[0],b[1]-a[1]) for a,b in zip(pts,pts[1:])]
    lengths = [math.hypot(*v) for v in steps]
    length = sum(lengths)
    if min(lengths)<.35*scale or length<4*scale or max(lengths)>.55*length:
        return []
    angles = [math.degrees(math.atan2(a*d-b*c, a*c+b*d))
              for (a,b),(c,d) in zip(steps,steps[1:])]
    direct = math.dist(pts[0][:2],pts[-1][:2])/length
    net = abs(sum(angles))
    if direct>=.97 and max(map(abs,angles))<20:
        label = "Straight motion"
    elif net>=35 and net>=.75*sum(map(abs,angles)) and max(map(abs,angles))<140:
        label = "Turn"
    else:
        return []
    return [Suggestion(f"{label} ({source})",
        f"Five time windows, {length:.1f} {unit} across window centres, "
        f"{net:.0f}° net heading change. Displacement/path ratio {direct:.2f}.")]


def _range(samples):
    if not samples or any(s["near_m"] is None or s["range_m"] is None for s in samples):
        return []
    windows = _windows([(s["t"], (s["range_m"],s["range_m"]-s["near_m"])) for s in samples])
    if not windows:
        return []
    distances, widths = zip(*windows)
    delta = distances[-1]-distances[0]
    if abs(delta)<=max(2*max(widths),.1*median(distances)):
        return []
    if any((b-a)*delta<=0 for a,b in zip(distances,distances[1:])):
        return []
    name = "Increasing separation" if delta>0 else "Decreasing separation"
    return [Suggestion(name, f"Five ordered range medians from {distances[0]:.1f} to "
                       f"{distances[-1]:.1f} m. Both bird and camera can move.")]


def _sustained(timed, scale):
    """Conservative review prompts for long, paired ground trajectories only."""
    if len(timed)<36 or not 6<=timed[-1][0]-timed[0][0]<=24:
        return []
    if any(not 0<b[0]-a[0]<=.35 for a,b in zip(timed,timed[1:])):
        return []
    start,span=timed[0][0],timed[-1][0]-timed[0][0]
    bins=[[] for _ in range(12)]
    for t,xyz in timed:
        bins[min(11,int(12*(t-start)/span))].append((t,*xyz))
    if min(map(len,bins))<3:
        return []
    pts=[tuple(map(median,zip(*group))) for group in bins]
    steps=[tuple(y-x for x,y in zip(a,b)) for a,b in zip(pts,pts[1:])]
    horizontal=[math.hypot(e,n) for _,e,n,_ in steps]
    if min(horizontal)<=scale:
        return []
    length=sum(horizontal)
    ratio=math.dist(pts[0][1:3],pts[-1][1:3])/length
    turns=[math.degrees(math.atan2(e*v-n*u,e*u+n*v))
           for (_,e,n,_),(_,u,v,_) in zip(steps,steps[1:])]
    net=abs(sum(turns))
    dz=pts[-1][3]-pts[0][3]
    slope=math.degrees(math.atan2(dz,length))
    speeds=[d/s[0] for d,s in zip(horizontal,steps)]
    speed=median(speeds)
    detail=(f"Twelve ground position medians over {span:.1f} s. "
            f"{net:.0f}° net turn, height change {dz:+.1f} m, "
            f"mean path angle {slope:+.1f}°. ")
    if (net>=270 and net>=.9*sum(map(abs,turns)) and ratio<=.25
            and max(map(abs,turns))<=90 and sum(abs(a)>=8 for a in turns)>=8):
        if dz>3*scale and all(s[3]>0 for s in steps):
            return [Suggestion("Climbing circle candidate",detail+
                "Possible thermal soaring. The path alone cannot establish lift or its cause.")]
        return [Suggestion("Sustained circling candidate",detail+"Check the loop against the recording.")]
    if dz>=-3*scale or any(s[3]>=0 for s in steps):
        return []
    angles=[math.degrees(math.atan2(s[3],d)) for d,s in zip(horizontal,steps)]
    if slope<=-30 and max(angles)<=-20:
        return [Suggestion("Steep descent (dive candidate)",detail+
            "Check the video for posture. A descent cannot establish intent.")]
    # Compare disjoint parts of the descent. Require each speed interval
    # to clear the previous one even after allowing for stereo range error.
    parts=[]
    for i in (0,4,8):
        dt=pts[i+3][0]-pts[i][0]
        drop=pts[i][3]-pts[i+3][3]
        parts.append((drop/dt,scale/dt))
    if (median(angles[-3:])<=-25 and parts[-1][0]-parts[0][0]>=4 and
            all(a+ea<b-eb for (a,ea),(b,eb) in zip(parts,parts[1:]))):
        return [Suggestion("Accelerating descent (dive candidate)",detail+
            f"Downward speed rose from {parts[0][0]:.1f} to {parts[-1][0]:.1f} m/s. "
            "Check posture and camera alignment on video.")]
    if (-15<=slope<=-2 and ratio>=.98 and max(map(abs,turns))<=12
            and max(abs(x-speed) for x in speeds)<=.2*speed
            and max(abs(x-slope) for x in angles)<=5):
        return [Suggestion("Glide-like trajectory",detail+
            "Steady shallow descent. Check wingbeats on video before labelling gliding.")]
    return []


def _world(book, data):
    """Pair only logged stereo sightings and *actual poses* from the same frame."""
    guidance = book.path.with_name("guidance.jsonl")
    positions = book.path.with_name("stereo_positions.csv")
    if not (book.camera and guidance.is_file() and positions.is_file()):
        return []
    if __package__:
        from .local_guidance import world_fix
    else:
        from local_guidance import world_fix
    samples = {s["frame"]:s for s in data.samples}
    track = book.groups[data.segment]["track"]
    fixes = {}
    with positions.open(encoding="utf-8-sig",newline="") as stream:
        for row in csv.DictReader(stream):
            frame = int(row["frame"])
            if frame not in samples:
                continue
            if (frame in fixes or row["state"]!="tracking" or int(row["segment"])!=data.segment
                    or int(row["track_id"])!=track or float(row["range_m"])!=samples[frame]["range_m"]
                    or float(row["near_m"])!=samples[frame]["near_m"]):
                return []
            xyz = tuple(float(row[k]) for k in ("forward_m","right_m","down_m"))
            measured = float(row["range_m"])
            far = float(row["far_m"])
            when = float(row["capture_s"])
            if (not math.isclose(math.hypot(*xyz),measured,rel_tol=1e-5) or xyz[0]<=0
                    or not math.isfinite(when) or not measured<=far<math.inf):
                return []
            fixes[frame] = when, int(row["generation"]), xyz, max(far-measured,measured-float(row["near_m"]))
    if len(fixes)!=len(samples) or len({p[1] for p in fixes.values()})!=1:
        return []
    times = [fixes[f][0]-s["t"] for f,s in samples.items()]
    if max(times)-min(times)>.005:
        return []
    points = {}
    with guidance.open(encoding="utf-8") as file:
        header = json.loads(next(file,"{}"))
        if header.get("model_sha256")!=book.model or header.get("class_id")!=book.class_id:
            return []
        for line in file:
            item = json.loads(line)
            frame = item.get("frame")
            if frame not in fixes or item.get("vision")!="tracking":
                continue
            when, generation, xyz, error = fixes[frame]
            if item.get("capture_s")!=when or item.get("generation")!=generation:
                return []
            fields = ("stamp","east","north","alt","roll","pitch","yaw")
            pose = SimpleNamespace(**{k:float(item["pose"][k]) for k in fields})
            if not all(map(math.isfinite,vars(pose).values())):
                return []
            skew = abs(pose.stamp-when)
            if skew<=.04 and (frame not in points or points[frame][0]>skew):
                xyz_world = world_fix(pose,SimpleNamespace(xyz_frd=xyz))
                if not all(map(math.isfinite,xyz_world)):
                    return []
                points[frame] = skew, xyz_world, error
    timed = [(s["t"],points[f][1]) for f,s in samples.items() if f in points]
    if (len(timed)<10 or timed[-1][0]-timed[0][0]<.9*data.span
            or any(b[0]-a[0]>.35 for a,b in zip(timed,timed[1:]))):
        return []
    bins = _windows(timed)
    scale = max(1.,2*max(e for _,_,e in points.values()))
    results = _path(bins,scale,"m","estimated ground track")
    if bins:
        heights = [p[2] for p in bins]
        dz = heights[-1]-heights[0]
        if abs(dz)>3*scale and all((b-a)*dz>0 for a,b in zip(heights,heights[1:])):
            results.append(Suggestion("Estimated ascent" if dz>0 else "Estimated descent",
                f"Five ordered height medians, change {dz:+.1f} m."))
    results.extend(_sustained(timed,scale))
    return [Suggestion(r.label, r.evidence+f" {len(points)} paired stereo and pose records. "
                       "Timing and pose error can affect this estimate.") for r in results]


def suggest(book,data):
    if not data.complete:
        return [],"Choose at least 10 frames spanning 0.75 s, with no gaps over 0.35 s."
    notes = []
    results = _range(data.samples)
    if len(data.samples)==len(data.boxes):
        centres = []
        sizes = []
        for sample in data.samples:
            left,top,right,bottom = data.boxes[sample["frame"]]
            centres.append((sample["t"],((left+right)/2,(top+bottom)/2)))
            sizes.append(max(right-left,bottom-top))
        results.extend(_path(_windows(centres),max(3.,.5*median(sizes)),"px","image"))
    try:
        results.extend(_world(book,data))
    except (OSError,ValueError,TypeError,KeyError,AttributeError,OverflowError,csv.Error,ImportError):
        notes.append("Unable to match the survey logs for ground motion.")
    if not results:
        notes.append("Insufficient or inconsistent motion evidence. Review visually.")
    return results, " ".join(notes)


def review_rig(book, choose):
    """Use the same rectification for crops as the original stereo detector."""
    if not book.camera:
        return None
    path = book.path.with_name("manifest.json")
    if not path.is_file() or path.stat().st_size>1_048_576:
        raise ValueError("Keep the original camera manifest beside the recording.")
    manifest = json.loads(path.read_text(encoding="utf-8"))
    if manifest.get("detector_sha256")!=book.model or manifest.get("class_id")!=book.class_id:
        raise ValueError("The camera manifest disagrees with this sighting.")
    if manifest.get("format")=="RaptorBench/field-v1" and "calibration" in manifest and not manifest["calibration"]:
        return None
    if manifest.get("format")!="RaptorBench/bird-stream-v1" or not manifest.get("calibration_sha256"):
        raise ValueError("A stereo crop requires an integrated survey with fingerprinted calibration.")
    archived = book.path.with_name("stereo.json")
    selected = archived if archived.is_file() else choose()
    if not selected or model_catalog.file_digest(selected)!=manifest["calibration_sha256"]:
        raise ValueError("Choose the original stereo calibration.")
    if __package__:
        from .calibrate_pair import load_rig
    else:
        from calibrate_pair import load_rig
    return load_rig(selected)


def classify(data, read, rig, model, digest):
    """Use independent behaviour-classification weights on up to 15 bird crops."""
    if model.task!="classify":
        raise ValueError("Choose a YOLO classification model trained on behaviour crops.")
    labels = model_catalog._labels(model.names)
    if len(labels)<2 or len(set(labels.values()))!=len(labels):
        raise ValueError("Choose a model with at least two distinct behaviour labels.")
    if not data.complete or len(data.samples)!=len(data.boxes):
        return [], "Need uninterrupted detections and unambiguous boxes."
    count = min(15,len(data.samples))
    crops = []
    for i in range(count):
        frame = data.samples[round(i*(len(data.samples)-1)/(count-1))]["frame"]
        image = read(frame)
        if rig:
            image = rig.split(image)[0]
        l,t,r,b = data.boxes[frame]
        if not (0<l<r<image.shape[1] and 0<t<b<image.shape[0] and min(r-l,b-t)>=12):
            return [],"An image crop is too small or clipped."
        crops.append(image[t:b,l:r].copy())
    results = list(model.predict(crops,verbose=False,save=False))
    if len(results)!=count:
        raise ValueError("The behaviour model skipped a frame.")
    votes = Counter()
    for result in results:
        cls = int(result.probs.top1)
        score = float(result.probs.top1conf)
        if cls not in labels or not 0<=score<=1:
            raise ValueError("Invalid classification result.")
        if score>=.8:
            votes[cls]+=1
    if not votes or max(votes.values())<.8*count:
        return [], "Weak or inconsistent behaviour predictions. Try a shorter interval."
    winner, support = votes.most_common(1)[0]
    return [Suggestion(labels[winner],f"{support}/{count} crops agreed with top score ≥ 0.80. "
                       f"Behaviour model SHA-256 {digest}.")], ""
