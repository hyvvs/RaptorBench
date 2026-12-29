"""Review recorded bird footage locally, with one row per reported detection.

A model label is a suggestion. The tracker ID is temporary and can change.
A new segment starts after any gap or ambiguous association. Only aligned ZED
depth and a corresponding instance mask can produce a distance measurement.
"""
from collections import Counter, deque
from contextlib import contextmanager
import argparse
import csv
from dataclasses import dataclass
import json
from math import hypot, isfinite
from pathlib import Path
from types import SimpleNamespace
import numpy as np

if __package__:
    from .vision_support import _load_models, _bird_index, _detections, _crossed, _motion, Votes
    from .measurements import RangeTrend, bird_surface
    from .model_catalog import Selection, file_digest, label_map, resolve_label, verify_file
else:
    from vision_support import _load_models, _bird_index, _detections, _crossed, _motion, Votes
    from measurements import RangeTrend, bird_surface
    from model_catalog import Selection, file_digest, label_map, resolve_label, verify_file

MODEL_FIELDS=("detector_model","detector_sha256","detector_class_id","detector_label")
FIELDS=("frame","elapsed_s","state","segment","track_id","detection_score","left","top",
        "right","bottom","species_suggestion","species_score","image_direction",
        "vx_px_s","vy_px_s","range_m","surface_p10_m","surface_p90_m","valid_pixels",
        "relative_range_rate_mps","range_status",*MODEL_FIELDS,"verified_species","behaviour_notes")


def _csv_text(value):
    """Keep model names, labels and predictions from becoming spreadsheet formulas."""
    if isinstance(value,str) and value.lstrip().startswith(("=","+","-","@")):
        return "'"+value
    return value


@dataclass
class Segment:
    number:int
    votes:Votes
    motion:deque
    history:RangeTrend


class Flock:
    def __init__(self,classifier=None):
        self.classifier=classifier
        self.active={}
        self.previous={}
        self.next_segment=1
        self.time=None
        self.shape=None

    def process(self,sample,detections,get_mask=lambda i:None):
        t=sample.time_s
        if not isfinite(t) or t<0 or (self.time is not None and t<=self.time):
            raise ValueError("Invalid or reordered recording timestamps.")
        h,w=sample.bgr.shape[:2]
        if (self.time is not None and t-self.time>1) or self.shape!=(h,w):
            self.active.clear()
            self.previous.clear()
        self.time=t
        self.shape=(h,w)
        counts=Counter(b.track for b in detections)
        current,states={},{}
        rows=[]
        for bird in detections:
            key=bird.track
            x1,y1,x2,y2=bird.box
            row=dict.fromkeys(FIELDS)
            row.update(frame=sample.index,elapsed_s=t,track_id=key,
                       detection_score=bird.confidence,left=x1,top=y1,right=x2,bottom=y2,
                       species_suggestion="unknown",image_direction="unknown",range_status="No reliable ID")
            rows.append(row)
            if key is None:
                row["state"]="unconfirmed"
                continue
            overlap=any(_crossed(bird,other,self.previous)
                        for other in detections if bird is not other)
            last=self.previous.get(key)
            jump=(last is not None and hypot(*[p-q for p,q in zip(bird.centre,last.centre)])
                  >0.25*hypot(h,w))
            if counts[key]!=1 or overlap or jump:
                row["state"]="ambiguous"
                continue
            segment=self.active.get(key)
            if segment is None:
                segment=Segment(self.next_segment,Votes(self.classifier),deque(maxlen=64),RangeTrend())
                self.next_segment+=1
            current[key]=bird
            states[key]=segment
            species,confidence=segment.votes.predict(sample.bgr,bird.box,t)
            vx,vy,direction=_motion(segment.motion,t,bird.centre)
            row.update(state="tracking",segment=segment.number,species_suggestion=_csv_text(species),
                       species_score=confidence,vx_px_s=vx,vy_px_s=vy,image_direction=direction)
            surface=None
            if sample.xyz is None:
                row["range_status"]="No aligned stereo depth"
            else:
                mask=get_mask(bird.mask_index) if bird.mask_index>=0 else None
                if mask is None:
                    row["range_status"]="No instance mask"
                else:
                    surface=bird_surface(sample.xyz,mask,bird.box)
                    row["range_status"]="Insufficient or inconsistent depth"
            rate=segment.history.update(t,surface)
            if surface:
                row.update(range_m=surface.distance,surface_p10_m=surface.low,
                           surface_p90_m=surface.high,valid_pixels=surface.pixels,
                           relative_range_rate_mps=rate,range_status="Provisional stereo estimate")
        self.previous=current
        self.active=states
        return rows


@contextmanager
def frames_from(path):
    if path.suffix.lower() in (".svo",".svo2"):
        if __package__:
            from .zed_reader import ZedSource
        else:
            from zed_reader import ZedSource
        with ZedSource(path) as src:
            yield src
        return
    if path.suffix.lower() not in (".mp4",".m4v",".avi",".mkv",".mov",".webm"):
        raise ValueError("Use a local video or a ZED SVO/SVO2 recording.")
    import cv2
    cap=cv2.VideoCapture(str(path.resolve()))
    try:
        if not cap.isOpened():
            raise ValueError("Could not decode this video.")
        fps=float(cap.get(cv2.CAP_PROP_FPS))
        if not isfinite(fps) or fps<=0:
            raise ValueError("Use a video with a known constant frame rate.")
        def read():
            index=0
            while True:
                ok,bgr=cap.read()
                if not ok or bgr is None:
                    return
                yield SimpleNamespace(index=index,time_s=index/fps,bgr=bgr,xyz=None)
                index+=1
        yield read()
    finally:
        cap.release()


def read_detections(model,class_id,sample):
    result=model.track(sample.bgr,classes=[class_id],tracker="botsort.yaml",persist=True,
                       conf=0.1,verbose=False,save=False,retina_masks=True)[0]
    h,w=sample.bgr.shape[:2]
    birds=_detections(result,class_id,w,h)
    masks=getattr(result,"masks",None) if model.task=="segment" else None
    def get_mask(i):
        if masks is None or result.boxes is None:
            return None
        data=masks.data
        if len(data)!=len(result.boxes) or not 0<=i<len(data):
            return None
        mask=data[i].cpu().numpy()
        return np.asarray(mask) if mask.shape==(h,w) else None
    return birds,get_mask


def review_stream(stream,model,classifier,out,progress=None,cancel=None,*,selection=None,source_sha256=None):
    """Review already loaded inputs. File verification happens in review_file."""
    if model.task not in ("detect","segment"):
        raise ValueError("Choose a YOLO bird detection or segmentation model.")
    if classifier is not None and classifier.task!="classify":
        raise ValueError("The optional species model must be an image classifier.")
    if selection is None:
        class_id=_bird_index(model,None)
        metadata=dict(detector_model=None,detector_sha256=None,detector_class_id=class_id,
                      detector_label=label_map(model)[class_id])
    else:
        class_id=resolve_label(model,selection)
        metadata=dict(detector_model=selection.path.name,detector_sha256=selection.digest,
                      detector_class_id=class_id,detector_label=selection.label)
    csv_metadata={key:_csv_text(value) for key,value in metadata.items()}
    # A caller may reuse a loaded detector for another species or recording.
    # Keep persistence within this review only.
    trackers=getattr(getattr(model,"predictor",None),"trackers",None)
    if isinstance(trackers,(list,tuple)):
        for tracker in trackers:
            tracker.reset()
    from PIL import Image
    flock=Flock(classifier)
    best={}
    out=Path(out)
    out.mkdir(parents=True,exist_ok=False)
    crops=out/"crops"
    crops.mkdir()
    summary=dict(frames=0,sightings=0,ranged=0,ambiguous=0,segments=0,**metadata)
    if source_sha256:
        summary["source_sha256"]=source_sha256
    with (out/"birds.csv").open("x",encoding="utf-8",newline="") as file, \
         (out/"frames.csv").open("x",encoding="utf-8",newline="") as counts:
        writer=csv.DictWriter(file,fieldnames=FIELDS)
        writer.writeheader()
        frame_log=csv.writer(counts)
        frame_log.writerow(["frame","elapsed_s","detections","ranged"])
        for sample in stream:
            if cancel and cancel.is_set():
                raise InterruptedError("Cancelled. Partial CSVs retained without a final summary.")
            birds,mask=read_detections(model,class_id,sample)
            rows=flock.process(sample,birds,mask)
            for record in rows:
                record.update(csv_metadata)
                writer.writerow(record)
                if record["state"]!="tracking":
                    continue
                seg=record["segment"]
                x1,y1,x2,y2=(record[key] for key in ("left","top","right","bottom"))
                score=(x2-x1)*(y2-y1)*record["detection_score"]
                if seg in best and score<=best[seg][0]:
                    continue
                name=f"segment_{seg:06d}.jpg"
                image=Image.fromarray(sample.bgr[y1:y2,x1:x2,::-1].copy())
                image.thumbnail((600,600))
                image.save(crops/name,quality=92)
                best[seg]=(score,record,name)
            counted=sum(r["range_m"] is not None for r in rows)
            frame_log.writerow([sample.index,sample.time_s,len(rows),counted])
            summary["frames"]+=1
            summary["sightings"]+=len(rows)
            summary["ranged"]+=counted
            summary["ambiguous"]+=sum(r["state"]=="ambiguous" for r in rows)
            if progress:progress(summary["frames"])
    if not summary["frames"]:raise ValueError("No frames decoded.")
    with (out/"check_ids.csv").open("x",encoding="utf-8",newline="") as file:
        reviewer=csv.writer(file)
        reviewer.writerow(["segment","track_id","frame","elapsed_s","preview",*MODEL_FIELDS,
                           "verified_species","behaviour_notes"])
        for seg,(_,r,name) in sorted(best.items()):
            reviewer.writerow([seg,r["track_id"],r["frame"],r["elapsed_s"],"crops/"+name,
                               *(r[key] for key in MODEL_FIELDS),"",""])
    summary["segments"]=flock.next_segment-1
    summary["note"]="Sightings count detections in each frame. Missing ranges are unknown."
    (out/"summary.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")
    return summary


def review_file(source,detector,classifier,out,progress=None,cancel=None,*,selection=None):
    path=Path(source)
    if not path.is_file():
        raise ValueError("Select an existing, recorded video.")
    if not detector:raise ValueError("Supply trusted local YOLO weights.")
    if Path(out).exists():raise FileExistsError("Choose a new results directory.")
    detector=Path(detector).expanduser().resolve()
    if detector.suffix.lower()!=".pt" or not detector.is_file():
        raise ValueError("Choose an existing, trusted local .pt file.")
    if selection is not None:
        if detector!=selection.path:
            raise ValueError("The chosen bird belongs to a different model. Select the model and bird again.")
        verify_file(selection)
    else:
        digest=file_digest(detector)
    model,species=_load_models(detector,classifier)
    if selection is None:
        # A legacy command without a picker can only select the unique generic bird class.
        if model.task not in ("detect","segment"):
            raise ValueError("Choose a YOLO bird detection or segmentation model.")
        index=_bird_index(model,None)
        selection=Selection(detector,digest,model.task,index,label_map(model)[index])
    source_hash = file_digest(path) if path.suffix.lower() in (".mp4", ".avi") else None
    with frames_from(path) as src:
        return review_stream(src,model,species,out,progress,cancel,selection=selection,source_sha256=source_hash)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("--detector",required=True,type=Path)
    parser.add_argument("--classifier",type=Path)
    parser.add_argument("--out",required=True,type=Path)
    args=parser.parse_args()
    try:print(json.dumps(review_file(**vars(args)),indent=2))
    except (ValueError,OSError,RuntimeError,ImportError) as exc:parser.error(str(exc))


if __name__=="__main__":
    main()
