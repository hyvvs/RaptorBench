"""Offline cross-session review of same-label sightings. No flight interface."""
from __future__ import annotations

import argparse
import base64
import csv
from dataclasses import dataclass
import html
import json
from pathlib import Path
import re
import shutil
import tempfile

import cv2 as cv

if __package__:
    from . import framing_export, identity_guard
else:
    import framing_export, identity_guard

MAX_ENCOUNTERS = 128
MAX_IMAGES = 3
COLUMNS = ("encounter_a","frames_a","encounter_b","frames_b","texture","colour",
           "review_status","verified_individual_id","observer","notes")


@dataclass(frozen=True)
class View:
    frame: int
    time: float
    features: identity_guard.Appearance
    thumbnail: str


@dataclass(frozen=True)
class Candidate:
    encounter: int
    texture: float
    colour: float

    @property
    def score(self):
        # A sorting key, never a calibrated probability.
        return .7*self.texture+.3*self.colour


def _metadata(folder):
    data = json.loads((folder/"manifest.json").read_text(encoding="utf-8"))
    digest = data.get("detector_sha256")
    label = data.get("label")
    class_id = data.get("class_id")
    if (data.get("format") != "RaptorBench/bird-stream-v1" or data.get("end_reason") != "stopped"
            or not isinstance(digest,str) or not re.fullmatch("[a-f0-9]{64}",digest)
            or not isinstance(label,str) or not label.strip() or type(class_id) is not int or class_id<0):
        raise ValueError("Choose completed integrated sessions with verified model labels.")
    return digest,class_id,label


def _view(i,t,left,box):
    features = identity_guard._describe(left,box)
    if features is None:
        return None
    x1,y1,x2,y2 = box
    crop = left[y1:y2,x1:x2]
    scale = min(3.,144/max(crop.shape[:2]))
    image = cv.resize(crop,(max(1,round(scale*crop.shape[1])),max(1,round(scale*crop.shape[0]))),
                      interpolation=cv.INTER_AREA if scale<1 else cv.INTER_LINEAR)
    ok,encoded = cv.imencode(".jpg",image)
    if not ok:
        raise ValueError("Could not encode a preview.")
    return View(i,t,features,base64.b64encode(encoded).decode("ascii"))


def _views(folder):
    rig,count = framing_export._check_archive(folder)
    source = cv.VideoCapture(str(folder/"capture.avi"))
    samples = {}
    seen = 0
    try:
        if not source.isOpened():
            raise ValueError("Cannot decode the original recording.")
        for i,t,_,key,box in framing_export._records(folder):
            ok,image = source.read()
            if not ok:
                raise ValueError("The camera log extends beyond the video.")
            seen += 1
            if not key:
                continue
            encounter = key[0]
            if encounter<1:
                raise ValueError("Invalid encounter number.")
            views = samples.setdefault(encounter,[])
            if len(samples)>MAX_ENCOUNTERS:
                raise ValueError("Choose recordings with at most 128 encounters per session.")
            if len(views)>=MAX_IMAGES or (views and t-views[-1].time<.15):
                continue
            left,_ = rig.split(image)
            item = _view(i,t,left,box)
            if item is not None:
                views.append(item)
        if seen!=count or source.read()[0]:
            raise ValueError("Recorded frame count does not match the manifest.")
    finally:
        source.release()
    return samples


def _rank(views, candidates):
    """At least two independent pairs, each from distinct frames on both sides."""
    if len(views)<2:
        return []
    matches = []
    for encounter,other in candidates.items():
        pairs = []
        for i,a in enumerate(views):
            for j,b in enumerate(other):
                texture,colour,_ = identity_guard.compare(a.features,b.features)
                if texture >= .6 and colour >= .85:
                    pairs.append((i,j,texture,colour))
        pair_scores = [Candidate(encounter,min(t,u),min(c,v))
                       for i,j,t,c in pairs for k,l,u,v in pairs if i<k and j!=l]
        if pair_scores:
            matches.append(max(pair_scores,key=lambda item:item.score))
    return sorted(matches,key=lambda item:(-item.score,item.encounter))


def _images(tag,number,views):
    figures = []
    for v in views:
        figures.append(f'<figure><img alt="Frame {v.frame}" src="data:image/jpeg;base64,{v.thumbnail}">'
                       f'<figcaption>Frame {v.frame} · {v.time:.2f} s</figcaption></figure>')
    return f'<h3>{tag} · Encounter {number}</h3><div>{"".join(figures)}</div>'


def _report(first,second,label,destination):
    out = ['''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Raptor Bench · Encounter review</title>
<style>body{max-width:980px;margin:2em auto;padding:0 1em;color:#173330;background:#f4f7f5;
font:16px/1.5 system-ui}h1,h2,h3{line-height:1.15}section{border-top:2px solid #93ada3;
margin:2em 0}article{padding:.3em 1em;margin:.8em 0;background:white;border-radius:10px}
div{display:flex;flex-wrap:wrap;gap:12px}figure{margin:0}img{background:#e8efec;
width:144px;height:120px;object-fit:contain}figcaption{font-size:.84em}strong{color:#8f4109}</style>
<h1>Encounter review</h1><p>Session A is the first recording you selected. Session B is the comparison.
Only short, accepted visual encounters appear here. Similarity suggests frames to inspect.
It cannot establish identity. Leave the individual ID blank in review.csv unless you have separate evidence.</p>''',
           f'<p>Selected label <b>{html.escape(label)}</b> · {len(first)} encounters in A · {len(second)} in B</p>']
    with (destination/"review.csv").open("x",encoding="utf-8",newline="") as file:
        csvout = csv.writer(file)
        csvout.writerow(COLUMNS)
        def frames(items):
            return " ".join(str(item.frame) for item in items)
        if not first:
            out.append("<p>No accepted encounters in session A.</p>")
        for num,views in first.items():
            out.append("<section>"+_images("A",num,views))
            matches = _rank(views,second)
            if not matches:
                status = "insufficient images" if len(views)<2 else "no supported comparison"
                out.append(f'<p>Withheld · {status}</p>')
                csvout.writerow([num,frames(views),"","","","",status,"","",""])
            else:
                status = "ambiguous" if len(matches)>1 else "unverified"
                out.append(f'<p><strong>{status.capitalize()}</strong> · {len(matches)} candidates. '
                           'At most three appear here. All are in the CSV.</p>')
                for i,item in enumerate(matches):
                    other = second[item.encounter]
                    csvout.writerow([num,frames(views),item.encounter,frames(other),
                                     round(item.texture,4),round(item.colour,4),status,"","",""])
                    if i<3:
                        out.extend(["<article>",_images("B",item.encounter,other),
                                    f"<p>Texture {item.texture:.2f} · Colour {item.colour:.2f}</p></article>"])
            out.append("</section>")
    (destination/"review.html").write_text("\n".join(out)+"</html>\n",encoding="utf-8")


def export(session_a,session_b,output_parent=None):
    a,b = [Path(p).expanduser().resolve() for p in (session_a,session_b)]
    if a==b or (a/"capture.avi").samefile(b/"capture.avi"):
        raise ValueError("Choose two different recordings.")
    info = _metadata(a)
    if info != _metadata(b):
        raise ValueError("Choose sessions recorded with the same model and selected class.")
    first,second = _views(a),_views(b)
    destination = Path(tempfile.mkdtemp(prefix="encounters_",dir=output_parent or a))
    try:
        _report(first,second,info[-1],destination)
    except BaseException:
        shutil.rmtree(destination,ignore_errors=True)
        raise
    return destination


def desktop():
    from concurrent.futures import ThreadPoolExecutor
    from tkinter import Tk, filedialog, messagebox, ttk
    import webbrowser
    root = Tk()
    root.withdraw()
    try:
        sessions = []
        for letter in ("A","B"):
            folder = filedialog.askdirectory(title=f"Select session {letter} · completed survey_camera_…")
            if not folder:
                return
            sessions.append(folder)
        root.title("Raptor Bench · Compare encounters")
        ttk.Label(root,text="Checking both recordings and comparing sightings…",padding=22).pack()
        root.protocol("WM_DELETE_WINDOW",lambda:None)
        root.deiconify()
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(export,*sessions)
            def done():
                if result.done():
                    root.quit()
                else:
                    root.after(100,done)
            root.after(100,done)
            root.mainloop()
            destination = result.result()
        webbrowser.open((destination/"review.html").as_uri())
        messagebox.showinfo("Local comparison",f"Saved review.html and review.csv in\n{destination}")
    except Exception as exc:
        messagebox.showerror("Could not compare sessions",str(exc))
    finally:
        root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions",nargs="*",type=Path)
    parser.add_argument("--output-parent",type=Path)
    args = parser.parse_args()
    if not args.sessions:
        desktop()
    elif len(args.sessions)!=2:
        parser.error("Choose two session folders.")
    else:
        try:
            print(export(*args.sessions,args.output_parent))
        except Exception as exc:
            parser.error(str(exc))


if __name__=="__main__":
    main()
