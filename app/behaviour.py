"""Offline sighting journal. Run python behaviour.py [observations.csv | birds.csv].

Original video and detection files are never edited. Each entry is anchored to
one continuous tracker segment and to frame times from the detection log.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import sys
import tempfile

if __package__:
    from .flight_review import read_tracks
    from .model_catalog import file_digest
else:
    from flight_review import read_tracks
    from model_catalog import file_digest


BEHAVIOURS = ("Gliding", "Soaring", "Flapping", "Hovering", "Diving", "Perching",
              "Feeding", "Interaction", "Unclear")
CONFIDENCE = ("Unrated", "Low", "Moderate", "High")
VIDEO_TYPES = (".mp4", ".m4v", ".avi", ".mkv", ".mov", ".webm")
COLUMNS = ("detection_log_sha256", "detector_sha256", "detector_class_id", "detector_label",
           "segment", "track_id", "start_frame", "end_frame", "start_s", "end_s",
           "observed_span_s", "confirmed_species", "behaviour", "observer_confidence", "notes")


def _safe(text):
    return "'" + text if text.lstrip().startswith(("=", "+", "-", "@", "'")) else text


def _restore(text):
    return text[1:] if text.startswith("'") else text


@dataclass(frozen=True)
class Entry:
    segment: int
    start: int  # inclusive frame indices in the original recording
    end: int
    species: str
    behaviour: str
    confidence: str = "Unrated"
    notes: str = ""


class Journal:
    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()
        if self.path.name.lower() not in ("birds.csv", "observations.csv") or not self.path.is_file():
            raise ValueError("Choose observations.csv or birds.csv from a completed recording.")
        self.output = self.path.with_suffix(".behaviour.csv")
        self.digest = file_digest(self.path)
        report = read_tracks(self.path)
        self.label = report["label"]
        self.model = report["detector_sha256"]
        self.class_id = report["class_id"]
        self.groups = {g["segment"]: g for g in report["tracks"]}
        self.camera = report["source"] == "Camera station"
        self.boxes = {}
        self.source_hash = None
        self.frame_count = None
        if not self.camera:
            manifest = self.path.with_name("summary.json")
            if manifest.exists():
                if manifest.stat().st_size > 1_048_576:
                    raise ValueError("Invalid review summary.")
                info = json.loads(manifest.read_text(encoding="utf-8-sig"))
                if (not isinstance(info, dict) or info.get("sightings") != report["rows"] + report["skipped"]
                        or info.get("detector_sha256") != self.model or info.get("detector_class_id") != self.class_id):
                    raise ValueError("The review summary does not match birds.csv.")
                self.source_hash, self.frame_count = info.get("source_sha256"), info.get("frames")
            with self.path.open(encoding="utf-8-sig", newline="") as stream:
                for r in csv.DictReader(stream):
                    if r["state"] == "tracking" and all(r.get(k) for k in ("left","top","right","bottom")):
                        self.boxes[int(r["segment"]), int(r["frame"])] = tuple(
                            int(r[k]) for k in ("left", "top", "right", "bottom"))
        if self.digest != file_digest(self.path):
            raise ValueError("The detection log changed. Reopen it after recording has stopped.")
        self.entries = []
        self._version = self._saved_hash()
        if self._version is not None:
            self._load()

    def _saved_hash(self):
        if self.output.is_symlink() or (self.output.exists() and not self.output.is_file()):
            raise ValueError("The journal path must be a regular file.")
        return file_digest(self.output) if self.output.exists() else None

    def _row(self, entry):
        if not isinstance(entry, Entry) or any(type(n) is not int for n in (entry.segment, entry.start, entry.end)):
            raise ValueError("Choose an existing segment and whole frames.")
        group = self.groups.get(entry.segment)
        if not group:
            raise ValueError("The selected segment is unavailable.")
        samples = group["samples"]
        first = samples[0]["frame"]
        if not first <= entry.start <= entry.end <= samples[-1]["frame"]:
            raise ValueError("Choose start and end frames in order within this sighting.")
        if not entry.behaviour.strip() or entry.confidence not in CONFIDENCE:
            raise ValueError("Enter a behaviour and select the observer confidence.")
        for text, limit in ((entry.species,256), (entry.behaviour,256), (entry.notes,10000)):
            if len(text)>limit or "\0" in text:
                raise ValueError("Use up to 256 characters for a label and 10,000 for notes. Remove null characters.")
        start, end = samples[entry.start-first]["t"], samples[entry.end-first]["t"]
        return list(map(str, (self.digest, self.model, self.class_id, _safe(self.label),
                              entry.segment, group["track"], entry.start, entry.end, start, end,
                              round(end-start, 9), _safe(entry.species), _safe(entry.behaviour),
                              entry.confidence, _safe(entry.notes))))

    def _load(self):
        with self.output.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.reader(stream, strict=True)
            if next(reader, []) != list(COLUMNS):
                raise ValueError("Unrecognised journal. Keep the existing file and check its column headings.")
            for row in reader:
                if len(row) != len(COLUMNS) or row[0] != self.digest:
                    raise ValueError("Journal belongs to a different or edited detection log.")
                entry = Entry(int(row[4]), int(row[6]), int(row[7]), _restore(row[11]),
                              _restore(row[12]), row[13], _restore(row[14]))
                if row != self._row(entry):
                    raise ValueError("Journal timing, identity or format has changed. Check the original files.")
                self.entries.append(entry)
        if self._version != self._saved_hash():
            raise ValueError("The journal changed. Please reopen it.")

    def save(self, entry, index=None):
        """Pass an index to update a row. None as entry deletes a selected row."""
        rows = list(self.entries)
        if index is None:
            if entry is None:
                raise ValueError("Select an entry first.")
            rows.append(entry)
        elif type(index) is not int or not 0 <= index < len(rows):
            raise ValueError("Select a saved entry first.")
        elif entry is None:
            del rows[index]
        else:
            rows[index] = entry
        if len(set(rows)) != len(rows):
            raise ValueError("This annotation has already been saved.")
        if file_digest(self.path) != self.digest:
            raise ValueError("The detection log changed. Reopen the completed recording.")
        lock = self.output.with_suffix(".csv.lock")
        try:
            token = lock.open("x")
        except FileExistsError:
            raise ValueError("Another save is in progress. Check for an open journal before retrying.") from None
        try:
            with token, tempfile.TemporaryDirectory(dir=self.output.parent) as tmp:
                candidate = Path(tmp)/"journal.csv"
                with candidate.open("x", encoding="utf-8-sig", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(COLUMNS)
                    writer.writerows(self._row(e) for e in rows)
                    stream.flush()
                    os.fsync(stream.fileno())
                version = file_digest(candidate)
                if self._version != self._saved_hash():
                    raise ValueError("The journal changed elsewhere. Reopen it to avoid losing edits.")
                os.replace(candidate, self.output)
                self.entries, self._version = rows, version
        finally:
            lock.unlink(missing_ok=True)


class Preview:
    """Optional frame preview from the recording that produced the log."""
    def __init__(self, book, path):
        path = Path(path).resolve()
        self.path = path
        if not path.is_file() or path.suffix.lower() not in VIDEO_TYPES:
            raise ValueError("Choose a local AVI, MP4, M4V, MKV, MOV or WebM recording.")
        if book.camera:
            if path != book.path.with_name("capture.avi"):
                raise ValueError("Use the original capture.avi beside observations.csv.")
        elif not book.source_hash or file_digest(path) != book.source_hash:
            raise ValueError("Choose the original video and keep its summary.json beside birds.csv.")
        import cv2
        self.cv, self.book = cv2, book
        self.cap = cv2.VideoCapture(str(path))
        try:
            if not self.cap.isOpened():
                raise ValueError("Video cannot be opened.")
            length = self.cap.get(cv2.CAP_PROP_FRAME_COUNT)
            latest = max(g["samples"][-1]["frame"] for g in book.groups.values())
            if not math.isfinite(length) or length <= latest or (book.frame_count and round(length) != book.frame_count):
                raise ValueError("Video length differs from the detection log.")
        except Exception:
            self.close()
            raise

    def frame_data(self, frame):
        cv = self.cv
        if self.cap.get(cv.CAP_PROP_POS_FRAMES) != frame:
            if not self.cap.set(cv.CAP_PROP_POS_FRAMES, frame):
                raise ValueError("The decoder could not seek to this frame.")
        ok, data = self.cap.read()
        if not ok or data is None or self.cap.get(cv.CAP_PROP_POS_FRAMES) != frame+1:
            raise ValueError("The decoder could not confirm the requested frame position.")
        return data

    def read(self, segment, frame):
        from PIL import Image, ImageDraw
        image = Image.fromarray(self.cv.cvtColor(self.frame_data(frame), self.cv.COLOR_BGR2RGB))
        box = self.book.boxes.get((segment,frame))
        if box:
            x,y,r,b = box
            if not (0 <= x < r <= image.width and 0 <= y < b <= image.height):
                raise ValueError("Detection box does not fit the recording.")
            ImageDraw.Draw(image).rectangle((x,y,r-1,b-1), outline="#64ffce", width=max(2,image.width//400))
        image.thumbnail((560,300))
        return image

    def close(self):
        self.cap.release()


def draft(entry, suggestion):
    """Populate a form without changing the saved journal or inferring identity."""
    audit = (f"[Suggested for frames {entry.start}–{entry.end}] "
             f"{suggestion.label}. {suggestion.evidence}")
    return Entry(entry.segment, entry.start, entry.end, entry.species, suggestion.label,
                 "Unrated", "\n".join(filter(None,(entry.notes,audit))))


def main(source=None):
    from concurrent.futures import ThreadPoolExecutor
    if __package__:
        from . import science_dialog
    else:
        import science_dialog
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    root = tk.Tk()
    root.withdraw()
    if not source:
        source = filedialog.askopenfilename(parent=root, title="Open observations.csv or birds.csv",
                                            filetypes=[("Raptor Bench detections","*.csv")])
    if not source:
        root.destroy()
        return
    try:
        book = Journal(source)
    except Exception as exc:
        messagebox.showerror("Could not open detections",str(exc),parent=root)
        root.destroy()
        return
    root.title("Raptor Bench   /   Behaviour journal")
    paper, ink, green = "#f3f6f2","#17363c","#03695d"
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(".",background=paper,foreground=ink)
    style.configure("TButton",padding=(7,5))
    style.configure("Save.TButton",background=green,foreground="white")
    style.map("Save.TButton",background=[("active","#00564b")])
    root.configure(background=paper)
    header = tk.Frame(root,bg=ink,padx=15,pady=10)
    header.pack(fill="x")
    tk.Label(header,text="Behaviour journal",bg=ink,fg="white",
             font=("TkDefaultFont",15,"bold")).pack(side="left")
    tk.Label(header,text=f"Detector label   {book.label[:40]}     /     {len(book.groups)} sightings",
             bg=ink,fg="#def4ea").pack(side="right")
    body = ttk.Frame(root,padding=(15,10))
    body.pack(fill="both",expand=True)
    left = ttk.Frame(body)
    left.pack(side="left",fill="both",expand=True)
    right = ttk.Frame(body)
    right.pack(side="left",fill="both",padx=(16,0))
    groups = list(book.groups)
    menu = ttk.Combobox(left,state="readonly",values=[
        f"Sighting {seg}    •    track {group['track']}    •    {group['samples'][0]['t']:.3f} – "
        f"{group['samples'][-1]['t']:.3f} s" for seg,group in book.groups.items()])
    menu.pack(fill="x",pady=(0,5))
    canvas = tk.Canvas(left,bg="#102d33",highlightthickness=0,width=560,height=300)
    canvas.pack(fill="both",expand=True)
    line = tk.StringVar()
    ttk.Label(left,textvariable=line).pack(anchor="w",pady=(5,0))
    position = tk.IntVar()
    slider = tk.Scale(left,orient="horizontal",variable=position,showvalue=False,bg=paper,
                      troughcolor="#c5ddd3",highlightthickness=0)
    slider.pack(fill="x")
    tools = ttk.Frame(left)
    tools.pack(fill="x")
    interval = tk.StringVar()
    ttk.Label(right,text="Observed interval",font=("TkDefaultFont",12,"bold")).pack(anchor="w")
    ttk.Label(right,textvariable=interval).pack(anchor="w",pady=(4,6))
    marks = ttk.Frame(right)
    marks.pack(fill="x")
    ttk.Label(right,text="Confirmed species   •   leave blank if uncertain").pack(anchor="w",pady=(10,2))
    species = ttk.Entry(right,width=38)
    species.pack(fill="x")
    ttk.Label(right,text="Behaviour   •   select or type your own").pack(anchor="w",pady=(7,2))
    behaviour = ttk.Combobox(right,values=BEHAVIOURS)
    behaviour.pack(fill="x")
    ttk.Label(right,text="Observer confidence").pack(anchor="w",pady=(7,2))
    confidence = ttk.Combobox(right,values=CONFIDENCE,state="readonly")
    confidence.pack(fill="x")
    ttk.Label(right,text="Notes").pack(anchor="w",pady=(7,2))
    notes = tk.Text(right,width=35,height=4,wrap="word",fg=ink)
    notes.pack(fill="both",expand=True)
    actions = ttk.Frame(right)
    actions.pack(fill="x",pady=(7,0))
    bottom = ttk.Frame(root,padding=(15,0,15,9))
    bottom.pack(fill="x")
    ttk.Label(bottom,text="Saved annotations   •   double-click to edit").pack(anchor="w")
    table = ttk.Treeview(bottom,columns=("segment","interval","species","behaviour","confidence"),
                         show="headings",height=4,selectmode="browse")
    for col,name,w in zip(table["columns"],("Sighting","Seconds","Species","Behaviour","Confidence"),
                          (72,170,210,210,100)):
        table.heading(col,text=name)
        table.column(col,width=w)
    scroll = ttk.Scrollbar(bottom,command=table.yview,orient="vertical")
    scroll.pack(side="right",fill="y")
    table.configure(yscrollcommand=scroll.set)
    table.pack(fill="x")
    status = tk.StringVar(value=f"Saved separately to {book.output.name}. A track ID can represent different birds.")
    ttk.Label(bottom,textvariable=status,wraplength=815).pack(anchor="w",pady=(6,0))
    seg, index, media, timer, still = groups[0], None, None, None, None
    samples = book.groups[seg]["samples"]
    start, end = 0, len(samples)-1
    original = None

    def stop():
        nonlocal timer
        if timer is not None:
            root.after_cancel(timer)
            timer = None
        play.configure(text="Play")

    def draw(_=None):
        canvas.delete("all")
        x,y = canvas.winfo_width()//2,canvas.winfo_height()//2
        if still:
            canvas.create_image(x,y,image=still)
        else:
            hint = ("Place capture.avi beside observations.csv." if book.camera else
                    "Open the original video for a frame preview.")
            canvas.create_text(x,y,text=hint+"\nYou can annotate from logged times alone.",
                               justify="center",fill="white",width=430)

    def seek(i):
        nonlocal media, still
        i = min(len(samples)-1,max(0,int(i)))
        position.set(i)
        sample = samples[i]
        frame = sample["frame"]
        line.set(f"Frame {frame}     •     {sample['t']:.3f} seconds     •     {i+1} of {len(samples)}")
        still = None
        if media:
            try:
                from PIL import ImageTk
                still = ImageTk.PhotoImage(media.read(seg,frame))
            except Exception as exc:
                stop()
                media.close()
                media = None
                status.set(f"Video unavailable. {exc}")
        draw()

    def move(to):
        stop()
        seek(to)

    def advance(i):
        nonlocal timer
        timer = None
        seek(i)
        if media and i+1 < len(samples):
            delay = round(1000*(samples[i+1]["t"]-samples[i]["t"]))
            timer = root.after(max(1,delay),advance,i+1)
        else:
            stop()

    def open_media(path=None):
        nonlocal media
        stop()
        if path is None:
            path = filedialog.askopenfilename(title="Open the original video",parent=root,
                                            filetypes=[("Video",tuple("*"+ext for ext in VIDEO_TYPES))])
        if path:
            try:
                candidate = Preview(book,path)
            except Exception as exc:
                status.set(f"No change to preview. {exc}")
                return
            if media:
                media.close()
            media = candidate
            move(position.get())
            if media:
                status.set("Raw camera frames by index. Camera file identity unverified." if book.camera else
                           "Original video fingerprint matched. The box marks this sighting.")

    def toggle_play():
        if timer is not None:
            stop()
        elif media is None:
            open_media()
        else:
            play.configure(text="Pause")
            advance(0 if position.get()==len(samples)-1 else position.get())

    def form():
        return Entry(seg,samples[start]["frame"],samples[end]["frame"],species.get().strip(),
                     behaviour.get().strip(),confidence.get(),notes.get("1.0","end-1c").strip())

    def suggest():
        stop()
        marked = form()
        result = science_dialog.choose(root,book,marked,media,Preview,executor)
        if result is None:
            return
        updated = draft(marked,result)
        behaviour.set(updated.behaviour)
        confidence.set(updated.confidence)
        notes.delete("1.0","end")
        notes.insert("1.0",updated.notes)
        status.set("Draft only. Check the interval, edit the behaviour, set confidence and save.")

    def discard():
        stop()
        return original == form() or messagebox.askyesno("Unsaved annotation","Discard your changes?",parent=root)

    def mark(which):
        nonlocal start,end
        stop()
        if which=="start":
            start=position.get()
        elif which=="end":
            end=position.get()
        elif which=="all":
            start,end=0,len(samples)-1
        interval.set(f"{samples[start]['t']:.3f} – {samples[end]['t']:.3f} s     •     "
                     f"frames {samples[start]['frame']} – {samples[end]['frame']}")

    def populate(number, row=None):
        nonlocal seg,samples,start,end,original,index
        seg,index=number,row
        menu.current(groups.index(seg))
        samples=book.groups[seg]["samples"]
        item=book.entries[row] if row is not None else Entry(seg,samples[0]["frame"],samples[-1]["frame"],"","")
        start,end=item.start-samples[0]["frame"],item.end-samples[0]["frame"]
        mark(None)
        slider.configure(to=len(samples)-1)
        species.delete(0,"end")
        species.insert(0,item.species)
        behaviour.set(item.behaviour)
        confidence.set(item.confidence)
        notes.delete("1.0","end")
        notes.insert("1.0",item.notes)
        save_button.configure(text="Update" if row is not None else "Save")
        delete_button.configure(state="normal" if row is not None else "disabled")
        original=form()
        move(start)

    def change(_):
        number=groups[menu.current()]
        if discard():
            populate(number)
        else:
            menu.current(groups.index(seg))

    def edit(_):
        if table.selection() and discard():
            i=int(table.selection()[0])
            populate(book.entries[i].segment,i)

    def refresh():
        for key in table.get_children():
            table.delete(key)
        for i,e in enumerate(book.entries):
            row=book._row(e)
            table.insert("","end",iid=str(i),values=(e.segment,f"{float(row[8]):.3f} – {float(row[9]):.3f}",
                                                     e.species,e.behaviour,e.confidence))
        behaviour.configure(values=list(dict.fromkeys((*BEHAVIOURS,*(e.behaviour for e in book.entries)))))

    def save(remove=False):
        stop()
        if remove and not messagebox.askyesno("Delete entry","Remove this annotation from the journal?",parent=root):
            return
        try:
            book.save(None if remove else form(),index)
        except Exception as exc:
            messagebox.showerror("Could not save annotation",str(exc),parent=root)
            return
        refresh()
        loaded=None if remove else index if index is not None else len(book.entries)-1
        populate(seg,loaded)
        if loaded is not None:
            table.selection_set(str(loaded))
            table.see(str(loaded))
        status.set(f"{len(book.entries)} annotations in {book.output.name}. Select New to add another interval.")

    def close():
        if discard():
            if media:
                media.close()
            root.destroy()

    play=ttk.Button(tools,text="Play",command=toggle_play)
    play.pack(side="left")
    ttk.Button(tools,text="Previous frame",command=lambda:move(position.get()-1)).pack(side="left",padx=3)
    ttk.Button(tools,text="Next frame",command=lambda:move(position.get()+1)).pack(side="left")
    ttk.Button(tools,text="Suggest…",command=suggest).pack(side="left",padx=3)
    ttk.Button(tools,text="Open video…",command=open_media).pack(side="right")
    for title,key in (("Set start","start"),("Set end","end"),("Full sighting","all")):
        ttk.Button(marks,text=title,command=lambda k=key:mark(k)).pack(side="left",padx=2)
    save_button=ttk.Button(actions,text="Save",style="Save.TButton",command=save)
    save_button.pack(side="left")
    ttk.Button(actions,text="New",command=lambda:discard() and populate(seg)).pack(side="left",padx=6)
    delete_button=ttk.Button(actions,text="Delete",command=lambda:save(True))
    delete_button.pack(side="right")
    canvas.bind("<Configure>",draw)
    menu.bind("<<ComboboxSelected>>",change)
    table.bind("<Double-1>",edit)
    table.bind("<Return>",edit)
    slider.configure(command=lambda raw:move(int(float(raw))))
    root.protocol("WM_DELETE_WINDOW",close)
    refresh()
    populate(seg)
    root.deiconify()
    if book.camera and book.path.with_name("capture.avi").is_file():
        open_media(book.path.with_name("capture.avi"))
    executor=ThreadPoolExecutor(max_workers=1)
    try:
        root.mainloop()
    finally:
        executor.shutdown(wait=False,cancel_futures=True)


if __name__=="__main__":
    main(sys.argv[1] if len(sys.argv)>1 else None)
