"""Offline summaries for a single saved behaviour journal.

python study_report.py
python study_report.py observations.behaviour.csv [--output NEW_FOLDER]
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from datetime import datetime, timezone
from html import escape
import json
import math
from pathlib import Path
import sys
import tempfile
import webbrowser

if __package__:
    from . import behaviour
else:
    import behaviour

COLUMNS = ("level", "segment", "track_id", "id_status", "species", "behaviour",
           "reviewed_s", "sightings", "annotations", "segment_start_s", "segment_end_s",
           "reported_species_json", "detection_log_sha256", "journal_sha256")
NAMES = {"observations.behaviour.csv": "observations.csv", "birds.behaviour.csv": "birds.csv"}
STATUS = {"unreviewed": "No annotations", "unidentified": "No species entered",
          "incomplete": "Incomplete ID", "conflict": "Conflicting IDs"}


def _merged(intervals):
    """Union of timestamp spans. A point observation contributes zero seconds."""
    end = -1.
    for a, b in sorted(intervals):
        if b > end:
            yield b - max(end, a)
            end = b


def _load(path):
    if path.name.lower() not in NAMES or path.is_symlink() or not path.is_file():
        raise ValueError("Choose observations.behaviour.csv or birds.behaviour.csv saved by the journal.")
    source = path.with_name(NAMES[path.name.lower()])
    if not source.is_file() or source.is_symlink() or source.with_suffix(".behaviour.csv") != path:
        raise ValueError("Keep the original observations.csv or birds.csv beside its saved journal.")
    hashes = tuple(behaviour.file_digest(p) for p in (source, path))
    try:
        # Journal checks the log hash, detector, track ID, frame endpoints and times for every row.
        book = behaviour.Journal(source)
    except ValueError as exc:
        # read_tracks validates the complete CSV before raising this for a zero-track recording.
        if not str(exc).startswith("No uninterrupted track was found"):
            raise
        with path.open(encoding="utf-8-sig", newline="") as stream:
            if list(csv.reader(stream, strict=True)) != [list(behaviour.COLUMNS)]:
                raise ValueError("The source has no tracks to match these annotations.") from exc
        book = None
    if tuple(behaviour.file_digest(p) for p in (source, path)) != hashes:
        raise ValueError("The files changed during review. Finish saving and try again.")
    return book, hashes


def summarize(book):
    """Build independent rollups. A classification belongs to one sighting segment."""
    groups = book.groups if book else {}
    entries = defaultdict(list)
    species, actions = {}, {}
    for entry in book.entries if book else []:
        name, action = entry.species.strip(), entry.behaviour.strip()
        species.setdefault(name.casefold(), name)
        actions.setdefault(action.casefold(), action)
        entries[entry.segment].append(entry)
    spans = defaultdict(lambda: defaultdict(list))
    counts = defaultdict(int)
    metadata = {}
    all_spans = []
    overall = ("overall", "", "", "", "")
    spans[overall]
    for seg, group in sorted(groups.items()):
        samples = group["samples"]
        first = samples[0]["frame"]
        names = {e.species.strip().casefold() for e in entries[seg]}
        nonblank = sorted(species[k] for k in names if k)
        if not entries[seg]:
            status = "unreviewed"
        elif not nonblank:
            status = "unidentified"
        elif len(nonblank) > 1:
            status = "conflict"
        elif "" in names:
            status = "incomplete"
        else:
            status = "reported"
        label = nonblank[0] if status == "reported" else ""
        metadata[seg] = dict(track_id=group["track"], segment_start_s=samples[0]["t"],
                             segment_end_s=samples[-1]["t"],
                             reported_species_json=json.dumps(nonblank, ensure_ascii=False))
        segment_key = ("segment", seg, status, label, "")
        spans[segment_key]
        for e in entries[seg]:
            action = actions[e.behaviour.strip().casefold()]
            interval = (samples[e.start-first]["t"], samples[e.end-first]["t"])
            all_spans.append(interval)
            for key in (overall, segment_key,
                        ("behaviour", "", "", "", action),
                        ("species", "", status, label, ""),
                        ("species_behaviour", "", status, label, action),
                        ("segment_behaviour", seg, status, label, action)):
                spans[key][seg].append(interval)
                counts[key] += 1
    rows = []
    for key in sorted(spans):
        level, seg, status, name, action = key
        per_segment = spans[key]
        reviewed = math.fsum(d for intervals in per_segment.values() for d in _merged(intervals))
        rows.append(dict(level=level, segment=seg, id_status=status, species=name,
                         behaviour=action, reviewed_s=round(reviewed, 9), sightings=len(per_segment),
                         annotations=counts[key], **metadata.get(seg, {})))
    total = next(r for r in rows if r["level"] == "overall")
    rows.append(dict(total, level="footage", reviewed_s=round(math.fsum(_merged(all_spans)), 9)))
    return rows


STYLE = """
*{box-sizing:border-box}body{margin:0 auto;background:#f4f7f5;color:#183a3e;
font:16px/1.5 system-ui,sans-serif;max-width:970px;padding:4vw}header{border-top:5px solid #08786d}
h1,h2,p{margin:.5em 0}h1{font-size:2rem;line-height:1.15}h2{font-size:1.2rem;margin-top:1.5em}
header b,small{font-size:.77rem;letter-spacing:.08em;text-transform:uppercase;color:#09635e}
section{display:grid;grid-template-columns:repeat(auto-fit,minmax(148px,1fr));gap:10px;margin:1.5em 0}
article,table{background:white;border:1px solid #d5e0dc;border-radius:6px}
article{padding:14px}article b{display:block;font-size:1.55rem;font-weight:600}
div{overflow:auto}table{border-collapse:collapse;width:100%;font-size:.9rem}
td,th{padding:.5rem .7rem;border-bottom:1px solid #d5e0dc;text-align:left;overflow-wrap:anywhere}
th{background:#e2eeea}td:last-child,th:last-child{text-align:right;font-variant-numeric:tabular-nums}
.warn{color:#7a3209;background:#fff0d9}.notice{padding:12px;border-left:3px solid #b8561a}
aside,footer{font-size:.87rem;color:#395757;overflow-wrap:anywhere}code{font-size:.82rem}
meter{width:100%;height:1.1rem}footer{margin-top:1.5rem;border-top:1px solid #9db8af}
@page{margin:16mm}@media print{body{padding:0;background:white;font-size:10pt}table{font-size:9pt}
div{overflow:visible}h2,header{break-after:avoid}article,tr{break-inside:avoid}section{gap:4px}
td,th{padding:.3rem}.warn{font-weight:bold}meter{display:none}}
"""


def _seconds(value):
    return f"{value:.3f}".rstrip("0").rstrip(".") if not 0 < value < .001 else "<0.001"


def _table(headers, body, share_of=None):
    if share_of:
        headers = [*headers[:-1], "Share of reviewed time", headers[-1]]
    head = "".join(f"<th scope=col>{escape(title)}</th>" for title in headers)
    lines = []
    for warning, fields in body:
        cells = [f"<td>{escape(str(value))}</td>" for value in fields[:-1]]
        if share_of:
            p = 100 * fields[-1] / share_of
            cells.append(f'<td><meter aria-label="Share" max="100" value="{p:.6f}"></meter> {p:.1f}%</td>')
        cells.append(f"<td>{escape(_seconds(fields[-1]))}</td>")
        lines.append(("<tr class=warn>" if warning else "<tr>") + "".join(cells) + "</tr>")
    if not lines:
        return "<p>No data in this section.</p>"
    return f"<div><table><thead><tr>{head}</tr></thead><tbody>{''.join(lines)}</tbody></table></div>"


def render(rows, path, label, hashes):
    levels = defaultdict(list)
    for row in rows:
        levels[row["level"]].append(row)
    total, footage = levels["overall"][0], levels["footage"][0]
    segments = levels["segment"]
    problems = {"conflict", "incomplete"}
    flagged = [str(r["segment"]) for r in segments if r["id_status"] in problems]
    metrics = (("Reviewed sightings", f"{total['sightings']} / {len(segments)}"),
               ("Annotations", total["annotations"]), ("Sighting seconds", _seconds(total["reviewed_s"])),
               ("Footage seconds", _seconds(footage["reviewed_s"])))
    content = [f"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Behaviour study | Raptor Bench</title><style>{STYLE}</style><body>
<header><p><b>Raptor Bench &nbsp; / &nbsp; Behaviour study</b></p><h1>Review of annotated sightings</h1>
<p>{escape(path.name)} &nbsp; · &nbsp; Detector label &nbsp; <strong>{escape(label)}</strong></p></header>
<section>"""]
    for title, value in metrics:
        content.append(f"<article><small>{title}</small><b>{escape(str(value))}</b></article>")
    content.append("</section>")
    if not total["annotations"]:
        content.append('<p class="notice">No saved annotations. A header alone cannot verify the journal against a recording.</p>')
    if flagged:
        content.append('<p class="notice warn"><strong>Check the species IDs in segments ' +
                       ", ".join(flagged) + ".</strong> Entries disagree or some names are missing. "
                       "Their times appear in separate groups until you review the journal.</p>")
    last_end, repeated = {}, set()
    for row in sorted(segments, key=lambda x:x["segment_start_s"]):
        track = row["track_id"]
        if row["segment_start_s"] <= last_end.get(track, -1):
            repeated.add(track)
        last_end[track] = max(last_end.get(track, -1), row["segment_end_s"])
    if repeated:
        content.append('<p class="notice warn"><strong>Overlapping segments use the same track ID.</strong> '
                       'Review track IDs ' + ", ".join(map(str, sorted(repeated))) +
                       '. The summary counts each segment separately.</p>')
    content.append("""<p>Each sighting is a continuous image track. A bird can appear in several tracks.
These counts cannot establish individual identity or population size.</p>
<aside>Sighting seconds count reviewed time once per segment. Simultaneous tracks can increase that total.
Footage seconds count the same instant once across all segments. Times run between the first and last
annotated frame timestamps. Single-frame annotations add zero seconds.</aside>""")
    for level, title in (("behaviour","Time by behaviour"), ("species","Time by reported species"),
                         ("species_behaviour","Behaviours within species groups")):
        content.append(f"<h2>{title}</h2>")
        labels = (["Species group"] if level != "behaviour" else []) + (["Behaviour"] if level != "species" else [])
        details = []
        for r in sorted(levels[level], key=lambda x:(x["species"], x["id_status"], -x["reviewed_s"], x["behaviour"])):
            fields = [] if level == "behaviour" else [r["species"] or STATUS[r["id_status"]]]
            if level != "species":
                fields.append(r["behaviour"])
            details.append((r["id_status"] in problems, fields+[r["sightings"], r["annotations"], r["reviewed_s"]]))
        content.append(_table(labels+["Sightings","Entries","Seconds"], details,
                              total["reviewed_s"] if level in ("behaviour","species") else None))
        if level == "behaviour":
            content.append("<aside>Overlapping intervals for the same behaviour count once per segment. "
                           "Concurrent behaviours count in each row, so shares may add to more than 100%. "
                           "Shares use reviewed sighting seconds as the denominator.</aside>")
        if level == "species":
            content.append("<aside>Only segments with the same species entered on every annotation count toward a named species. "
                           "Labels ignore case and surrounding spaces. All observer confidence levels are included.</aside>")
    content.append("<h2>Sighting segments</h2>")
    actions = defaultdict(list)
    for r in levels["segment_behaviour"]:
        actions[r["segment"]].append(f"{r['behaviour']} ({_seconds(r['reviewed_s'])} s)")
    details = []
    for r in segments:
        status = r["id_status"]
        names = ", ".join(json.loads(r["reported_species_json"]))
        species = names if status == "reported" else STATUS[status] + (f" · {names}" if names else "")
        window = f"{_seconds(r['segment_start_s'])} – {_seconds(r['segment_end_s'])}"
        details.append((status in problems, [r["segment"],r["track_id"],window,species,
                        ", ".join(actions[r["segment"]]) or "—",r["reviewed_s"]]))
    content.append(_table(["Segment","Track ID","Track span (s)","Species","Behaviours","Reviewed (s)"], details))
    content.append(f"""<footer><p>Generated {datetime.now(timezone.utc):%Y-%m-%d %H:%M UTC}.
The CSV contains separate summaries. Filter by one level before analysis.</p>
<p>Detection log SHA-256 &nbsp; <code>{hashes[0]}</code><br>
Journal SHA-256 &nbsp; <code>{hashes[1]}</code></p></footer></body></html>""")
    return "".join(content)


def export(journal, output=None):
    """Create an exclusive folder and return the report path."""
    path = Path(journal).expanduser().absolute()
    book, hashes = _load(path)
    rows = summarize(book)
    html = render(rows, path, book.label if book else "No tracked label", hashes)
    if output is None:
        folder = Path(tempfile.mkdtemp(prefix="study_", dir=path.parent))
    else:
        folder = Path(output).expanduser().absolute()
        folder.mkdir(exist_ok=False)
    page = folder / "Study_report.html"
    with (folder / "study_summary.csv").open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS)
        writer.writeheader()
        for row in rows:
            safe = {k: behaviour._safe(v) if isinstance(v, str) else v for k,v in row.items()}
            writer.writerow(dict(safe, detection_log_sha256=hashes[0], journal_sha256=hashes[1]))
    with page.open("x", encoding="utf-8") as stream:
        stream.write(html)
    return page


def main(argv=None):
    parser = argparse.ArgumentParser(description="Export a saved behaviour journal to printable HTML and CSV.")
    parser.add_argument("journal", nargs="?", help="observations.behaviour.csv or birds.behaviour.csv")
    parser.add_argument("--output", help="New folder to create beside an existing parent directory")
    args = parser.parse_args(argv)
    if args.journal:
        try:
            print(export(args.journal, args.output))
            return 0
        except (ValueError, OSError, csv.Error) as exc:
            print(f"Could not export the study. {exc}", file=sys.stderr)
            return 1
    import tkinter as tk
    from tkinter import filedialog, messagebox
    root = tk.Tk()
    root.withdraw()
    try:
        name = filedialog.askopenfilename(parent=root, title="Open a saved behaviour journal",
                                         filetypes=[("Behaviour journal", "*.behaviour.csv")])
        if not name:
            return 0
        page = export(name, args.output)
        try:
            webbrowser.open(page.as_uri())
        except (webbrowser.Error, OSError):
            pass
        messagebox.showinfo("Study summary saved", f"Open Study_report.html to read or print it. "
                            f"The CSV is in the same folder.\n\n{page.parent}", parent=root)
        return 0
    except Exception as exc:
        messagebox.showerror("Could not export the study", str(exc), parent=root)
        return 1
    finally:
        root.destroy()


if __name__ == "__main__":
    raise SystemExit(main())
