"""Train or evaluate bird detections or crop behaviour labels on local data.

CLI only. Each run uses a private working copy. Original labels and media stay
unchanged even when the training framework builds caches or repairs JPEGs.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import shutil
import tempfile

if __package__:
    from .model_catalog import file_digest
else:
    from model_catalog import file_digest


def _files(folder):
    if not folder.is_dir() or folder.is_symlink():
        raise ValueError(f"Missing local dataset folder {folder}.")
    for path in sorted(folder.iterdir()):
        if path.name.startswith("."):
            continue
        if path.is_symlink() or not path.is_file() or path.suffix.lower() not in (".jpg", ".jpeg", ".png"):
            raise ValueError(f"Expected local JPG or PNG images in {folder}. Check {path.name}.")
        yield path


def _boxes(label, n):
    if not label.is_file() or label.is_symlink():
        raise ValueError(f"Missing label file {label}. Use an empty file for a confirmed negative.")
    for i, line in enumerate(label.read_text(encoding="utf-8-sig").splitlines(), 1):
        if not line.strip():
            continue
        fields = line.split()
        try:
            cid = int(fields[0])
            x, y, w, h = map(float, fields[1:])
            if (not 0 <= cid < n or w <= 0 or h <= 0
                    or not 0 <= x-w/2 <= x+w/2 <= 1 or not 0 <= y-h/2 <= y+h/2 <= 1):
                raise ValueError
        except ValueError as exc:
            raise ValueError(f"Invalid YOLO box in {label.name}, line {i}.") from exc
        yield cid


def prepare(source, target, task):
    """Build a clean train/validation tree without executing source YAML."""
    from PIL import Image
    if task == "detect":
        names = [s.strip() for s in (source/"classes.txt").read_text(encoding="utf-8-sig").splitlines()]
    elif task == "classify":
        names = sorted(p.name for p in (source/"train").iterdir() if p.is_dir() and not p.name.startswith("."))
        if any(set(names) != {p.name for p in (source/split).iterdir() if not p.name.startswith(".")}
               for split in ("train", "val")):
            raise ValueError("Use identical behaviour class folders under train and val.")
    else:
        raise ValueError("Choose detect or classify.")
    if (len(names) < (2 if task == "classify" else 1)
            or len(set(s.casefold() for s in names)) != len(names)
            or any(not s.strip() or len(s)>256 or not s.isprintable() for s in names)):
        raise ValueError("Use distinct non-empty class names. Behaviour models need at least two classes.")
    target.mkdir()
    seen, counts = set(), {}
    for split in ("train", "val"):
        totals = Counter()
        images = 0
        paths = [(None, Path("images",split))] if task=="detect" else [
            (cid, Path(split,name)) for cid,name in enumerate(names)]
        for cid, sub in paths:
            (target/sub).mkdir(parents=True)
            stems = set()
            for photo in _files(source/sub):
                token = file_digest(photo)
                if token in seen or photo.stem.casefold() in stems:
                    raise ValueError(f"Duplicate image or ambiguous filename in {split}. Check {photo.name}.")
                seen.add(token)
                stems.add(photo.stem.casefold())
                with Image.open(photo) as image:
                    if image.format not in ("JPEG","PNG") or min(image.size)<12:
                        raise ValueError(f"Unreadable or very small image {photo.name}.")
                    image.verify()
                shutil.copyfile(photo, target/sub/photo.name)
                images += 1
                if cid is None:
                    rel = Path("labels",split,photo.stem+".txt")
                    totals.update(_boxes(source/rel,len(names)))
                    (target/rel.parent).mkdir(parents=True,exist_ok=True)
                    (target/rel).write_text((source/rel).read_text(encoding="utf-8-sig"),encoding="utf-8")
                else:
                    totals[cid] += 1
        missing = [name for i,name in enumerate(names) if not totals[i]]
        if missing:
            raise ValueError(f"Missing {split} examples for {', '.join(missing)}.")
        counts[split] = dict(images=images, per_class={name:totals[i] for i,name in enumerate(names)})
    config = target
    if task=="detect":
        config = target/"birds.yaml"
        config.write_text(json.dumps(dict(path=str(target.resolve()),train="images/train",
                                          val="images/val",names=names)),encoding="utf-8")
    return config, names, counts


def run(task, source, output, *, epochs=0, weights=None, device="cpu", size=640, batch=4):
    """Use the bundled YOLO11 nano architecture or evaluate a trusted local checkpoint."""
    source = Path(source).expanduser().resolve(strict=True)
    output = Path(output).expanduser().resolve()
    if output.is_relative_to(source):
        raise ValueError("Keep the new output folder outside the dataset.")
    if epochs<0 or batch<2 or size<64 or size%32:
        raise ValueError("Check epochs, batch size (at least 2) and image size (a multiple of 32, at least 64).")
    if weights:
        weights = Path(weights).expanduser().resolve(strict=True)
        if weights.suffix!=".pt" or not weights.is_file():
            raise ValueError("Choose a trusted local .pt file.")
    elif epochs == 0:
        raise ValueError("Specify training epochs or a trusted detector or classifier for validation.")
    output.mkdir()
    with tempfile.TemporaryDirectory(dir=output) as temp:
        data, names, counts = prepare(source, Path(temp)/"dataset", task)
        # This runs in its own CLI process, independent of flight and recording.
        os.environ.update(YOLO_CONFIG_DIR=temp, YOLO_OFFLINE="true", YOLO_AUTOINSTALL="false")
        from ultralytics import YOLO, settings
        settings.update({"sync":False})
        model = YOLO(str(weights) if weights else ("yolo11n.yaml" if task=="detect" else "yolo11n-cls.yaml"))
        if model.task != task:
            raise ValueError("Model type does not match the dataset.")
        opts = dict(data=str(data), device=device, imgsz=size, batch=batch, workers=0,
                    project=str(output), plots=False, verbose=False)
        if epochs:
            model.train(**opts, epochs=epochs, name="fit", pretrained=bool(weights), amp=False, seed=0)
            weights = output/"fit"/"weights"/"best.pt"
            model = YOLO(str(weights))
        if dict(enumerate(names)) != model.names:
            raise ValueError("Dataset labels or class order differ from the model. Validation cancelled.")
        result = model.val(**opts, name="evaluation", split="val")
        metrics = {k:float(v) for k,v in result.results_dict.items()}
        if not metrics or not all(math.isfinite(x) for x in metrics.values()):
            raise ValueError("Missing or non-finite validation metrics.")
        report = dict(task=task, names=names, counts=counts, epochs=epochs,
                      checkpoint_sha256=file_digest(weights), validation=metrics)
        report_path = output/"validation.json"
        report_path.write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf-8")
        return report_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("detect","classify"))
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path, help="New folder outside the dataset")
    parser.add_argument("--epochs", type=int, default=0, help="0 evaluates existing trusted weights")
    parser.add_argument("--trust-weights", type=Path, help="Local .pt file. Only load trusted files, they can run code.")
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--size", type=int, default=640)
    parser.add_argument("--batch", type=int, default=4)
    args = parser.parse_args()
    try:
        print(run(args.task,args.dataset,args.output,epochs=args.epochs,weights=args.trust_weights,
                  device=args.device,size=args.size,batch=args.batch))
    except (OSError,ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
