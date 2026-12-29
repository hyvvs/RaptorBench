"""Local metadata for explicitly added YOLO models. Listing never imports YOLO."""
from __future__ import annotations

from dataclasses import dataclass, replace
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import sys
import tempfile
import unicodedata

_config_dir = None


def load_models(detector, classifier=None):
    """Only call after operator selection. A .pt checkpoint can execute code."""
    global _config_dir
    if not detector:
        raise ValueError("Choose a bird model first.")
    paths = [Path(p).expanduser().resolve() for p in (detector, classifier) if p]
    for path in paths:
        if path.suffix != ".pt" or not path.is_file():
            raise ValueError(f"Choose an existing, trusted local .pt file for {path.name}.")
    if _config_dir is None:
        if "ultralytics" in sys.modules:
            raise ValueError("Restart the app so offline settings can take effect.")
        _config_dir = tempfile.TemporaryDirectory(prefix="raptor-config-")
    os.environ.update(YOLO_CONFIG_DIR=_config_dir.name, YOLO_OFFLINE="true",
                      YOLO_AUTOINSTALL="false", YOLO_VERBOSE="false")
    from ultralytics import YOLO, settings
    settings.update({"sync": False})
    return YOLO(str(paths[0])), YOLO(str(paths[1])) if len(paths) == 2 else None


def file_digest(path):
    value = sha256()
    with Path(path).open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            value.update(chunk)
    return value.hexdigest()


def _clean_label(value):
    if (not isinstance(value, str) or not value.strip() or len(value) > 256 or
            any(unicodedata.category(c) in ("Cc", "Cs") for c in value)):
        raise ValueError("This model has an unreadable label. Check its class names.")
    return value


def _validate_task(task):
    if task == "classify":
        raise ValueError("This model identifies cropped images. Choose a detection or segmentation "
                         "model here and use this file in the optional classifier field.")
    if task not in ("detect", "segment"):
        raise ValueError("Choose a YOLO detection or instance segmentation model (.pt).")


def label_map(model):
    """Keep the original numeric IDs even for sparse or reordered name maps."""
    _validate_task(getattr(model, "task", None))
    return _labels(getattr(model, "names", None))


def _labels(names):
    if not names or not isinstance(names, (list, tuple, dict)):
        raise ValueError("The model has no readable class names. Check the original training labels.")
    pairs = names.items() if isinstance(names, dict) else enumerate(names)
    result = {}
    for key, name in pairs:
        if isinstance(key, str) and key.isdecimal():
            key = int(key)
        if type(key) is not int or key < 0 or key in result:
            raise ValueError("Invalid or repeated class number in the model label list.")
        result[key] = _clean_label(name)
    return result


def _validate_source(path, digest, task):
    _validate_task(task)
    if (not isinstance(path, Path) or not path.is_absolute() or path.suffix != ".pt" or
            not isinstance(digest, str) or not re.fullmatch(r"[a-f0-9]{64}", digest)):
        raise ValueError("Invalid saved model details. Add the trusted .pt file again.")


@dataclass(frozen=True)
class Selection:
    path: Path
    digest: str
    task: str
    class_id: int
    label: str

    def __post_init__(self):
        _validate_source(self.path, self.digest, self.task)
        _clean_label(self.label)
        if type(self.class_id) is not int or self.class_id < 0:
            raise ValueError("Choose a valid model label.")

    def to_dict(self):
        return dict(path=str(self.path), digest=self.digest, task=self.task,
                    class_id=self.class_id, label=self.label)

    @classmethod
    def from_dict(cls, data):
        if (not isinstance(data, dict) or set(data) != {"path","digest","task","class_id","label"}
                or not isinstance(data["path"], str)):
            raise ValueError("Invalid model selection in camera setup.")
        return cls(Path(data["path"]), data["digest"], data["task"], data["class_id"], data["label"])


def verify_file(selection):
    try:
        actual = file_digest(selection.path)
    except OSError as exc:
        raise ValueError(f"Cannot open {selection.path.name}. Use Add model to select it again.") from exc
    if actual != selection.digest:
        raise ValueError(f"{selection.path.name} has changed. Check its source and add the model again.")


def resolve_label(model, selection):
    if (getattr(model, "task", None) != selection.task or
            label_map(model).get(selection.class_id) != selection.label):
        raise ValueError("Model labels or type changed. Add the model again before tracking.")
    return selection.class_id


@dataclass(frozen=True)
class Model:
    path: Path
    digest: str
    task: str
    labels: dict[int, str]
    birds: tuple[int, ...] = ()
    nickname: str = ""

    @property
    def title(self):
        return self.nickname or self.path.name

    def approved(self, ids):
        """Store visible class IDs. This does not verify a sighting."""
        ids = tuple(ids)
        available = self.labels
        if (not ids or any(type(i) is not int or i not in available for i in ids)
                or len(set(ids)) != len(ids)):
            raise ValueError("Choose at least one label from the model.")
        return replace(self, birds=tuple(sorted(ids, key=lambda i: (available[i].casefold(), i))))

    def select(self, index):
        if type(index) is not int or index not in self.birds:
            raise ValueError("Choose a bird listed for this model.")
        return Selection(self.path, self.digest, self.task, index, self.labels[index])


def inspect_model(path):
    path = Path(path).expanduser().resolve()
    if not path.is_file() or path.suffix != ".pt":
        raise ValueError("Choose a trusted, local .pt file.")
    before = file_digest(path)
    model, _ = load_models(path)
    labels = label_map(model)
    entry = Model(path, before, model.task, labels)
    verify_file(entry)
    # The detector defines the vocabulary. A biologist can narrow the menu later.
    return entry.approved(labels)


class Catalog:
    """One replaceable JSON file per path. The original weights stay in place."""
    def __init__(self, folder=None):
        self.folder = Path(folder) if folder else Path.home() / ".raptor_bench" / "models"

    def _file(self, path):
        name = sha256(os.fsencode(os.path.normcase(str(path)))).hexdigest()
        return self.folder / (name + ".json")

    def save(self, entry):
        _validate_source(entry.path, entry.digest, entry.task)
        entry = entry.approved(entry.birds)
        data = dict(path=str(entry.path), digest=entry.digest, task=entry.task,
                    labels=entry.labels, birds=entry.birds, nickname=_clean_label(entry.title))
        self.folder.mkdir(parents=True, exist_ok=True, mode=0o700)
        tmp = tempfile.NamedTemporaryFile(dir=self.folder, mode="w", encoding="utf-8",
                                          delete=False)
        path = Path(tmp.name)
        try:
            with tmp:
                json.dump(data, tmp, ensure_ascii=False)
            path.replace(self._file(entry.path))
        finally:
            path.unlink(missing_ok=True)

    def remove(self, entry):
        self._file(entry.path).unlink(missing_ok=True)

    def entries(self):
        result = []
        for path in self.folder.glob("*.json"):
            try:
                if path.stat().st_size > 8_000_000:
                    continue
                entry = Model(**json.loads(path.read_text(encoding="utf-8")))
                _validate_source(Path(entry.path), entry.digest, entry.task)
                entry = replace(entry, path=Path(entry.path), labels=_labels(entry.labels),
                                nickname=_clean_label(entry.nickname))
                if self._file(entry.path) == path:
                    result.append(entry.approved(entry.birds))
            except (OSError, ValueError, TypeError, RecursionError):
                continue  # A damaged entry must not hide the rest of the catalog.
        return sorted(result, key=lambda e: (e.title.casefold(), str(e.path)))
