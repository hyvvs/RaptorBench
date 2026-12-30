"""Private, local station templates. Opening one reads data only.

Neither the flight mode nor a trust decision is part of the file. The
operator still chooses automatic flight and approves the current site.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import re

if __package__:
    from . import bird_stream, local_guidance, model_catalog
else:
    import bird_stream, local_guidance, model_catalog

FORMAT = "RaptorBench/station-v1"
FIELD_FORMAT = "RaptorBench/station-v2"
FILES = ("camera", "fence", "bridge")
FIELDS = (*FILES, "output", "port", "sysid", "topic", "frame", "lidar_id", "desired", "minimum")
_TOP = {"format","settings","files","bird","limits","runway"}
_MAX = 65536


@dataclass(frozen=True)
class Preset:
    settings: dict
    files: dict
    bird: model_catalog.Selection
    limits: local_guidance.Limits
    runway: object | None
    camera: object
    field: object | None = None


def fingerprint(path):
    path = Path(path)
    if not path.is_file():
        raise ValueError(f"Choose an existing file for {path.name}.")
    return model_catalog.file_digest(path)


def verify(settings, camera, reviewed):
    paths = {k:settings[k] for k in FILES} | {"calibration":camera.calibration}
    if set(paths) != set(reviewed):
        raise ValueError("Select the camera, plan and installed bridge again.")
    for key,path in paths.items():
        if fingerprint(path) != reviewed[key]:
            raise ValueError(f"The {key} file changed. Choose it again and review the setup.")


def _unique(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("The station template contains duplicate settings.")
    return result


def _numbers(data, fields):
    if (not isinstance(data,dict) or set(data)!={k for k,_ in fields}
            or any(type(v) not in (int,float) or not math.isfinite(v) for v in data.values())):
        raise ValueError("Use a complete set of numeric limits.")


def field_site(data):
    """Keep the original numeric station fields and one optional typed choice."""
    if __package__:
        from . import field_plan
    else:
        import field_plan
    if not isinstance(data,dict):
        raise ValueError("Choose a hand-launch station with site measurements.")
    numbers = data.copy()
    terrain = numbers.pop("terrain_glide",False)
    if type(terrain) is not bool:
        raise ValueError("Invalid terrain-relative glide selection.")
    _numbers(numbers,field_plan.FIELDS)
    return field_plan.Site(**numbers,terrain_glide=terrain)


def _decode(data):
    if not isinstance(data,dict):
        raise ValueError("Choose a Raptor Bench station template.")
    # Keep v1 runway and pilot files compatible. A v2 hand-launch template
    # carries exactly one field site and cannot mix in runway settings.
    hand = data.get("format")==FIELD_FORMAT
    keys = (_TOP-{"runway"}) | {"field"} if hand else _TOP
    if set(data)!=keys or (not hand and data["format"]!=FORMAT):
        raise ValueError("Choose a Raptor Bench station template.")
    v = data["settings"]
    if (not isinstance(v,dict) or set(v)!=set(FIELDS) or
            any(not isinstance(s,str) or not s.strip() or len(s)>4096 or
                not s.isprintable() or "://" in s for s in v.values())):
        raise ValueError("Station settings must be local equipment and file names.")
    if (any(not Path(v[k]).is_absolute() for k in (*FILES,"output"))
            or not re.fullmatch(r"/dev/[^\s]+|COM[1-9][0-9]*",v["port"])
            or not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+",v["topic"])
            or not re.fullmatch(r"[A-Za-z0-9_./-]+",v["frame"])):
        raise ValueError("Check local file paths, serial device and Livox names.")
    for key,low,high in (("sysid",1,245),("lidar_id",0,255)):
        if not re.fullmatch(r"[0-9]{1,3}",v[key]) or not low<=int(v[key])<=high:
            raise ValueError("Check the PX4 and Livox device IDs.")
    distances = [float(v[k]) for k in ("minimum","desired")]
    if not 0 < distances[0] < distances[1] < math.inf:
        raise ValueError("Check the minimum and desired distances.")
    files = data["files"]
    if (not isinstance(files,dict) or set(files)!={*FILES,"calibration"} or
            any(not isinstance(h,str) or not re.fullmatch("[0-9a-f]{64}",h) for h in files.values())):
        raise ValueError("Missing or invalid station file fingerprints.")
    bird = model_catalog.Selection.from_dict(data["bird"])
    _numbers(data["limits"],local_guidance.FIELDS)
    limits = local_guidance.Limits(**data["limits"])
    runway = field = None
    if hand:
        field = field_site(data["field"])
        field.check(limits)
    elif data["runway"] is not None:
        if __package__:
            from . import runway_plan
        else:
            import runway_plan
        _numbers(data["runway"],runway_plan.FIELDS)
        runway = runway_plan.Site(**data["runway"])
        runway.check(limits)
    camera = bird_stream.load(v["camera"])
    verify(v,camera,files)
    return Preset(v,files,bird,limits,runway,camera,field)


def save(path, values, files, selection, limits, runway=None, *, field=None):
    """Write a new owner-only file containing just the allowed station settings."""
    settings = {k:str(values[k]).strip() for k in FIELDS}
    for key in ("minimum","desired"):
        settings[key] = str(float(settings[key].replace(",",".")))
    if field is not None and runway is not None:
        raise ValueError("Save hand launch and runway plans in separate station files.")
    data = dict(settings=settings,files=dict(files),bird=selection.to_dict(),limits=asdict(limits))
    if field is not None:
        data.update(format=FIELD_FORMAT,field=asdict(field))
        # A default site remains readable by earlier station-v2 clients.
        if data["field"].get("terrain_glide") is False:
            del data["field"]["terrain_glide"]
    else:
        data.update(format=FORMAT,runway=asdict(runway) if runway is not None else None)
    _decode(data)
    encoded = json.dumps(data,allow_nan=False,indent=2).encode("utf-8")
    if len(encoded)>_MAX:
        raise ValueError("Station file is too large.")
    with open(path,"xb",opener=lambda p,f: os.open(p,f,0o600)) as stream:
        stream.write(encoded)


def load(path):
    with Path(path).open("rb") as stream:
        data = stream.read(_MAX+1)
    if len(data)>_MAX:
        raise ValueError("Choose a small station template.")
    return _decode(json.loads(data,object_pairs_hook=_unique))
