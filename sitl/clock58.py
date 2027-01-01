"""Diagnose repeated PX4 publication times independently of the mission verdict."""
import argparse
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
if __package__:
    from . import terrain_report, validate
else:
    import terrain_report, validate


def inspect_times(data,start):
    """Report every adjacent equal stamp and require a strictly ordered final window."""
    raw=np.asarray(data['timestamp'])
    if raw.ndim!=1 or not len(raw) or raw.dtype.kind not in 'iu' or np.any(raw[1:]<raw[:-1]):
        raise ValueError('Missing or reversed publication times')
    if any(len(x)!=len(raw) for x in data.values()):
        raise ValueError('Broken timeline')
    stamp=np.asarray(data['timestamp_sample'])
    result=[]
    for i in np.flatnonzero(raw[1:]==raw[:-1]):
        changed=[k for k,x in data.items() if not np.array_equal(x[i:i+1],x[i+1:i+2],equal_nan=True)]
        result.append(dict(publication_us=int(raw[i]),sample_us=[int(v) for v in stamp[i:i+2]],
                           different=sorted(changed)))
    # Require coverage on both sides of the transition. Do not select
    # either row of an ambiguous pair as the interpolation anchor.
    prior=int(np.searchsorted(raw,start))-1
    if prior<0 or prior+1>=len(raw) or any(row['publication_us']>=raw[prior] for row in result):
        raise ValueError('Missing or conflicting approach samples')
    return result,prior


def audit(folder):
    from pyulog import ULog
    rec=json.loads((folder/'record.json').read_text())
    path,=(folder/'trial').glob('log/*/*.ulg')
    with path.open('rb') as f:
        digest=hashlib.file_digest(f,'sha256').hexdigest()
    trace=folder/'trial'/'sortie.jsonl'
    with trace.open('rb') as f:
        if digest!=rec['ulog_sha256'] or hashlib.file_digest(f,'sha256').hexdigest()!=rec['sortie.jsonl_sha256']:
            raise ValueError('Different source')
    review=json.loads(trace.read_text().splitlines()[0])
    log=ULog(str(path))
    sets=log.get_dataset('position_setpoint_triplet').data
    land=next(int(t) for t,ok,mode in zip(sets['timestamp'],sets['current.valid'],sets['current.type']) if ok and mode==4)
    ground=validate.contact(log,review)
    local=log.get_dataset('vehicle_local_position').data
    repeated,j=inspect_times(local,land)
    # A separate, read-only view used solely to reconstruct the final
    # approach. No modification of a ULog, flight score or flight code.
    subset=SimpleNamespace(data={k:v[j:] for k,v in local.items()})
    view=SimpleNamespace(initial_parameters=log.initial_parameters,
                         get_dataset=lambda name: subset if name=='vehicle_local_position' else log.get_dataset(name))
    glide=terrain_report.report(view,review,ground['first_ground_sample_us'],bounded_lead=True)
    return dict(case=rec['case']['id'],outcome=rec['outcome'],reason=rec.get('problem'),
                ulog_sha256=digest,arm_review_s=review['monotonic_s'],land_us=land,
                equal_stamps=repeated,first_retained_us=int(local['timestamp'][j]),
                contact=ground,glide=glide)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    print(json.dumps(audit(parser.parse_args().folder),indent=2,allow_nan=False))
