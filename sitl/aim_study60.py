"""Historical landing translation sensitivity. No PX4 process or aircraft link."""
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

HERE=Path(__file__).resolve().parent


def read():
    data=json.loads((HERE/'landing_vectors60.json').read_text())
    source=HERE/'results55.csv'
    if hashlib.sha256(source.read_bytes()).hexdigest()!=data['source_sha256']:
        raise ValueError('Different historical campaign')
    with source.open(newline='') as stream:
        old={int(r['id']):r for r in csv.DictReader(stream)}
    # Four landing-only summaries lacked signed coordinates in the compact records.
    usable=[i for i,r in old.items() if i>45 and r['contact_m'] and i not in (622,643,774,813)]
    if [r[0] for r in data['rows']]!=usable or len(usable)!=660:
        raise ValueError('Incomplete endpoint series')
    for i,x,y,u,v in data['rows']:
        if (round(math.hypot(x,y),3)!=float(old[i]['contact_m'])
                or round(math.hypot(u,v),3)!=float(old[i]['stop_m'])):
            raise ValueError(f'Endpoint mismatch in {i}')
    return data['rows']


def translate(rows,lead):
    """Assume identical motion translated west by lead on an eastbound approach."""
    contact=[math.hypot(x-lead,y) for _,x,y,u,v in rows]
    stop=[math.hypot(u-lead,v) for _,x,y,u,v in rows]
    errors=[max(a,b) for a,b in zip(contact,stop,strict=True)]
    return dict(lead_m=lead,mean_contact_m=mean(contact),mean_stop_m=mean(stop),
                worst_contact_m=max(contact),worst_stop_m=max(stop),
                mean_larger_error_m=mean(errors),worst_m=max(errors))


def sweep(rows):
    return [translate(rows,i/10) for i in range(101)]


if __name__=='__main__':
    states=sweep(read())
    print(' '.join(states[0]))
    for i in (0,5,10,13,14,15,20):
        print(' '.join(f'{value:.3f}' for value in states[i].values()))
    print('Smallest worst error at',min(states,key=lambda r:r['worst_m'])['lead_m'],'m')
