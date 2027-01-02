"""Read-only timing diagnostics from the four retained 6.0 PX4 failures."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import campaign60 as prior
from campaign60 import read, digest, check
import speed_audit
from ulog_timeline import TopicView

CASES = (91,769,797,848)


def rejection(operation):
    try:
        operation()
    except ValueError as exc:
        return str(exc)
    raise ValueError('Historical late or conflicting evidence was accepted')


def inspect(row,folder):
    from pyulog import ULog
    i=row['id']
    trial=folder/'trial'
    log_file,=trial.glob('log/*/*.ulg')
    stream=trial/'sortie.jsonl'
    trace=trial/'trace.json'
    record=read(folder/'record.json')
    check(row['outcome']==record['outcome']=='FAIL' and record['case']['id']==i
          and row['problem']==record['problem'] and row['phase']==record['last_phase']
          and digest(log_file)==row['ulog_sha256']==record['ulog_sha256']
          and digest(stream)==row['trace_sha256']==record['sortie.jsonl_sha256']
          and digest(trace)==record['trace.json_sha256'],'Different flight record')
    result={'case':i,'reason':row['problem'],'last_phase':row['phase'],
            'ulog_sha256':row['ulog_sha256'],'sortie_sha256':row['trace_sha256']}
    topics=['vehicle_global_position','airspeed','airspeed_validated','position_setpoint_triplet']
    ulog=ULog(str(log_file),message_name_filter_list=topics)
    result['dropouts']=len(ulog.dropouts)
    events=[json.loads(line) for line in stream.read_text().splitlines()]
    if i==91:
        sent=[r for r in events if 'sent_s' in r]
        result.update(sent=len(sent),bridge=sent[-1]['bridge'],last_sent_s=sent[-1]['sent_s'])
    elif i==769:
        stamp=read(trace)[-1]['boot_ms']
        t=ulog.get_dataset('vehicle_global_position').data['timestamp'].astype(np.int64)
        window=t[(t>=stamp*1000)&(t<=(stamp+350)*1000)]
        result.update(last_displayed_boot_ms=stamp,positions_in_next_350ms=len(window),
                      max_publish_gap_us=int(np.diff(window).max()))
    elif i==797:
        result['review']=rejection(lambda:TopicView(ulog).read('position_setpoint_triplet'))
    elif i==848:
        phases={r['phase']:r['monotonic_s'] for r in events if 'phase' in r}
        begin,end=phases['SURVEY CONFIRMED'],phases['RETURN REQUESTED']
        data=ulog.get_dataset('airspeed_validated').data
        result['review']=rejection(lambda:speed_audit.samples(data,begin,end))
        t=data['timestamp'].astype(np.int64)
        stamps=t[(t>=round(begin*1e6))&(t<=round(end*1e6))]
        left=np.diff(stamps).argmax()
        raw=ulog.get_dataset('airspeed').data['timestamp'].astype(np.int64)
        inside=raw[(raw>stamps[left])&(raw<stamps[left+1])]
        result.update(raw_rows_inside_gap=len(inside),max_raw_spacing_us=int(np.diff(inside).max()))
    else:
        raise ValueError('Unknown experiment')
    return result


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root',type=Path,help='Original 6.0 campaign containing expanded/case-NNN')
    opts=cli.parse_args()
    prior.verify()
    rows=prior.load_rows(prior.DEFAULT)
    output=[inspect(rows[i-1],opts.root/'expanded'/f'case-{i:03d}') for i in CASES]
    print(json.dumps(output,indent=2,allow_nan=False))
