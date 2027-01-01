"""Recompute the 5.7 paired flight comparison and verify its compact evidence."""
import argparse
from pathlib import Path
import math
import statistics

if __package__:
    from . import review56 as prior
else:
    import review56 as prior
from json import dumps

HERE = Path(__file__).resolve().parent
REFERENCE = HERE/'comparison56.json'
EFFORT = HERE/'thrust57.json'
ARCHIVE = HERE/'qualification57.json'
CONTROL = {'app/flight_dynamics.py','app/local_guidance.py','app/flight_health.py',
           'app/integrated_session.py','sitl/performance57.py','sitl/mission.py',
           'sitl/sweep55.py','sitl/flight55.py'}
CHECK = {59,127,195,286,532,611,671,695,723,746,821,877}
TRIALS = {'batch57a':prior.FULL,'paired57old':CHECK,'paired57new':CHECK,
          'batch57b':prior.FULL|CHECK,'retry57':{59,767}}
WINDS = ('winds57','winds57b')
RECHECKS = [f'pair57-{v}-{n}' for v in ('trial56d','trial57b') for n in range(1,4)]
ALL_SWEEPS = {**TRIALS,**{name:{59,767} for name in RECHECKS},'ground57b':prior.GROUND}
REPEATS = [f'repeat57-{v}-{n}' for v in ('trial56d','trial57a') for n in range(1,4)]
require, read = prior.require, prior.read


def last_interruption(path):
    """Report support for an unresolved observation without retaining a location."""
    import json
    from itertools import takewhile
    rows=[r for r in map(json.loads,path.read_text().splitlines())
          if 'rejected' in r or (r.get('bridge')=='ACTIVE' and 'command' in r)]
    end=rows[-1]
    require('rejected' in end,'Missing final refusal')
    before=list(reversed(rows[:-1]))
    fresh=list(takewhile(lambda r:r.get('vision')=='tracking',before))
    gap=list(takewhile(lambda r:r.get('vision')!='tracking',before[len(fresh):]))
    if not gap or len(fresh)+len(gap)>=len(before):
        return None
    last=before[len(fresh)+len(gap)]
    return dict(pre_loss_age_s=round(end['monotonic_s']-last['capture_s'],4),
                gap_frames=len(gap),restored_before_stop=len(fresh),
                states=[r['command']['state'] for r in reversed(fresh)],
                retained_before_stop=before[0]['feedback']['last_positions_held'],
                sampled_sectors=end['sampled_sectors'],nearest_m=round(end['nearest_m'],3),
                final_view=end['vision'])


def collect(root):
    reference=read(REFERENCE)
    binary=reference['px4_sha256']
    trials={}
    for folder,ids in {**ALL_SWEEPS,**{name:{662} for name in REPEATS}}.items():
        records=prior.compact(root/folder,ids,binary)
        for row in records:
            case=root/folder/f"case-{row['id']:03d}"
            raw=read(case/'record.json')
            if 'response57' in raw:
                row['response57']=raw['response57']
            if 'rejected' in raw:
                row['rejected']=raw['rejected']
        trials[folder]=records
    for name in WINDS:
        trials[name]=prior.campaign(root/name,binary)
    for name in RECHECKS+['retry57']:
        for row in trials[name]:
            log=root/name/f"case-{row['id']:03d}"/'trial'/'sortie.jsonl'
            if not log.exists():
                continue
            require(prior.digest(log)==row['sortie.jsonl_sha256'],'Changed command trace')
            if 'rejected' in row:
                row['interruption']=last_interruption(log)
    hashes={v:{m:prior.digest(root/v/m) for m in CONTROL} for v in ('trial57a','trial57b')}
    for path,sha in reference['modules']['d'].items():
        require(prior.digest(root/'trial56d'/path)==sha,'Incorrect baseline module')
    return dict(trials=trials,px4_sha256=binary,modules=hashes,
                baseline_sha256=prior.digest(REFERENCE),effort_sha256=prior.digest(EFFORT))


def validate(data):
    require(data['baseline_sha256']==prior.digest(REFERENCE)
            and data['effort_sha256']==prior.digest(EFFORT),'Reference archive changed')
    reference=read(REFERENCE)
    require(data['px4_sha256']==reference['px4_sha256'],'Different PX4 build')
    require(set(data['modules'])=={'trial57a','trial57b'} and
            all(set(m)==CONTROL and all(map(prior.valid_hash,m.values())) for m in data['modules'].values()),
            'Bad controller manifest')
    old=prior.checked(reference)
    seen={r['ulog_sha256'] for run in old.values() for r in run}
    trials=data['trials']
    require(set(trials)==set(ALL_SWEEPS)|set(REPEATS)|set(WINDS),'Missing campaign')
    for key,rows in trials.items():
        if key in WINDS:
            require(sorted((r['wind'],r['mode']) for r in rows)==
                    sorted((r['wind'],r['mode']) for r in old['winds56d']),'Wind set')
        else:
            require(sorted(r['id'] for r in rows)==sorted(ALL_SWEEPS.get(key,{662})),'Missing or repeated case')
        for r in rows:
            sha=r['ulog_sha256']
            require(prior.valid_hash(sha) and sha not in seen,'Missing or reused flight log')
            seen.add(sha)
            require(r['outcome'] in ('PASS','FAIL','INCOMPLETE','AUDIT_FAILED','PROCESS_FAILED'),'Unknown outcome')
            if key not in WINDS:
                require(r['seed']==prior.CASES[r['id']]['seed'],'Changed scenario')
            if r['outcome']!='PASS':
                require(bool(r.get('problem') or r.get('error')),'Failure detail missing')
                if key in RECHECKS+['retry57'] and 'rejected' in r:
                    gap=r.get('interruption')
                    require(gap and gap['gap_frames']>0 and gap['pre_loss_age_s']>0
                            and gap['restored_before_stop']==len(gap['states'])
                            and gap['retained_before_stop']>=1 and gap['final_view']=='tracking'
                            and gap['sampled_sectors']>0 and 0<gap['nearest_m']<math.inf,
                            'Unverified interruption')
                continue
            if key=='ground57b':
                require(r.get('validation')=='PASS' and r['takeoff'] is False
                        and r['release'] in ('WITHHELD','NOT_REQUESTED')
                        and r['group']==prior.CASES[r['id']]['group']
                        and not r.get('problem'),'Unverified ground response')
                continue
            require(r.get('last_phase')==prior.LAND and not r.get('problem')
                    and not r.get('error') and not r.get('rejected'),'Missing completion')
            if key in WINDS:
                if r['mode']=='blocked_return':
                    rescue=r['recovery']
                    require(rescue['reason']=='No local route during survey'
                            and rescue['no_guidance_after_rejection'] is True
                            and 0<=rescue['first_active_send_to_return_s']<rescue['scheduled_limit_s']
                            and 0<=rescue['return_confirmation_s']<math.inf,'Unverified blocked return')
                else:
                    require(r['interrupted_tracks_reacquired']==3 and
                            r['minimum_horizontal_m']>r['padded_horizontal_m'] and
                            r['matched_course_requests']>0,'Missing avoidance or recovery')
                    if r['mode']=='vertical':
                        require(set(r['vertical_actions'])=={'CLIMB','DESCEND'},'Incomplete vertical trial')
            else:
                prior.check_flight(r)
                require(r['minimum_m']>12 and r['max_request_interval_ms']<250
                        and prior.valid_hash(r['sortie.jsonl_sha256']),'Invalid flight evidence')
                if key!='paired57old' and 'trial56d' not in key:
                    f=r['response57']
                    require(f['watchdog_samples']>0 and 0<=f['minimum_margin_ms']<math.inf and
                            0<=f['limited_s']<=f['cap_available_s']<=f['follow_s'] and
                            abs(f['follow_s']-r['follow_s'])<=.00011 and
                            0<=f['mean_request_gap_mps']<math.inf and 0<=f['max_drop_m']<math.inf,
                            'Incomplete response evidence')
    return old


def totals(rows):
    passes=[r for r in rows if r['outcome']=='PASS']
    return dict(attempts=len(rows),passed=len(passes),
                landed=sum(r.get('last_phase')==prior.LAND for r in rows),
                failed=[r.get('id',r.get('mode','')+' '+r.get('wind',''))
                        for r in rows if r['outcome']!='PASS'])


def summarize(data):
    old=validate(data)
    trials=data['trials']
    main=[r for r in trials['batch57b'] if r['id'] in prior.FULL]
    separate=[r for r in trials['batch57b'] if r['id'] in CHECK]
    now={r['id']:r for r in main if r['outcome']=='PASS'}
    effort=read(EFFORT)
    before={r['id']:r for r in effort['attempts'] if r['outcome']=='PASS'}
    ref={r['id']:r for r in old['follow56b']}
    require(len(before)==sum(r['outcome']=='PASS' for r in ref.values()) and
            all(r['ulog_sha256']==ref[i]['ulog_sha256'] for i,r in before.items()),'Effort reference changed')
    high=effort['summary']['mae_over_10']['ids']
    def height(selected):
        ids=sorted(set(selected)&now.keys()&before.keys())
        if not ids:
            return None
        return dict(ids=ids,
                    earlier_mean_drop_m=round(statistics.mean(before[i]['drop_from_start_m'] for i in ids),3),
                    current_mean_drop_m=round(statistics.mean(now[i]['response57']['max_drop_m'] for i in ids),3),
                    earlier_mean_mae_m=round(statistics.mean(before[i]['mae_m'] for i in ids),3),
                    current_mean_mae_m=round(statistics.mean(now[i]['mae_m'] for i in ids),3))
    return dict(counts={name:totals(trials[name]) for name in [*TRIALS,*WINDS,'ground57b']},
                final_development=totals(main),final_separate=totals(separate),
                development=prior.paired(old['follow56d'],main),
                separate=prior.paired(trials['paired57old'],separate),
                initial_development=prior.paired(old['follow56d'],trials['batch57a']),
                initial_separate=prior.paired(trials['paired57old'],trials['paired57new']),
                height_comparison_to_B=height(prior.FULL),high_error_comparison_to_B=height(high),
                attempts=sum(map(len,trials.values())),
                flight_attempts=sum(len(rows) for name,rows in trials.items() if name!='ground57b'),
                repeated_pairs={v:{str(i):totals([r for name in RECHECKS if v in name
                                                 for r in trials[name] if r['id']==i])
                                   for i in (59,767)} for v in ('trial56d','trial57b')},
                retries={v:totals([trials[name][0] for name in REPEATS if v in name])
                         for v in ('trial56d','trial57a')},
                min_watchdog_margin_ms=min((r['response57']['minimum_margin_ms'] for r in now.values()),
                                           default=None))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,help='Build from retained local trials and frozen source folders')
    parser.add_argument('--check-source',action='store_true')
    args=parser.parse_args()
    data=collect(args.root) if args.root else read(ARCHIVE)
    result=summarize(data)
    if args.check_source:
        require(all(prior.digest(HERE.parent/m)==sha for m,sha in data['modules']['trial57b'].items()),
                'Controller and flight fixtures differ from published run')
    if not args.root:
        require(data['summary']==result,'Published totals differ')
    print(dumps(dict(summary=result,**data) if args.root else result,
                indent=2,sort_keys=True,allow_nan=False))


if __name__=='__main__':
    main()
