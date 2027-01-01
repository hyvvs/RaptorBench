"""Run independent, seeded PX4 SIH trials for the nine expansion groups.

Use campaign.py for cases 1–45. Each additional case starts a separate
PX4 process. Worker processes isolate mission.clock and PX4 instances.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout, redirect_stderr
import hashlib
import json
from pathlib import Path
import random
import shutil
import sys
import traceback

GROUPS = dict(regression=45, weather=100, surface=100, camera=100,
              sensor=75, power=50, link=50, airframe=100, extended=30, mixed=250)
GROUND = ('sensor', 'power', 'link')
SURFACES = ('short_grass','long_grass','wet_grass','dry_soil','sand','gravel')
WINDS = ('calm','head','cross','tail','gust')


def manifest():
    cases = []
    for group, count in GROUPS.items():
        for i in range(1, count+1):
            ident = len(cases)+1
            seed = 550000 + ident*137
            rng = random.Random(seed)
            case = dict(id=ident, group=group, index=i, seed=seed, sim_speed=4.)
            cases.append(case)
            if group == 'regression':
                case.update(wind=WINDS[((i-1)//3)%5],
                            mode=('weak_track','vertical','blocked_return')[(i-1)%3],
                            repetition=(i-1)//15+1)
                continue
            if group in GROUND:
                case.update(sim_speed=6.)
                continue
            mixed = group == 'mixed'
            case.update(airframe=group == 'airframe' or mixed,
                        wind=f'field-{seed}' if group == 'weather' or mixed else
                             WINDS[(i-1)%5] if group in ('extended','airframe') else 'calm',
                        surface=rng.choice(SURFACES) if mixed else
                                SURFACES[(i-1)%6] if group=='surface' else None,
                        slope_deg=round(rng.uniform(-4,4),2) if mixed or group=='surface' else 0.,
                        ambient_c=rng.randint(-5,38), cycles=rng.randrange(0,401),
                        payload_kg=round(rng.uniform(0.,.26),3) if mixed or group=='airframe' else 0.,
                        camera=group=='camera' or mixed,
                        survey_s=180 if group=='extended' else 60 if mixed else 30,
                        vertical=group=='extended' and i%2==0)
    return cases


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def write(path, data):
    text = json.dumps(data, allow_nan=False, sort_keys=True, indent=2)+'\n'
    tmp = path.with_suffix('.tmp')
    tmp.write_text(text)
    tmp.replace(path)


def attempt(build, out, case, instance, compact, keep_failures=False):
    folder = out/f"case-{case['id']:03d}"
    work = folder/'trial'
    work.mkdir(parents=True)
    record = dict(case=case, outcome='FAIL', px4_sha256=digest(build/'bin/px4'))
    write(folder/'case.json', record)
    with (folder/'console.log').open('w') as stream, redirect_stdout(stream), redirect_stderr(stream):
        try:
            if case['group'] in GROUND:
                import faults55
                record['response'] = response = faults55.run(build, work, case, instance)
                if response['validation']!='PASS' or response.get('takeoff') is not False:
                    raise ValueError('Ground veto not established')
                record['ulog_sha256'] = response['ulog_sha256']
            else:
                from flight55 import run
                run(build, work, case, instance, record)
            record['outcome'] = 'PASS'
        except Exception as exc:
            traceback.print_exc()
            record['problem'] = type(exc).__name__+': '+str(exc).replace(str(work),'trial')
    logs = list(work.glob('log/*/*.ulg'))
    if len(logs)==1:
        sha = digest(logs[0])
        if record.get('ulog_sha256',sha)!=sha:
            record.update(outcome='FAIL', problem='Log changed during audit')
        record['ulog_sha256'] = sha
    else:
        record.update(outcome='FAIL', problem=record.get('problem','No unique PX4 ULog'))
    for name in ('sortie.jsonl','views.json','scenario.json','trace.json'):
        path = work/name
        if path.is_file():
            record[name+'_sha256'] = digest(path)
    write(folder/'record.json', record)
    if compact and (not keep_failures or record["outcome"]=="PASS"):
        # Only the fresh trial created here. Keep configuration, console,
        # audit, sampled views and evidence hashes, including on failure.
        for sub in ('etc','log','eeprom','test_data'):
            if (work/sub).is_dir() and not (work/sub).is_symlink():
                shutil.rmtree(work/sub)
        for file in ('dataman','sortie.jsonl','trace.json','parameters.bson'):
            if (work/file).is_file():
                (work/file).unlink()
    return record


def worker(build, out, batch, instance, compact, keep_failures=False):
    failed = 0
    for case in batch:
        record = attempt(build, out, case, instance, compact, keep_failures)
        failed += record['outcome']!='PASS'
        print(case['id'],case['group'],record['outcome'],record.get('problem',''),flush=True)
    return failed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--groups',nargs='+',choices=list(GROUPS)[1:],default=list(GROUPS)[1:])
    parser.add_argument('--only',nargs='+',type=int)
    parser.add_argument('--instance',type=int,default=10)
    parser.add_argument('--jobs',type=int,default=1,choices=range(1,13))
    parser.add_argument('--compact',action='store_true',help='Discard new raw logs after saving each audit and digest')
    parser.add_argument('--keep-failures',action='store_true',help='Keep complete failed trials even in compact mode')
    parser.add_argument('--resume',action='store_true',help='Skip finished rows only. Never overwrite an attempt.')
    args = parser.parse_args()
    build, out = args.build.resolve(), args.directory.resolve()
    if not 1<=args.instance<=91-args.jobs or not (build/'bin/px4').is_file():
        parser.error('Check build and instance range')
    cases = [c for c in manifest() if c['group'] in args.groups and
             (args.only is None or c['id'] in args.only)]
    if not cases or args.only and len(cases)!=len(args.only):
        parser.error('No cases or invalid case selection')
    out.mkdir(exist_ok=True)
    binary = digest(build/'bin/px4')
    failures = 0
    todo = []
    for c in cases:
        folder = out/f"case-{c['id']:03d}"
        if folder.exists():
            if not args.resume or not (folder/'record.json').is_file():
                parser.error(f'Existing or interrupted attempt in {folder}')
            old = json.loads((folder/'record.json').read_text())
            if old['case']!=c or old['px4_sha256']!=binary:
                parser.error('Resume case changed')
            failures += old['outcome']!='PASS'
        else:
            todo.append(c)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs = [pool.submit(worker, build, out, todo[i::args.jobs], args.instance+i, args.compact, args.keep_failures)
                for i in range(args.jobs)]
        failures += sum(j.result() for j in jobs)
    print(f'{len(cases)} cases, {failures} failures')
    return int(bool(failures))


if __name__=='__main__':
    sys.exit(main())
