"""Fresh, paired 5.8 fixed-wing trials. Only a local PX4 SIH build is supported."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import random

if __package__:
    from . import sweep55
else:
    import sweep55


def schedule():
    # Keep one airframe and bird seed across each block of five winds.
    rows=[]
    for block,seed in enumerate((581237,582731,583379)):
        rng=random.Random(seed)
        common=dict(seed=seed,group='mixed',sim_speed=4.,airframe=True,camera=True,
                    survey_s=90 if block==2 else 60,vertical=block==2,surface=rng.choice(sweep55.SURFACES),
                    slope_deg=round(rng.uniform(-4,4),2),payload_kg=round(rng.uniform(0.,.26),3),
                    ambient_c=rng.randint(-5,38),cycles=rng.randrange(0,401))
        for wind in sweep55.WINDS:
            rows.append(dict(common,id=901+len(rows),index=len(rows)+1,wind=wind))
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--instance',type=int,default=10)
    parser.add_argument('--jobs',type=int,choices=range(1,11),default=3)
    args=parser.parse_args()
    build=args.build.resolve()
    out=args.output.resolve()
    if not (build/'bin/px4').is_file() or not 1<=args.instance<=91-args.jobs:
        parser.error('Invalid build or instance range')
    out.mkdir()
    rows=schedule()
    sweep55.write(out/'schedule.json',rows)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs=[pool.submit(sweep55.worker,build,out,rows[i::args.jobs],args.instance+i,False)
              for i in range(args.jobs)]
        failed=sum(job.result() for job in jobs)
    print(len(rows),'attempts,',failed,'failed')
    return int(bool(failed))


if __name__=='__main__':
    raise SystemExit(main())
