"""Reproduce the 5.5 camera audit. No device input or flight output."""
import argparse
from collections import Counter
import json
import time
from pathlib import Path

from sweep55 import digest, manifest, write
import vision55


def combine(rows):
    if not rows:
        raise ValueError('No camera records')
    if len({(r['yolo']['sha256'],r['yolo']['label']) for r in rows})!=1:
        raise ValueError('Different detectors or labels')
    keys=['requested','rendered','dropped','delayed']
    summary={k:sum(r[k] for r in rows) for k in keys}
    if summary['requested']!=summary['rendered']+summary['dropped']:
        raise ValueError('Frame count mismatch')
    summary['scenes']=len(rows)
    summary['model_sha256']=rows[0]['yolo']['sha256']
    summary['label']=rows[0]['yolo']['label']
    for key in ('environment','behaviour','weather','challenge'):
        summary[key]=dict(Counter(r['profile'][key] for r in rows))
    for k in ('yolo','contrast_baseline'):
        total={field:sum(r[k][field] for r in rows) for field in
               ('frames','objects','detections','matched','false_detections','misses','linked_transitions')}
        if total['frames']!=summary['rendered'] or total['matched']+total['misses']!=total['objects']:
            raise ValueError('Detector denominators changed')
        total['identity_switches']=sum(r[k]['identity_switches'] or 0 for r in rows) if total['linked_transitions'] else None
        for metric,den in [('precision','detections'),('recall','objects')]:
            total[metric]=round(total['matched']/total[den],6) if total[den] else None
        summary[k]=total
    for name in ('reference_crop_stereo','yolo_stereo','contrast_baseline_stereo'):
        pairs=[r[name] if name=='reference_crop_stereo' else r[name[:-7]]['stereo'] for r in rows]
        estimates=sum(v['estimates'] for v in pairs)
        summary[name]=dict(estimates=estimates,mae_m=round(sum(v['mae_m']*v['estimates']
            for v in pairs if v['estimates'])/estimates,4) if estimates else None)
    return summary


def available(cases,root,delay):
    """Yield each finalized case once, allowing parallel flights to finish out of order."""
    pending=list(cases)
    while pending:
        waiting=[]
        for c in pending:
            if delay and not (root/f"case-{c['id']:03d}"/'record.json').is_file():
                waiting.append(c)
            else:
                yield c
        pending=waiting
        if pending:
            time.sleep(delay)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--model',type=Path,required=True,help='Trusted local checkpoint with a bird class')
    parser.add_argument('--label',default='bird')
    parser.add_argument('--tiles',action='store_true',help='Whole frame plus four overlapping image regions')
    parser.add_argument('--sweep',type=Path,help='Read captured PX4 view geometry instead of the behaviour clips')
    parser.add_argument('--frames',type=int,default=12)
    parser.add_argument('--archived',action='store_true',
                        help='Re-render the archived 12 samples per flight from ledger55.py')
    parser.add_argument('--watch',type=int,metavar='SECONDS',help='Wait for flight records while the sweep is running')
    args=parser.parse_args()
    if args.archived and (not args.sweep or args.frames!=12 or args.watch):
        parser.error('Archived replays need --sweep, 12 frames and no --watch')
    if args.watch is not None and (not args.sweep or args.watch<1):
        parser.error('Choose a positive wait and supply --sweep')
    args.output.mkdir(exist_ok=True)
    model=vision55.load_model(str(args.model.resolve()),args.label)
    if args.tiles:
        from tiles55 import TiledDetector
        model=TiledDetector(model)
    rows=[]
    missing=[]
    cases=[c for c in manifest() if c['group']=='camera' or (args.sweep and c['group']=='mixed')]
    for c in available(cases,args.sweep,args.watch):
        key=f"case-{c['id']:03d}"
        samples=None
        view_hash=None
        if args.sweep:
            folder=args.sweep/key
            record=json.loads((folder/'record.json').read_text())
            if record['case']!=c:
                raise ValueError('Unexpected flight case')
            views=folder/'trial'/('sampled_views.json' if args.archived else 'views.json')
            view_hash=record.get('views.json_sha256')
            if not view_hash and not views.exists():
                missing.append(c['id'])
                continue
            if not view_hash or (not args.archived and digest(views)!=view_hash):
                raise ValueError('Camera inputs changed')
            samples=json.loads(views.read_text())
        result=vision55.audit(c['seed'],args.frames,model,samples)
        if args.archived:
            original=json.loads((args.sweep.parent/'views'/(key+'.json')).read_text())
            if (original['views_sha256']!=view_hash or
                    result['stereo_sha256']!=original['stereo_sha256']):
                raise ValueError('Re-rendered images do not match the archived replay')
        result.update(case_id=c['id'],views_sha256=view_hash,
                      detector_passes_per_frame=5 if args.tiles else 1)
        write(args.output/(key+'.json'),result)
        rows.append(result)
        if len(rows)%10==0:
            print(len(rows),key,flush=True)
    rows.sort(key=lambda r:r["case_id"])
    summary=dict(combine(rows),missing_views=sorted(missing),detector_passes_per_frame=5 if args.tiles else 1,
                 geometry='PX4 samples' if args.sweep else 'synthetic path')
    write(args.output/'summary.json',summary)
    print(summary['yolo'])


if __name__=='__main__':
    main()
