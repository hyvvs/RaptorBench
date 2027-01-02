"""Replay the three 6.2 headwind 1004 visual holds. Never regrade a crossing."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import trials62 as trials
from campaign62 import TrialPath, check, read
import mission

FILE = HERE / 'recovery62.json'
SLOTS = ('cross1/1004', 'cross2/1004', 'cross3/1004')
STOP = 'Bird separation unresolved after visual loss. Pilot take over.'
FIELDS = 'stamp east north alt roll pitch yaw east_mps north_mps eas'.split()
COLUMNS = ['decision_s', 'capture_s', 'tracking', 'held_or_rejection', 'command_eas',
           'forward_m', 'right_m', 'down_m', *FIELDS]


def extract(folder, row):
    """Keep only the simultaneous measurements up to rejection or release."""
    meta = read(folder / 'record.json')
    work = TrialPath(folder / 'trial')
    check(meta['ulog_sha256'] == row['ulog_sha256'] and
          meta['sortie.jsonl_sha256'] == row['trace'], 'Different crossing')
    activation = read(work / 'target.json')['activated_s']
    raw = (work / 'views.json').read_bytes()
    check(hashlib.sha256(raw).hexdigest() == meta['views.json_sha256'], 'Different views')
    views = {round(activation+t, 6): xyz for t, xyz in json.loads(raw)}
    digest, samples = hashlib.sha256(), []
    done = False
    with (work / 'sortie.jsonl').open('rb') as stream:
        for line in stream:
            digest.update(line)
            if done:
                continue
            r = json.loads(line)
            if 'pose' not in r or r['monotonic_s'] < row['fixture']['t']:
                continue
            held = r.get('rejected') or r['feedback']['last_positions_held']
            tracking = r['vision'] == 'tracking'
            check(r['vision'] in ('tracking', 'searching') and
                  (held == STOP or (r['generation'] == 5 and r['encounter'] == (1 if tracking else None))),
                  'Unexpected visual identity or state')
            done = held == STOP or (held == 0 and bool(samples) and samples[-1][3] == 1)
            samples.append([r['monotonic_s'], r['capture_s'], tracking, held,
                            r.get('command', {}).get('eas'), *views[round(r['capture_s'], 6)],
                            *(r['pose'][k] for k in FIELDS)])
    check(digest.hexdigest() == row['trace'] and done, 'Changed or incomplete control trace')
    return dict(trace=row['trace'], ulog_sha256=row['ulog_sha256'],
                views_sha256=meta['views.json_sha256'], samples=samples)


def replay(row, clip):
    """Rebuild only Track.update and Planner._continuity with the SIH camera model."""
    check(clip['trace'] == row['trace'] and clip['ulog_sha256'] == row['ulog_sha256']
          and trials.main.prior.valid_hash(clip['views_sha256']), 'Different recording')
    limits = mission.limits()
    area = mission.field_area.Area((mission.field_area.Shape(True, ((mission.LAT, mission.LON),), 1500.),))
    cfg = NS(selection=NS(digest='f'*64, class_id=1, label='synthetic bird'), desired=55., minimum=12.)
    plan = mission.local_guidance.Planner(area, limits, cfg)
    start = row['fixture']['t']
    previous = start
    loss = missed = None
    for i, (now, capture, tracking, held, eas, f, r, d, *values) in enumerate(clip['samples']):
        p = NS(**dict(zip(FIELDS, values, strict=True)))
        check(0 < now-previous <= .15 and previous < capture <= now and
              0 <= capture-p.stamp <= .16 and all(map(math.isfinite, (f,r,d,*values))),
              'Invalid sample clock or geometry')
        previous = now
        # All poses in these clips precede or coincide with capture, so the
        # newest receipt is the pose selected by Planner._fix_pose.
        check(tracking is (f > 0 and abs(r/f) < .7 and abs(d/f) < .55), 'View mismatch')
        args = (i, capture, 'tracking' if tracking else 'searching', 5, 'f'*64, 1, 'synthetic bird')
        if tracking:
            xyz = (f, r, d)
            dist = math.hypot(*xyz)
            # The rejected row omits identity. Give it the same encounter as
            # every prior return, the most favourable case for confirmation.
            frame = mission.bird_stream.Sample(*args, (1,1), tuple(x/dist for x in xyz),
                                               xyz, dist, dist-.7, dist+.7, .96, encounter=1)
        else:
            frame = mission.bird_stream.Sample(*args)
            loss = loss or now
            missed = capture, *(round(abs(math.degrees(math.atan2(x, f))), 3) for x in (r, d))
        track = plan.track
        old = track.history[-1] if track.history else None
        velocities = track.velocity, track.linear_velocity
        track.update(p, frame, now)
        pending = plan.pending
        rejected = None
        try:
            plan._continuity(old, velocities, now, p)
        except ValueError as exc:
            rejected = str(exc)
        check((rejected or len(plan.pending)) == held and rejected in (None, STOP), 'Hold mismatch')
        plan.last = NS(eas=eas)
        if loss and (rejected or not plan.pending):
            check(i+1 == len(clip['samples']) and len(pending) == 1 and
                  bool(rejected) != trials.verified(row) and
                  row['problem'] == ('ValueError: '+STOP if rejected else None), 'Wrong outcome')
            item = pending[0]
            age = now-item.fix.t
            guard = track.minimum+item.expanded(now, limits)+limits.margin_m+limits.lead
            static = p.east-item.fix.position[0], p.north-item.fix.position[1]
            moving = [math.hypot(static[0]-ve*age, static[1]-vn*age) for ve,vn,_ in item.velocities]
            margin = math.hypot(*static)-guard
            span = capture-track.history[0].t
            check(len(moving) == 2 and min(moving) > guard and (margin <= 0) == bool(rejected)
                  and (span < .35) == bool(rejected) and len(track.history) >= 4
                  and (track.velocity is None) == bool(rejected), 'Different recovery mechanism')
            return dict(action='withheld' if rejected else 'released', loss_s=round(loss-start, 3),
                        last_miss_capture_s=round(missed[0]-start, 3),
                        last_miss_horizontal_deg=missed[1], last_miss_vertical_deg=missed[2],
                        first_return_capture_s=round(track.history[0].t-start, 3),
                        decision_s=round(now-start, 3), frames=len(track.history), span_ms=round(1000*span),
                        stationary_m=round(math.hypot(*static), 3), guard_m=round(guard, 3),
                        stationary_margin_m=round(margin, 3), moving_min_m=round(min(moving), 3))
    raise ValueError('Missing recovery decision')


def summarize(data, clips):
    rows = trials.index(data)
    check(set(clips) == set(SLOTS), 'Incomplete headwind comparison')
    return dict(horizontal_half_angle_deg=round(math.degrees(math.atan(.7)), 3),
                vertical_half_angle_deg=round(math.degrees(math.atan(.55)), 3),
                required_span_ms=350, runs={s: replay(rows[s], clips[s]) for s in SLOTS})


def collect(root, data):
    rows = trials.index(data)
    clips = {s: extract(root / s.split('/')[0] / 'case-1004', rows[s]) for s in SLOTS}
    return dict(columns=COLUMNS, clips=clips, summary=summarize(data, clips))


def verify(data, evidence):
    result = summarize(data, evidence['clips'])
    check(evidence['columns'] == COLUMNS and result == evidence['summary'], 'Different recovery results')
    return result


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root', type=Path, help='Directory with cross1, cross2 and cross3 raw or packed logs')
    args = cli.parse_args()
    data = trials.audit()
    result = collect(args.root, data) if args.root else verify(data, read(FILE))
    print(json.dumps(result, allow_nan=False, sort_keys=True, indent=None if args.root else 2))
