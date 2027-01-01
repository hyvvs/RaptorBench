"""Reproduce telemetry review races on an in-memory wire or audit a guidance trace."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import time
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
LIMIT = 20_000_000


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def review_trace(path):
    """Check time accounting on sent requests. None of these rows are commands."""
    raw = path.read_bytes()
    checks = []
    for line in raw.splitlines():
        row = json.loads(line)
        if 'sent_s' not in row:
            continue
        r = row.get('health', {}).get('settle')
        require(isinstance(r, dict), 'Missing telemetry timing on sent request')
        for field in ('elapsed_ns', 'read_ns', 'decode_ns', 'review_ns', 'peak_bytes',
                      'reads', 'packets', 'drains', 'reviews', 'superseded'):
            require(type(r.get(field)) is int and r[field]>=0, 'Invalid timing field')
        require(r['budget_ns']==LIMIT and
                r['read_ns']+r['decode_ns']+r['review_ns']<=r['elapsed_ns']<=LIMIT,
                'Invalid or expired timing budget')
        require(1<=r['reviews']<=8 and r['reviews']==r['superseded']+1
                and r['drains']<=min(8,r['reads']), 'Unverified final review')
        require(len(r['arrivals'])==min(32, r['reads']), 'Missing receipt samples')
        prior = 0
        for offset,waiting,size,frames in r['arrivals']:
            require(all(type(v) is int and v>=0 for v in (offset,waiting,size,frames))
                    and prior<=offset<=r['elapsed_ns'] and waiting<=r['peak_bytes']
                    and size<=min(4096,max(1,waiting)), 'Invalid receipt sequence')
            prior = offset
        checks.append(r)
    require(checks, 'No sent requests')
    return dict(sortie_sha256=sha256(raw).hexdigest(),
                sent=len(checks),reviewed_again=sum(bool(r['superseded']) for r in checks),
                at_deadline=sum(r['elapsed_ns']==LIMIT for r in checks),
                truncated=sum(r['reads']>32 for r in checks),
                total_read_batches=sum(r['reads'] for r in checks),
                total_packets=sum(r['packets'] for r in checks),
                worst=max(checks,key=lambda r:r['elapsed_ns']),
                maxima={k:max(r[k] for r in checks)
                        for k in ('read_ns','decode_ns','review_ns','peak_bytes','elapsed_ns')},
                # One trace can contain hundreds of identical empty reviews.
                batches=[dict(request=i+1,arrivals=r['arrivals'])
                         for i,r in enumerate(checks) if r['arrivals']])


def exercise(name, *, late_ns=0):
    """Run the actual PX4 packet checks but never connect to a device or write a command."""
    if str(HERE.parent/'app') not in sys.path:
        sys.path.insert(0,str(HERE.parent/'app'))
    import test_flight_input as fi
    fixture = fi.PilotTests()
    start = now = 44_000_000_000
    arrivals = []
    reviews = 0
    with patch.object(time,'monotonic',lambda:now/1e9):
        fixture.setUp()
        try:
            fixture.activate()
            pilot,wire = fixture.pilot,fixture.wire
            original,parse = pilot.snapshot,pilot.link.codec.parse_buffer
            def snapshot(*args):
                nonlocal now,reviews
                reviews += 1
                result = original(*args)
                if name!='tick' or reviews==1:
                    now += 1_000_000 if name=='continuous' else 5_000_000
                if reviews==1 and name=='reverse':
                    now = start-1
                elif name=='continuous' or reviews==1 and name in ('edge','tick','veto'):
                    arrivals.append(now-start)
                    if name=='veto':
                        fixture.hud(99.)
                    fixture.hud(16.)
                elif reviews==2:
                    now += late_ns
                return result
            def read(size):
                nonlocal now
                # One whole read of the observed queue including any bad
                # intermediate packet. No access to serial or network I/O.
                if name!='tick' or reviews==0:
                    now += {'read_stall':21_000_000, 'edge':4_000_000, 'tick':5_000_000}.get(name,0)
                data = bytes(wire.inbox[:size])
                del wire.inbox[:size]
                return data
            def decode(data):
                nonlocal now
                if name!='tick' or reviews==0:
                    now += {'decode_stall':21_000_000, 'edge':6_000_000, 'tick':10_000_000}.get(name,0)
                return parse(data)
            if name in ('read_stall','decode_stall','backlog','tick'):
                arrivals.append(0)
                fixture.hud()
                if name=='backlog':
                    wire.inbox.extend(bytes(4097))
            with patch.object(pilot,'snapshot',snapshot),patch.object(wire,'read',read), \
                    patch.object(pilot.link.codec,'parse_buffer',decode):
                try:
                    pose = pilot.check(23,True)
                except ValueError as exc:
                    if not hasattr(pilot,'settle_trace') and name=='tick':
                        # Run only the replay in a separate old checkout.
                        return dict(name=name,outcome='refused',reason=str(exc))
                    require(pilot._fault and pilot.link.review_timer is None,'Fault not latched')
                    outcome,reason,eas = 'refused',str(exc).split('. ')[0].rstrip('.'),None
                else:
                    outcome,reason,eas = 'reviewed',None,pose.eas
            return dict(name=name,late_ns=late_ns,outcome=outcome,reason=reason,eas=eas,
                        injected_arrivals_ns=arrivals,trace=pilot.settle_trace.report())
        finally:
            fixture.tearDown()
            fixture.doCleanups()


def run():
    examples = [exercise('tick')]+[exercise('edge',late_ns=d) for d in (-1,0,1)]
    examples.extend(exercise(n) for n in ('read_stall','decode_stall','continuous',
                                          'veto','backlog','reverse'))
    for i,r in enumerate(examples):
        if i<3:
            require(r['outcome']=='reviewed' and r['eas']==16.
                    and r['trace']['elapsed_ns']==LIMIT+r['late_ns']
                    and r['trace']['reviews']==2, 'Missing updated pose')
        else:
            require(r['outcome']=='refused','Missing veto')
    return dict(scope='Simulated read and decode delays on an isolated MAVLink peer',
                start_ns=44_000_000_000, examples=examples)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--trace',type=Path,help='Summarize logged telemetry timings instead')
    group.add_argument('--tick',action='store_true',help='Only replay the exact 20 ms example')
    args = parser.parse_args()
    result = review_trace(args.trace) if args.trace else exercise('tick') if args.tick else run()
    print(json.dumps(result, indent=2, allow_nan=False))
