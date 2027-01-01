"""Recheck failed 5.5 telemetry audits on the retained ULogs without rescoring.

Use a 5.5 expanded trial directory with --keep-failures. The archive alone
cannot reproduce this audit because it does not contain the raw ULogs.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import duplicates55
import faults55
import ledger55
import physics55
import sensor_dropout

ARCHIVE = Path(__file__).with_name('records55')


def selected(records):
    """Include just the replay failures and failed arm-cycle evidence checks."""
    for entry in records:
        row = entry['record']
        issue = row.get('problem', '')
        if row['outcome'] != 'FAIL':
            continue
        if issue.startswith('ValueError: Unverified replay inputs ') or (
                row['case']['group'] == 'sensor' and
                issue == 'ValueError: Missing single arm and disarm cycle or incomplete PX4 log'):
            yield row


def inspect(row, expanded):
    case = row['case']
    work = expanded/f"case-{case['id']:03d}"/'trial'
    paths = list(work.glob('log/*/*.ulg'))
    if len(paths) != 1:
        raise ValueError(f"Expected exactly one ULog for case {case['id']}")
    raw = paths[0].read_bytes()
    if hashlib.sha256(raw).hexdigest() != row['ulog_sha256']:
        raise ValueError(f"ULog changed for case {case['id']}")
    result = dict(id=case['id'], group=case['group'], original_outcome=row['outcome'],
                  ulog_sha256=row['ulog_sha256'])
    if case['group'] == 'sensor':
        # The 5.5 archive pins the ULog. Its local injection timing and
        # console are supporting evidence without original archived hashes.
        injection = (work/'injection.json').read_bytes()
        record = json.loads(injection)
        console = (work/'px4.log').read_bytes()
        spec = faults55.plan(case)
        delay = record['injected_s'] - record['first_armed_heartbeat_s']
        if not (spec['delay_s'] <= delay <= spec['delay_s']+.15
                and record['sensor'] == spec['sensor']
                and record['delay_s'] == spec['delay_s']
                and record['sim_speed'] == case['sim_speed']
                and console.count(b'RB_SIH_RELEASE') == 1
                and b'RB_SIH_RELEASE WITHHELD' in console):
            raise ValueError(f"Ground fixture mismatch for case {case['id']}")
        report = sensor_dropout.verify(duplicates55.read_log(raw), record)
        result.update(evidence='complete', injection_sha256=hashlib.sha256(injection).hexdigest(),
                      console_sha256=hashlib.sha256(console).hexdigest(), release=report['release'],
                      takeoff=report['takeoff'], disarm_s=report['disarm_s'])
    else:
        log = duplicates55.read_log(raw, physics55.TOPICS)
        report = physics55.analyse(log, seed=case['seed'], surface=case['surface'] or 'short_grass',
                                   slope_deg=case['slope_deg'], ambient_c=case['ambient_c'],
                                   cycles=case['cycles'], payload_kg=case['payload_kg'],
                                   usable_s=row['observation']['supported_s'],
                                   expected_params=physics55.sih_params(case['seed']) if case['airframe'] else None)
        result.update(evidence=report['evidence'], missing=report['missing'])
    result['identical_repeats_removed'] = report['identical_repeats_removed']
    return result


def audit(expanded):
    records, _ = ledger55.read(ARCHIVE)
    rows = [inspect(row, expanded) for row in selected(records)]
    if not rows:
        raise ValueError('No matching archived failures')
    counts = Counter()
    for row in rows:
        counts.update(row['identical_repeats_removed'])
    return dict(scope='Reanalysis of retained ULogs from 5.5. No mission outcomes changed.',
                reviewed=len(rows), complete=sum(r['evidence']=='complete' for r in rows),
                incomplete=[r['id'] for r in rows if r['evidence']!='complete'],
                identical_repeats_removed=dict(counts), cases=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('expanded', type=Path)
    result = audit(parser.parse_args().expanded)
    print(json.dumps(result, indent=2, allow_nan=False))
