"""Integrity checks for the 5.9 PX4 campaign and paired comparisons."""
import csv
import hashlib
from pathlib import Path
import tempfile
import unittest

if __package__:
    from . import campaign59 as study
else:
    import campaign59 as study


def fake(i):
    """Complete one test row with clearly synthetic audit and log identifiers."""
    c = study.CASES[i]
    row = dict.fromkeys(study.FIELDS)
    sha = hashlib.sha256(f'test-case-{i}'.encode()).hexdigest()
    row.update(id=i,group=c['group'],seed=c['seed'],wind=c.get('wind'),
               wind_kind=study.score.wind_kind(c),ulog_sha256=sha,trace_sha256=sha,
               outcome='PASS',original_outcome='PASS',problem='',landed=False)
    if c['group'] in study.GROUND:
        phase = 'WITHHELD' if c['group']=='sensor' else 'NOT_REQUESTED'
        row.update(phase=phase, planned_fault='test',verified_fault='test',takeoff=False)
        return row
    blocked = c.get('mode')=='blocked_return'
    vertical = c.get('vertical',c.get('mode')=='vertical')
    span = c.get('survey_s',45 if blocked else 120)
    row.update(landed=True,phase=study.review56.LAND,audit_sha256=sha,scenario_sha256=sha,
               below_samples=0,above_samples=0,speed_samples=100,min_air_mps=10.,max_air_mps=13.,
               max_speed_gap_ms=110.,max_command_gap_ms=120.,stop_m=8.,contact_m=1.,survey_s=span)
    if blocked:
        row.update(scenario='blocked_return',recovery_reason='No local route during survey',
                   no_guidance_after_rejection=True)
        return row
    delays = [1. for t in (2.2,45,86) if t<span]
    row.update(scenario='vertical' if vertical else 'weak_track',
               vertical=['CLIMB','DESCEND'] if vertical else [], recovery_reason='Survey complete',
               matched_requests=12, min_post_m=9.,padded_m=4., min_separation_m=48.,range_mae_m=2.,
               recovered=len(delays),delays_s=delays)
    if c['group']!='regression':
        row.update(supported_s=10.,within_s=12.,follow_s=20.,visible_s=21.,minimum_margin_ms=125.,
                   shortfall_s=1.,views_sha256=sha if c['camera'] else None)
    return row


class Archive(unittest.TestCase):
    def test_denominators_and_reference(self):
        rows = [fake(i) for i in study.CASES]
        summary = study.summarize(rows)
        self.assertEqual(summary['attempts'],900)
        self.assertEqual(summary['ground_attempts'],175)
        self.assertEqual(summary['flight_attempts'],725)
        self.assertEqual(summary['tracking_passes'],710)
        self.assertEqual(summary['vs55']['prior_passed'],834)
        self.assertEqual(summary['vs55']['distance_pairs'],662-15)
        self.assertEqual(summary['vs55']['before']['time_pairs'],662-45)
        self.assertEqual(summary['vs58_focused']['distance_pairs'],49)
        self.assertEqual(summary['regression_by_wind']['head']['vs55']['distance_pairs'],6)
        winds=summary['by_wind_kind']
        self.assertEqual(sum(v['attempts'] for v in winds.values()),725)
        self.assertEqual(winds['gust']['attempts'],35)
        self.assertEqual(winds['field_gust']['attempts'],50)
        self.assertEqual(sum(v['attempts'] for k,v in winds.items() if k.startswith('field_')),350)

    def test_landed_failure_retained_and_unpaired(self):
        rows = [fake(1),fake(2),fake(3)]
        rows[0].update(outcome='FAIL',problem='clock mismatch',original_outcome='AUDIT_FAILED')
        result = study.summarize(rows,partial=True)
        self.assertEqual(result['flight_passes'],2)
        self.assertEqual(result['landed'],3)
        self.assertEqual(result['failed_after_landing'],1)
        self.assertEqual(result['failed'],[1])
        self.assertEqual(result['vs55']['lost'],[1])
        self.assertEqual(result['vs55']['distance_pairs'],1)
        pairs = list(csv.DictReader(study.table(rows).decode().splitlines()))
        self.assertEqual(pairs[0]['paired_delta_m'],'')
        self.assertEqual(pairs[2]['paired_delta_m'],'')
        self.assertEqual(pairs[1]['paired_delta_m'],'1.029')

    def test_log_cannot_be_reused_or_dropped(self):
        a,b = fake(1),fake(2)
        for sha in [a['ulog_sha256'],None,'bad',study.baseline()[2]['ulog_sha256']]:
            with self.subTest(sha=sha),self.assertRaises(ValueError):
                study.summarize([a,dict(b,ulog_sha256=sha)],partial=True)
        b.update(ulog_sha256=None,outcome='FAIL',problem='no log')
        self.assertEqual(study.summarize([a,b],partial=True)['missing_logs'],[2])

    def test_no_promoting_failures(self):
        for change in [dict(problem='missed'), dict(original_outcome='AUDIT_FAILED'),
                       dict(rejected='cannot route'),dict(phase='ARMED')]:
            with self.subTest(change=change),self.assertRaises(ValueError):
                study.validate([dict(fake(1),**change)],partial=True)

    def test_no_missing_or_duplicate_ids(self):
        for rows in ([fake(1)], [fake(1),fake(1)], [fake(2),fake(1)]):
            with self.assertRaises(ValueError):
                study.validate(rows)
        with self.assertRaisesRegex(ValueError,'Case mismatch'):
            study.validate([dict(fake(1),seed=0)],partial=True)

    def test_existing_speed_recovery_and_turn_requirements(self):
        for i,k,v in [(1,'min_air_mps',9.),(1,'max_air_mps',20.01),(1,'max_command_gap_ms',260),
                      (1,'min_post_m',4.),(2,'vertical',['CLIMB']),(3,'no_guidance_after_rejection',False),
                      (346,'takeoff',True),(471,'verified_fault','wrong'),(767,'delays_s',[.9]),
                      (767,'supported_s',25.),(767,'stop_m',10.1)]:
            with self.subTest(case=i,key=k),self.assertRaises(ValueError):
                study.validate([dict(fake(i),**{k:v})],partial=True)
        # Regression historically graded contact only, not the stop radius.
        result = study.summarize([dict(fake(1),stop_m=10.1)],partial=True)
        self.assertEqual(result['regression_stops_beyond_10m'],[1])

    def test_incomplete_worker_excluded(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root/'expanded/case-675').mkdir(parents=True)
            self.assertEqual(study.collect(root,partial=True),[])
            with self.assertRaises(FileNotFoundError):
                study.collect(root)
            (root/'expanded/case-901').mkdir()
            with self.assertRaisesRegex(ValueError,'Unscheduled'):
                study.collect(root,partial=True)

    def test_compact_archive_rebuild(self):
        source = study.fingerprint(study.HERE.parent,study.HERE.parent)
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            rows = [fake(i) for i in study.CASES]
            summary,files = study.assets(rows,source)
            for name,data in files.items():
                self.assertLess(len(data),300000)
                (root/name).write_bytes(data)
            self.assertEqual(rows,study.load_rows(root))
            self.assertEqual(summary,study.verify(root,True))
            (root/'results59.csv').write_text('changed')
            with self.assertRaisesRegex(ValueError,'Archive'):
                study.verify(root)

    def test_regression_order_and_identity(self):
        speed = study.read(study.HERE/'speed55repeat.json')['cases'][1]
        run = study.read(study.HERE/'wind55repeat.json')['attempt_records'][0]
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError,'Wrong regression'):
                study.extract(study.CASES[1],run,Path(d),speed)


if __name__=='__main__':
    unittest.main()
