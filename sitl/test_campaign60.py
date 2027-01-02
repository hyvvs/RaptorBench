"""Integrity checks for the 6.0 comparison. No simulator processes."""
import contextlib
import csv
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import campaign60 as study, test_campaign59
else:
    import campaign60 as study
    import test_campaign59


def fake(i):
    """Use the 5.9 grading tests' synthetic records, with new aim evidence."""
    item=test_campaign59.fake(i)
    item.update(dict.fromkeys(study.EXTRA))
    if item['group'] not in study.GROUND:
        item.update(plan_sha256=study.PLAN,aim_lead_m=1.4,contact_en_m=[1.,0.],stop_en_m=[8.,0.])
    return item


class Archive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.old=study.baseline()

    def test_outcomes_and_wind_denominators(self):
        rows=[fake(i) for i in study.CASES]
        summary=study.summarize(rows)
        self.assertEqual((summary['passed'],summary['flight_passes'],summary['ground_passes']),
                         (900,725,175))
        v=summary['vs59']
        self.assertEqual(v['prior_passed'],881)
        self.assertEqual(v['distance_pairs'],691)
        self.assertEqual(v['before']['time_pairs'],661)
        self.assertEqual(v['before']['recovery']['count'],1052)
        self.assertEqual(v['landings']['pairs'],706)
        self.assertEqual(summary['prior_failures']['passed'],19)
        self.assertEqual(summary['prior_failures']['pending'],[])
        self.assertEqual(summary['by_group']['link']['vs59']['distance_pairs'],0)
        self.assertEqual(summary['by_wind_kind']['field_gust']['vs59']['attempts'],50)
        self.assertEqual(summary['by_wind_kind']['gust']['vs59']['attempts'],35)
        self.assertEqual(summary['regression_by_wind']['gust']['vs59']['attempts'],9)
        self.assertEqual(summary['landing_aim']['records'],725)

    def test_failed_prior_pair_new_failure_and_unpaired_ranges(self):
        # 75 and 104 failed in 5.9. Only one succeeds in this synthetic partial.
        rows=[fake(i) for i in (1,2,75,104)]
        for i in (0,3):
            rows[i].update(outcome='FAIL',original_outcome='FAIL',problem='audit')
        s=study.summarize(rows,partial=True,old=self.old)
        self.assertFalse(s['complete'])
        self.assertEqual(s['prior_failures']['passed'],1)
        self.assertEqual(s['prior_failures']['attempts'],2)
        self.assertEqual(s['prior_failures']['still_failing'],[104])
        self.assertEqual(len(s['prior_failures']['pending']),17)
        self.assertEqual(s['vs59']['gained'],[75])
        self.assertEqual(s['vs59']['lost'],[1])
        self.assertEqual(s['vs59']['distance_pairs'],1)
        self.assertEqual(s['failed_after_landing'],2)
        csvrows=list(csv.DictReader(study.table(rows,self.old).decode().splitlines()))
        self.assertEqual([r['paired_delta_m'] for r in csvrows],['','1.075','',''])
        self.assertEqual(csvrows[2]['prior_59'],'FAIL')
        self.assertEqual(csvrows[0]['problem'],'audit')
        self.assertIn('10 m',csvrows[3]['prior_problem'])

    def test_ground_faults_and_legacy_limits(self):
        for i,changes in [
            (1,dict(min_air_mps=9.09)),(2,dict(padded_m=3.9)),
            (3,dict(no_guidance_after_rejection=False)),(75,dict(max_command_gap_ms=250.)),
            (104,dict(stop_m=10.,stop_en_m=[10.0001,0.])),
            (105,dict(contact_m=10.,contact_en_m=[10.0001,0.])),
            (346,dict(takeoff=True)),(520,dict(aim_lead_m=1.4)),
            (767,dict(delays_s=[.8])),(900,dict(matched_requests=0))]:
            with self.subTest(case=i,changes=changes),self.assertRaises(ValueError):
                study.summarize([dict(fake(i),**changes)],partial=True,old=self.old)
        # Regression historically grades contact precision only. Expose a long stop.
        s=study.summarize([dict(fake(1),stop_m=11.,stop_en_m=[11.,0.])],
                          partial=True,old=self.old)
        self.assertEqual(s['regression_stops_beyond_10m'],[1])

    def test_cannot_reuse_primary_or_supplemental_logs(self):
        extra=study.read(study.HERE/'extra59.json')
        warning=study.read(study.HERE/'warning_review59.json')
        for sha in (self.old[75]['ulog_sha256'],extra['fresh'][0]['ulog_sha256'],
                    extra['crossings']['aligned'][0]['log'],warning['attempts'][0]['ulog_sha256'],
                    study.prior.baseline()[1]['ulog_sha256'],fake(1)['ulog_sha256']):
            with self.subTest(sha=sha),self.assertRaises(ValueError):
                study.summarize([fake(1),dict(fake(2),ulog_sha256=sha)],partial=True,old=self.old)
        # Missing logs stay explicit failures in the campaign denominator.
        miss=dict(fake(5),ulog_sha256=None,outcome='FAIL',original_outcome='FAIL',problem='no log')
        self.assertEqual(study.summarize([miss],partial=True,old=self.old)['missing_logs'],[5])

    def test_absolute_landing_evidence_is_required(self):
        for change in (dict(aim_lead_m=0),dict(plan_sha256='0'*64),dict(contact_en_m=[1.5,0.]),
                       dict(stop_en_m=None),dict(contact_en_m=[1.,0.,0.])):
            with self.subTest(change=change),self.assertRaises(ValueError):
                study.summarize([dict(fake(75),**change)],partial=True,old=self.old)

    def test_prepared_command_and_unchanged_reference(self):
        import mission
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            plan=mission.plan(True)
            cfg=dict(landing_aim=study.aim.prepare(plan))
            td=dict(allowed_radius_m=35.,allowed_slide_m=65.,inside_touchdown_radius=True,
                    inside_slide_limit=True,offset_m_east_north=[1.,0.],radial_error_m=1.)
            report=dict(touchdown=td,planned_contact_m_east_north=[180,-170],scenario=cfg)
            raw=dict(landing=dict(contact=[1.,0.],stop=[8.,0.]))
            def check():
                for path,doc in [('scenario.json',cfg),('fixture.plan',plan),('result.json',report)]:
                    (root/path).write_text(json.dumps(doc))
                return study.landing_evidence(fake(75),root,raw)
            self.assertEqual(check(),{k:fake(75)[k] for k in study.EXTRA})
            report['planned_contact_m_east_north']=[178.6,-170]
            with self.assertRaisesRegex(ValueError,'reference'):
                check()
            report['planned_contact_m_east_north']=[180,-170]
            cfg['landing_aim']['lead_m']=0
            with self.assertRaisesRegex(ValueError,'aim'):
                check()
            cfg['landing_aim']=study.aim.record()
            plan=mission.plan(True)
            with self.assertRaisesRegex(ValueError,'aim'):
                check()

    def test_partial_cannot_export_or_drop_cases(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'archive'
            with patch('sys.argv',['campaign60.py','--root',d,'--partial','--export',str(path)]), \
                    contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                study.main()
            self.assertFalse(path.exists())
            with self.assertRaisesRegex(ValueError,'Incomplete'):
                study.summarize([fake(1)],old=self.old)

    def test_verified_archive_round_trip_and_mutation(self):
        sources=study.fingerprint(study.HERE.parent,study.HERE.parent)
        rows=[fake(i) for i in study.CASES]
        summary,files=study.assets(rows,sources)
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for name,data in files.items():
                self.assertLess(len(data),300000)
                (root/name).write_bytes(data)
            self.assertEqual(study.load_rows(root),rows)
            self.assertEqual(study.verify(root,True),summary)
            csvpath=root/'results60.csv'
            csvpath.write_bytes(csvpath.read_bytes()+b'\n')
            with self.assertRaisesRegex(ValueError,'Archive'):
                study.verify(root)
            csvpath.write_bytes(files[csvpath.name])
            fakefile='sitl/mission.py'
            sources['flight'][fakefile]=hashlib.sha256(b'edited').hexdigest()
            _,newfiles=study.assets(rows,sources)
            (root/'summary.json').write_bytes(newfiles['summary.json'])
            with self.assertRaisesRegex(ValueError,'Changed flight'):
                study.verify(root,True)


if __name__=='__main__':
    unittest.main()
