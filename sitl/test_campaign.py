"""Campaign acceptance, failure retention and summaries without starting PX4."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

import campaign
import wind_plot


def example(i):
    row=dict(scenario='weak_track',ulog_sha256=str(i),survey_s=120.,start_to_disarm_s=238.,
             contact=(2.,1.),stop=(9.,1.),slide_m=7.,mission_validation='PASS',
             speed_before_contact=dict(height_m=.1,down_mps=.6,horizontal_mps=7.))
    return dict(outcome='PASS',flight=row,mode='weak_track',wind='calm',ulog_sha256=str(i))


class Campaign(unittest.TestCase):
    def test_recheck_preserves_original_log_identity(self):
        import hashlib
        case=dict(wind='head',mode='vertical')
        record=dict(case,ulog_sha256=hashlib.sha256(b'flight').hexdigest())
        report=dict(attempts=1,attempt_records=[record])
        with TemporaryDirectory() as work:
            base=Path(work)
            path=base/'case-01/trial1/log/day/test.ulg'
            path.parent.mkdir(parents=True)
            path.write_bytes(b'flight')
            campaign.verify_archive(base,[case],report)
            with self.assertRaises(ValueError):
                campaign.verify_archive(base,[dict(case,wind='tail')],report)
            path.write_bytes(b'changed')
            with self.assertRaises(ValueError):
                campaign.verify_archive(base,[case],report)
            path.unlink()
            with self.assertRaises(ValueError):
                campaign.verify_archive(base,[case],report)

    def test_duplicates_and_empty_batches_are_never_passes(self):
        for rows in ([],[example(1),example(1)]):
            with self.assertRaises(ValueError):
                campaign.aggregate(rows)

    def test_partial_run_stays_in_report(self):
        trial=example(1)
        result=campaign.aggregate([trial,dict(wind='tail',mode='vertical',outcome='INCOMPLETE')])
        self.assertFalse(result['all_passed'])
        self.assertEqual(result['attempts'],2)
        self.assertEqual(result['mission_passes'],1)
        self.assertEqual(result['landing_summary']['trials'],1)
        self.assertEqual(result['down_at_10cm_mps']['mean'],.6)
        self.assertNotIn('landing',result['attempt_records'][1])
        self.assertNotIn('landing',trial)
        self.assertEqual(campaign.aggregate([trial])['all_passed'],True)
        svg=wind_plot.render(result,dict(contact=dict(mean_m=2.5),runs=[trial['flight']]))
        ElementTree.fromstring(svg)
        self.assertIn('Incomplete',svg)
        self.assertIn('0.600',svg)
        self.assertIn('1 of 2 attempts',svg)

    def test_accuracy_goal_does_not_change_flight_pass(self):
        row=example(2)
        row['flight']['contact']=(10.00001,0.)
        result=campaign.aggregate([example(1),row])
        self.assertFalse(result['all_passed'])
        self.assertEqual(result['mission_passes'],2)
        self.assertEqual(result['landing_summary']['within_precision'],1)

    def test_missing_case_is_not_excluded(self):
        with TemporaryDirectory() as tmp:
            result=campaign.collect(Path(tmp),[dict(mode='weak_track',wind='head')])
            self.assertEqual(result['attempts'],1)
            self.assertFalse(result['all_passed'])
            self.assertEqual(result['attempt_records'][0]['outcome'],'MISSING')

    def test_launcher_preserves_failure_and_runs_next_case(self):
        with TemporaryDirectory() as tmp,patch.object(campaign.subprocess,'run') as sim:
            sim.return_value.returncode=1
            cases=[dict(wind=w,mode='blocked_return',flare_time=.3,speed_weight=.4)
                   for w in ('calm','head')]
            with patch('builtins.print'):
                campaign.launch(Path(tmp),Path(tmp),cases,31)
            for call in sim.call_args_list:
                self.assertIn('--blocked-return',call.args[0])
            self.assertEqual(sim.call_count,2)
            for i in (1,2):
                run=json.loads((Path(tmp)/f'case-{i:02d}'/'run.json').read_text())
                self.assertEqual(run['exit_code'],1)
                self.assertEqual(run['wind'],cases[i-1]['wind'])

    def test_configuration_mismatch_fails(self):
        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/'scenario.json').write_text(json.dumps(dict(version='5.3',vertical_test=True,
                                      blocked_return=False,wind='head',flare_time=.3,speed_weight=.4)))
            case=dict(wind='tail',mode='vertical',flare_time=.3,speed_weight=.4)
            self.assertEqual(campaign.evaluate(root,case)['outcome'],'AUDIT_FAILED')

    def test_isolated_workers_keep_each_case_and_its_flight_settings(self):
        cases=[dict(version='5.4',mode='weak_track',wind=wind,flare_time=.3,
                    speed_weight=.4,flare_height=.6,flare_pitch=4.,sim_speed=2.25)
               for wind in campaign.PROFILES]
        with TemporaryDirectory() as tmp,patch.object(campaign.subprocess,'run') as sim:
            root=Path(tmp)
            sim.return_value.returncode=0
            with patch('builtins.print'):
                campaign.launch(root,root,cases,20,jobs=2)
            self.assertEqual(sim.call_count,len(cases))
            for call in sim.call_args_list:
                args=call.args[0]
                folder=call.kwargs['cwd']
                index=int(folder.name.split('-')[1])-1
                expected=cases[index]
                self.assertEqual(json.loads((folder/'run.json').read_text()),dict(expected,exit_code=0))
                self.assertEqual(args[args.index('--instance')+1],str(20+index%2))
                for param in ('wind','flare_height','flare_pitch','sim_speed','speed_weight'):
                    self.assertEqual(args[args.index('--'+param.replace('_','-'))+1],str(expected[param]))
            with self.assertRaises(ValueError):
                campaign.launch(root,root,cases,99,jobs=2)

    def test_alignment_is_audited_on_original_frame_and_pose_times(self):
        def sample(t):
            return dict(alignment_wait_s=.025,pose=dict(stamp=t-.01),scan_mid_s=t-.05,
                        vision='tracking',capture_s=t-.02,sent_s=t)
        rows=[sample(10.),sample(10.1)]
        stats=campaign.guidance_timing(rows)
        self.assertEqual(stats['max_request_interval_ms'],100.)
        self.assertEqual(stats['max_wait_ms'],25.)
        self.assertEqual(stats['max_pose_age_ms'],10.)
        self.assertEqual(stats['max_scan_skew_ms'],40.)
        self.assertEqual(stats['max_frame_age_ms'],20.)
        self.assertEqual(stats['max_scan_mid_age_ms'],50.)
        for change in (dict(alignment_wait_s=.0501),dict(scan_mid_s=9.9),dict(sent_s=10.26),
                       dict(capture_s=9.74),dict(capture_s=10.101),dict(vision='searching',capture_s=9.74),
                       dict(scan_mid_s=10.101),dict(scan_mid_s=9.74,pose=dict(stamp=9.85)),
                       dict(pose=dict(stamp=9.91),scan_mid_s=9.9),dict(alignment_wait_s=float('nan'))):
            with self.subTest(change=change),self.assertRaises(ValueError):
                campaign.guidance_timing([rows[0],dict(rows[1],**change)])

    def test_obstacle_refinement_cannot_authorize_acceleration(self):
        def row(n,state,speed):
            return dict(feedback=dict(refined_columns=n),pose=dict(eas=12.),
                        command=dict(state=state,eas=speed))
        first=row(0,'FOLLOW',11.)
        self.assertEqual(campaign.check_refinement([first,row(1,'AVOID',11.)]),1)
        for last in (row(1,'AVOID',11.1),row(1,'FOLLOW',10.9),row(-1,'AVOID',11.)):
            with self.assertRaises(ValueError):
                campaign.check_refinement([first,last])

    def test_slide_and_stop_are_different_measurements(self):
        result=campaign.aggregate([example(3),example(4)])
        self.assertEqual(result['measured_landings']['slide_m']['mean'],7.)
        self.assertEqual(result['measured_landings']['stop_m']['mean'],9.055)

    def test_independent_landing_never_passes_failed_audit(self):
        failed=dict(mode='vertical',wind='cross',outcome='AUDIT_FAILED',
                    last_phase='LANDED AND DISARMED',armed=True,
                    landing_only=dict(contact_error_m=6.,stop_error_m=9.,
                                      speed_before_contact=dict(down_mps=.9)))
        data=campaign.aggregate([example(2),failed])
        self.assertEqual(data['measured_landings']['count'],2)
        self.assertEqual(data['measured_landings']['down_at_10cm_mps']['mean'],.75)
        self.assertEqual(data['mission_passes'],1)
        self.assertEqual(data['landing_summary']['trials'],1)
        self.assertFalse(data['all_passed'])
        plot=wind_plot.render(data,dict(contact=dict(mean_m=1.),runs=[example(2)['flight']]))
        self.assertIn('6.000',plot)

    def test_reacquisition_checks_every_gap_and_preserves_avoidance(self):
        def row(t,g,state):
            lost=state=='LOST'
            return dict(vision='ambiguous' if lost else 'tracking',capture_s=t,generation=g,
                        encounter=None if lost else 1,command=dict(state=state,track=None if lost else [g,1,1]))
        events=[row(0.,1,'FOLLOW'),row(.1,2,'LOST')]
        events.extend(row(.2+i*.1,2,'AVOID' if i<4 else 'FOLLOW') for i in range(5))
        events.append(row(.7,3,'LOST'))
        events.extend(row(.8+i*.1,3,'ACQUIRE' if i<4 else 'FOLLOW') for i in range(5))
        proof=campaign.reacquisition(events)
        self.assertEqual([x['acquire_requests'] for x in proof],[0,4])
        self.assertEqual(proof[0]['avoid_requests'],4)
        for i,change in ((3,dict(encounter=2)),(10,dict(generation=2)),(1,dict(encounter=1)),
                         (6,dict(capture_s=.51)),(10,dict(command=dict(state='FOLLOW',track=[3,1,1])))):
            with self.subTest(i=i),self.assertRaises(ValueError):
                copy=list(events)
                copy[i]=dict(copy[i],**change)
                campaign.reacquisition(copy)
        with self.assertRaises(ValueError):
            campaign.reacquisition(events[:-1])

    def test_incomplete_ending_speeds_are_not_accepted_requests(self):
        from types import SimpleNamespace
        data=dict(timestamp=[1,1_900_000,2_100_000,4_000_000],
                  calibrated_airspeed_m_s=[1.,10.,8.9,1.],
                  vx=[80.,3.,5.,90.],vy=[30.,4.,0.,20.],vz=[20.,-2.,1.,15.])
        log=SimpleNamespace(get_dataset=lambda name:SimpleNamespace(data=data))
        end=campaign.ending_speeds(log,2.)
        self.assertEqual(end['minimum_calibrated_mps'],8.9)
        self.assertEqual(end['minimum_time_from_request_s'],.1)
        self.assertEqual(end['ground_range_mps'],[5.,5.])
        self.assertEqual(end['peak_abs_vertical_mps'],2.)
        with self.assertRaises(ValueError):
            campaign.ending_speeds(log,20.)
