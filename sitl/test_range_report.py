"""Verify the PX4 distance audit with small, deterministic log fragments."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

if __package__:
    from . import range_report as audit
else:
    import range_report as audit


def sample(t,state,distance=None):
    vision='tracking' if distance is not None else 'ambiguous' if state=='LOST' else 'searching'
    return dict(bridge='ACTIVE',capture_s=t,sent_s=t+.01,vision=vision,
                command=dict(state=state,distance=distance,
                             track=[1,1,1] if distance is not None else None))


def ulog(times,altitudes):
    truth=dict(timestamp=times,alt=altitudes,lat=[47.]*len(times),lon=[8.]*len(times))
    return SimpleNamespace(get_dataset=lambda name:SimpleNamespace(
        data={'vehicle_global_position_groundtruth':truth}[name]))


class RangeReport(unittest.TestCase):
    def test_scopes_and_unrecovered_second_interruption(self):
        rows=[sample(0,'SEARCH'),sample(1,'FOLLOW',53.),sample(2,'LOST'),
              sample(2.1,'LOST'),sample(2.3,'ACQUIRE',62.),sample(2.7,'FOLLOW',57.),
              sample(3,'AVOID',65.),sample(6,'FOLLOW',55.),sample(7,'LOST')]
        m=audit.metrics(rows,55.,[None,54.,53.,52.,61.,58.,64.,56.,55.])
        self.assertEqual(m['follow']['observed']['mae_m'],1.333)
        self.assertEqual(m['follow']['observed']['signed_error_m'],0.)
        self.assertEqual(m['follow']['sih_reference']['max_abs_error_m'],3.)
        self.assertEqual(m['all_tracked']['observed']['samples'],5)
        self.assertEqual(m['by_state']['LOST']['observed'],{'samples':0})
        self.assertEqual(m['by_state']['LOST']['sih_reference']['samples'],3)
        self.assertEqual(m['by_state']['SEARCH']['sih_reference'],{'samples':0})
        self.assertEqual([x['requests'] for x in m['follow_by_time_third'].values()],[1,1,1])
        self.assertEqual(m['interruptions'][0],
                         dict(start_s=2.,samples=2,to_vision_s=.3,to_follow_s=.7))
        self.assertIsNone(m['interruptions'][1]['to_follow_s'])
        self.assertEqual(m['recovered'],1)

    def test_duplicate_times_missing_and_stale_measurements_rejected(self):
        first=sample(1,'FOLLOW',55.)
        for bad in (first,sample(2,'FOLLOW',math.nan),sample(2,'FOLLOW'),
                    dict(sample(2,'LOST',55.),vision='ambiguous')):
            with self.assertRaises(ValueError):
                audit.metrics([first,bad],55.,[55.,55.])

    def test_interpolate_without_extrapolation_or_bridging_holes(self):
        position=audit._truth_interpolator(ulog([100000,200000,900000],[30.,40.,55.]),(47.,8.))
        self.assertEqual(position(.15),(0.,0.,35.))
        self.assertEqual(position(.9),(0.,0.,55.))
        for t in (0.,.3,1.):
            with self.assertRaises(ValueError):
                position(t)

    def test_search_only_flight_does_not_invent_zero_error(self):
        with TemporaryDirectory() as temp:
            path=Path(temp)
            (path/'sortie.jsonl').write_text(json.dumps(sample(.1,'SEARCH')))
            (path/'scenario.json').write_text(json.dumps(dict(blocked_return=True,desired_m=55.)))
            m=audit.report(path)
            self.assertEqual(m['all_tracked']['sih_reference'],{'samples':0})
            self.assertEqual(m['follow']['observed'],{'samples':0})
            self.assertEqual(m['interruptions'],[])

    def test_recorded_path_compared_with_sih_at_capture(self):
        with TemporaryDirectory() as temp:
            path=Path(temp)
            rows=[dict(phase='HAND LAUNCH REVIEW',plan=dict(start=[47.,8.,30.])),
                  sample(.1,'SEARCH'),sample(.15,'FOLLOW',55.)]
            (path/'sortie.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in rows))
            (path/'scenario.json').write_text(json.dumps(dict(weak_track=False,desired_m=55.)))
            (path/'target.json').write_text(json.dumps(dict(origin_en_m=[0.,0.],
                velocity_en_mps=[0.,1.],alt_m=95.,activated_s=0.,epoch_s=.15)))
            m=audit.report(path,ulog([100000,200000],[30.,40.]))
            self.assertEqual(m['follow']['observed']['mae_m'],0.)
            self.assertEqual(m['follow']['sih_reference']['mae_m'],5.)
            self.assertEqual(m['observed_minus_reference']['signed_error_m'],-5.)

    def test_infer_activation_only_when_turn_matches(self):
        fixture=dict(weak_track=True,survey_seconds=120.)
        target=dict(activated_s=5.015,epoch_s=1.05,origin_en_m=[0.,58.],
                    velocity_en_mps=[1.5,12.5],alt_m=40.)
        position=audit._trajectory(target,fixture)
        events=[dict(bridge='READY',sent_s=5.),sample(5.05,'SEARCH')]
        for t in (6.065,13.2,15.,18.,22.,26.):
            d=math.dist(position(t),(0.,0.,40.))
            events.append(dict(sample(t,'FOLLOW',d),pose=dict(east=0.,north=0.,alt=40.,yaw=0.)))
        # A newer pose in one planning tick should not move the inferred path.
        events[-1]['pose']['north']=.5
        replay,proof=audit._reconstruct(events,fixture)
        self.assertEqual(replay['activated_s'],target['activated_s'])
        self.assertEqual(proof['exact_matches'],4)
        for r in events[3:]:
            r['pose']['north']=1.
        with self.assertRaisesRegex(ValueError,'unique'):
            audit._reconstruct(events,fixture)
