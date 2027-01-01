"""Sensor geometry and mixed stress audit checks. Hardware-free."""
import json
import math
import unittest
from unittest.mock import patch

import numpy as np

if __package__:
    from . import sensing58 as m
else:
    import sensing58 as m


class MixedSensing(unittest.TestCase):
    def setUp(self):
        self.lim=m.limits()
        self.runs=json.loads(m.ARCHIVE.read_bytes())['runs']

    def test_schedule_and_archive(self):
        scenes=m.schedule()
        self.assertEqual(len(scenes),162)
        self.assertEqual(len(set(scenes)),len(scenes))
        saved=json.loads(m.ARCHIVE.read_bytes())
        self.assertEqual(saved,m.package(self.runs))
        self.assertEqual(saved['summary']['clear']['outcomes'],{'complete':3})
        self.assertEqual(saved['summary']['combined']['cases'],120)
        self.assertGreater(saved['summary']['all']['sectors']['occupied_blocked'],0)
        self.assertGreater(saved['summary']['all']['sectors']['occupied_unknown'],0)

    def test_rejects_bad_evidence(self):
        with self.assertRaisesRegex(ValueError,'scenario'):
            m.summarize(self.runs[:-1])
        for changed in (dict(start=123),dict(sector_counts=[0]*6),dict(visible_conflicts=1),
                        dict(bird_m=float('nan')),dict(recovered=False),dict(vetoes={'coverage':1})):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                m.summarize([dict(self.runs[0],**changed),*self.runs[1:]])

    def test_sector_truth_is_independent_of_returns(self):
        s=m.Scenario('combined',1,18,4.,2.,0)
        p=m.pose(102.,north=18.)
        self.assertTrue(m.truth(s,p,2.,self.lim)[12]) # moving screen centred on heading
        blind=m.scan_cloud(s,p,20)
        read=m.measure(blind,p,self.lim)
        self.assertEqual(read.ranges[0],0.)
        scores=m.classify(m.truth(s,p,2.,self.lim),read,self.lim)
        self.assertGreater(scores['occupied_unknown'],0)
        # A made-up clear cloud in the same scene is a false clearance.
        clear=m.Scenario('clear',0,18,0.,0.,None)
        layer=m.measure(m.scan_cloud(clear,p,20),p,self.lim)
        self.assertGreater(m.classify(m.truth(s,p,2.,self.lim),layer,self.lim)['occupied_open'],0)
        # The same real echoes are false blockages in a deliberately empty world.
        self.assertGreater(m.classify(m.truth(clear,p,2.,self.lim),read,self.lim)['clear_blocked'],0)

    def test_motion_and_wedge_contacts_under_roll(self):
        s=m.Scenario('objects',1,18,4.,2.,None)
        p=m.pose(102.,north=18.,roll=math.radians(26))
        cloud=m.scan_cloud(s,p,20)
        obs=m.measure(cloud,p,self.lim)
        self.assertAlmostEqual(obs.midpoint,p.stamp)
        points=m.horizon_scan.occupied(obs)
        f,r,h,_=points.T
        screen=np.isclose(f,25.)
        self.assertTrue(screen.any())
        self.assertTrue(np.all(np.abs(r[screen])<=.65))
        self.assertTrue(np.all(np.abs(h[screen])<=1.))
        # Returns from the top of the wedge satisfy its analytic slope.
        slope=np.isclose(h,-5.+.5*(p.north+f-31.))
        self.assertTrue(slope.any())
        self.assertTrue(np.all((r[slope]>=2.) & (r[slope]<=6.)))
        self.assertTrue(np.all((p.north+f[slope]>=31.) & (p.north+f[slope]<=40.)))

    def test_masked_forward_rejection_and_control(self):
        scene=m.Scenario('partial',0,14,0.,0.,0)
        stopped=m.run(scene)
        self.assertEqual(stopped['outcome'],'no route')
        self.assertEqual(stopped['steps'],15)
        self.assertGreater(stopped['vetoes']['coverage'],0)
        self.assertEqual(stopped['sector_counts'],[0,0,0,22,0,3])
        control=m.run(m.Scenario('clear',0,14,0.,0.,None))
        self.assertEqual(control['outcome'],'complete')
        self.assertTrue(control['recovered'])

    def test_replay_a_mask_edge_and_a_moving_veto(self):
        for pick in (lambda r:r['sector_counts'][0],lambda r:'moving_contact' in r['vetoes']):
            scene,kept=next((s,r) for s,r in zip(m.schedule(),self.runs) if pick(r))
            actual=m.run(scene)
            for field in ('outcome','visible_conflicts','gap','recovered','sector_counts'):
                self.assertEqual(actual[field],kept[field],(scene,field))
            self.assertTrue(pick(actual))

    def test_non_planning_fault_cannot_count_as_refusal(self):
        with patch.object(m.g.Planner,'step',side_effect=ValueError('bad sensor clock')):
            with self.assertRaisesRegex(ValueError,'bad sensor clock'):
                m.run(m.schedule()[0])


if __name__=='__main__':
    unittest.main()
