"""Synthetic full-sweep tests for shifted and swept altitude evidence."""
from dataclasses import replace
import math
import unittest

import numpy as np

if __package__:
    from . import horizon_scan as scan
    from .test_horizon_scan import assess, fixture, rays, ring
else:
    import horizon_scan as scan
    from test_horizon_scan import assess, fixture, rays, ring


def fan():
    return rays([-1.,1.],np.arange(-.8,.801,.02))


class VerticalScan(unittest.TestCase):
    def test_up_and_down_under_same_sector(self):
        for sign in (-1,1):
            # A single close contact at the edge of the current band.
            e=assess(fixture(fan()+[(14.,0.,sign*.9)]))
            self.assertEqual(e.hits[0],14.)
            self.assertLess(scan.layer(e,0.).ranges[0],14.)
            clear=scan.layer(e,-2.*sign)
            self.assertGreater(clear.ranges[0],20.)
            self.assertGreater(clear.hits[0],30.)
            self.assertEqual(clear.midpoint,e.midpoint)
            # Offsets are measured from the original sensor even on a layer.
            self.assertEqual(scan.layer(clear,.5*sign).hits[0],14.)
            for pair in ((0.,-2.*sign),(-2.*sign,0.)):
                self.assertEqual(scan.layer(e,*pair).hits[0],14.)

    def test_tagged_and_out_of_slant_contacts_remain_vertical_vetoes(self):
        for extra,tag in [((14.,0.,9.),5),((14.,0.,29.),0)]:
            p=fan()+[extra]
            e=assess(fixture(p,[0]*(len(p)-1)+[tag]))
            for off in (-2.,0.,2.):
                self.assertEqual(scan.layer(e,off).hits[0],14.)
            self.assertEqual(scan.occupied(e).tolist(),[[14.,0.,extra[2],1.]])

    def test_occupancy_uses_all_near_returns_and_excludes_nulls(self):
        points=[(14.,0.,-3.),(15.,0.,-2.),(15.1,0.,0.),(0.,0.,0.),(0.,-17.,2.),
                (30.1,0.,3.),(31.,0.,1.)]
        e=assess(fixture(points),uncertainty_m=.25)
        xyz=scan.occupied(e)
        np.testing.assert_allclose(xyz,[[14.,0.,-3.,0],[15.,0.,-2.,0],[15.1,0.,0.,0],
                                        [0.,17.,2.,0],[30.1,0.,3.,1]],atol=1.e-10)
        np.testing.assert_array_equal(xyz,scan.occupied(scan.layer(e,2.)))
        self.assertEqual(scan.layer(e,0.).hits[0],15.1-.25)
        self.assertEqual(scan.layer(e,-2.).hits[0],14.-.25)

    def test_angular_and_vertical_uncertainty_at_boundary(self):
        e=assess(fixture(fan()+[(18.,0.,.75)]),uncertainty_m=.25)
        touching=scan.layer(e,2.)
        for k in (0,1,71):
            self.assertEqual(touching.hits[k],17.75)
        clear=scan.layer(e,2.1)
        self.assertGreater(clear.ranges[0],20.)

    def test_far_shallow_rays_cannot_establish_shifted_band(self):
        e=assess(fixture(ring()))
        self.assertEqual(scan.layer(e,0.).known,72)
        self.assertEqual(scan.layer(e,1.).known,0)
        self.assertEqual(scan.layer(e,0.,-1.).known,0)

    def test_swept_interval_checks_missing_centre_layers(self):
        slopes=np.arange(.23,.56,.01)
        e=assess(fixture(rays([-1,1],np.r_[-slopes,slopes])))
        for off in (-4.,4.):
            self.assertGreater(scan.layer(e,off).ranges[0],10.)
        self.assertEqual(scan.layer(e,-4.,4.).known,0)

    def test_slant_truncates_high_altitude_evidence(self):
        e=assess(fixture(rays([-1.,1.],np.arange(-1.,1.01,.01))),max_m=16.)
        self.assertEqual(scan.layer(e,0.).ranges[0],14.)
        self.assertEqual(scan.layer(e,7.).ranges[0],12.)

    def test_out_of_band_contact_does_not_clear_its_shadow(self):
        pts=rays([-1.,1.],np.arange(-.7,.7,.01),radius=15.)
        e=assess(fixture(pts))
        self.assertLessEqual(scan.layer(e,2.).ranges[0],14.)
        self.assertEqual(scan.layer(e,2.).known,1)

    def test_clock_and_mount_rotation_preserved(self):
        roll,pitch=.17,-.12
        level=np.array(fan()+[(14.,-1.,-.8)])
        cr,sr,cp,sp=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch)
        r=np.array([[1.,0.,0.],[0.,cr,-sr],[0.,sr,cr]])
        p=np.array([[cp,0.,sp],[0.,1.,0.],[-sp,0.,cp]])
        signs=np.array([1.,-1.,-1.])
        e=assess(fixture((level*signs)@p@r*signs),roll=roll,pitch=pitch)
        self.assertAlmostEqual(e.midpoint,99.9505)
        np.testing.assert_allclose(scan.occupied(e),[[14.,1.,-.8,0.]])
        self.assertGreater(scan.layer(e,1.5).ranges[0],20.)
        with self.assertRaises(ValueError):
            e.vertical.height[0]=10.

    def test_requires_full_evidence_and_valid_offsets(self):
        raw=fixture([(0.,0.,0.)])
        e=assess(raw)
        self.assertEqual(scan.occupied(e).shape,(0,4))
        self.assertEqual(scan.layer(e,1.).known,0)
        for args in ((True,),(-math.inf,),(1.,math.nan),(31.,)):
            with self.assertRaises(ValueError):
                scan.layer(e,*args)
        legacy=replace(e,vertical=None)
        with self.assertRaises(ValueError):
            scan.occupied(legacy)
        with self.assertRaises(ValueError):
            scan.layer(legacy,0.)


if __name__=="__main__":
    unittest.main()
