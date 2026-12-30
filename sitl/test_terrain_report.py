"""Synthetic glide and flare telemetry for the SIH landing audit."""
import json
import math
from types import SimpleNamespace
import unittest

import numpy as np

from terrain_report import report


class TerrainReport(unittest.TestCase):
    def setUp(self):
        params=dict(FW_LND_ANG=6.,FW_LND_USETER=2,FW_T_HRATE_FF=1.)
        self.review=dict(site=dict(landing_height_m=500.),plan=dict(land=(0.,0.,500.)),
                         px4_parameters=dict(FW_LND_USETER=2))
        t=np.arange(0,8_000_001,100_000)
        self.contact=int(t[-1])
        x=(t-self.contact)*1e-5
        h=-.05*x+.20
        # The reported field elevation is 1 m high. The aircraft altitude
        # estimate is 0.3 m high. A valid down-facing estimate cancels it.
        self.local=dict(timestamp=t,dist_bottom=h.copy(),dist_bottom_valid=np.ones(len(t)))
        position=dict(timestamp=t,lat=np.zeros(len(t)),lon=x/111319.49,alt=500.+h)
        self.estimate=position|dict(alt=500.3+h)
        self.setpoints=dict(timestamp=t,altitude=500.3-.05*x,
                            height_rate=np.where(t>=7_000_000,-.4,np.nan))
        self.frames={'timestamp':[0],'current.valid':[True],'current.type':[4],
                     'current.alt':[501.],'current.lat':[0.],'current.lon':[0.],
                     'previous.valid':[True],'previous.alt':[511.],
                     'previous.lat':[0.],'previous.lon':[-200./111319.49]}
        topics=dict(position_setpoint_triplet=self.frames,vehicle_local_position=self.local,
                    fixed_wing_longitudinal_setpoint=self.setpoints,
                    vehicle_global_position=self.estimate,vehicle_global_position_groundtruth=position)
        self.log=SimpleNamespace(initial_parameters=params,
                                 get_dataset=lambda key:SimpleNamespace(data=topics[key]))

    def run_check(self):
        result=report(self.log,self.review,self.contact)
        json.dumps(result,allow_nan=False)
        return result

    def test_explicit_terrain_glide_and_measured_flare(self):
        self.setpoints['altitude'][-5:]+=20.  # unused after flare
        r=self.run_check()
        self.assertTrue(r['glide_reference_distinguished'])
        self.assertEqual(r['terrain_glide_setpoint_mae_m'],0.)
        self.assertEqual(r['range_mae_m'],0.)
        self.assertAlmostEqual(r['mean_truth_above_glide_m'],.2)
        self.assertEqual(r['seconds_from_flare_to_contact'],1.)
        self.assertEqual(r['flare_truth_along_m'],-10.)
        self.assertAlmostEqual(r['flare_truth_cross_m'],0.)
        self.assertEqual(r['land_waypoint_minus_patch_m'],1.)

    def test_bounded_lead_requires_actual_descent_adjustment(self):
        self.log.initial_parameters.update(FW_LND_AIRSPD=-1.,FW_AIRSPD_MIN=9.,
                                           FW_T_HRATE_FF=.3,FW_T_ALT_TC=5.,FW_LND_THRTC_SC=.2)
        with self.assertRaises(ValueError):
            report(self.log,self.review,self.contact,bounded_lead=True)
        self.setpoints['altitude']-=.7*9.*.05/math.sqrt(1.+.05**2)
        result=report(self.log,self.review,self.contact,bounded_lead=True)
        self.assertAlmostEqual(result['max_glide_lead_m'],.3146,places=3)
        self.assertLess(result['terrain_glide_setpoint_mae_m'],.005)
        self.assertGreater(result['uncorrected_terrain_setpoint_mae_m'],.3)

    def test_older_mode_uses_waypoint_for_glide(self):
        self.log.initial_parameters['FW_LND_USETER']=1
        self.review['px4_parameters']['FW_LND_USETER']=1
        self.setpoints['altitude']=np.minimum(self.estimate['alt'],self.setpoints['altitude']+.7)
        r=self.run_check()
        self.assertTrue(r['glide_reference_distinguished'])
        self.assertEqual(r['waypoint_glide_setpoint_mae_m'],0.)

    def test_parameter_without_setpoint_change(self):
        self.setpoints['altitude']=self.estimate['alt']
        with self.assertRaisesRegex(ValueError,'disagrees'):
            self.run_check()

    def test_indistinguishable_references_cannot_prove_terrain_control(self):
        self.frames['current.alt']=[500.3]
        self.frames['previous.alt']=[510.3]
        with self.assertRaisesRegex(ValueError,'distinguish'):
            self.run_check()

    def test_invalid_range_and_validity_gap(self):
        self.local['dist_bottom_valid'][27]=0
        with self.assertRaisesRegex(ValueError,'range'):
            self.run_check()
        self.local['dist_bottom_valid'][27]=1
        self.local['dist_bottom'][28]=np.nan
        with self.assertRaisesRegex(ValueError,'Invalid'):
            self.run_check()

    def test_missing_telemetry(self):
        for k,v in self.local.items():
            self.local[k]=np.delete(v,slice(55,60))
        with self.assertRaisesRegex(ValueError,'Incomplete'):
            self.run_check()

    def test_missing_flare(self):
        self.setpoints['height_rate'][:]=np.nan
        with self.assertRaisesRegex(ValueError,'flare'):
            self.run_check()

    def test_review_and_logged_mode_must_agree(self):
        self.review['px4_parameters']['FW_LND_USETER']=1
        with self.assertRaisesRegex(ValueError,'mode'):
            self.run_check()


if __name__=='__main__':
    unittest.main()
