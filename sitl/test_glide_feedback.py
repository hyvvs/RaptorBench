"""Check the ordinary TECS gain during both survey and descent."""
from types import SimpleNamespace
import unittest
import numpy as np

from glide_feedback import verify


class Feedback(unittest.TestCase):
    def setUp(self):
        parameters = dict(FW_LND_USETER=2,FW_LND_ABORT=3,FW_LND_TD_TIME=-1.,
                          FW_T_HRATE_FF=.3,FW_LND_THRTC_SC=.2,FW_T_ALT_TC=5.)
        t=np.arange(0,40_000_000,100_000)
        # One survey, then a descent, followed by direct-rate flare.
        self.t=t
        self.rate=np.where(t<16e6,.25,-.6)
        self.output=.3*self.rate-.1
        self.position=dict(timestamp=t,ref_alt=np.full(len(t),488.),z=np.full(len(t),-15.))
        self.tecs=dict(timestamp=t,altitude_reference=np.full(len(t),502.9),
                       altitude_time_constant=np.ones(len(t)),height_rate_reference=self.rate,
                       height_rate_setpoint=self.output,height_rate_direct=np.where(t>=36e6,-.25,np.nan))
        topics=dict(position_setpoint_triplet={'timestamp':[0,16000000],
                    'current.type':[1,4],'current.valid':[True,True]},
                    tecs_status=self.tecs,vehicle_local_position=self.position)
        self.log=SimpleNamespace(initial_parameters=parameters,
                                 get_dataset=lambda k:SimpleNamespace(data=topics[k]))
        self.review=dict(site=dict(terrain_glide=True),px4_parameters=parameters.copy())
    def run_check(self):
        return verify(self.log,self.review,1.,15.,38_000_000)

    def test_correct_phases(self):
        metrics=self.run_check()
        self.assertEqual(metrics['survey']['median_gain'],.3)
        self.assertEqual(metrics['final']['median_gain'],.3)

    def test_incorrect_gain_in_either_phase(self):
        for affected in (self.t<16e6,self.t>=16e6):
            self.output[:]=.3*self.rate-.1
            self.output[affected]=self.rate[affected]-.1
            with self.assertRaisesRegex(ValueError,'height rate response'):
                self.run_check()

    def test_incomplete_or_uninformative_evidence(self):
        self.rate[:]=.01
        with self.assertRaisesRegex(ValueError,'Insufficient'):
            self.run_check()
        self.position['timestamp']=self.t[:100]
        with self.assertRaisesRegex(ValueError,'Incomplete'):
            self.run_check()

    def test_changed_readback(self):
        self.review['px4_parameters']['FW_LND_THRTC_SC']=.5
        with self.assertRaisesRegex(ValueError,'readback mismatch'):
            self.run_check()


class BlockedSearch(unittest.TestCase):
    def setUp(self):
        base=Feedback()
        base.setUp()
        self.log,self.review=base.log,base.review
        self.rate,self.output,self.tecs=base.rate,base.output,base.tecs
        self.tecs['altitude_time_constant'][base.t<16e6]=5.
        self.rate[base.t<10e6]=0.
        self.output[base.t<16e6]=.3*self.rate[base.t<16e6]-.02
        self.nav=np.where(base.t<10e6,23,5)
        original=self.log.get_dataset
        status=dict(timestamp=base.t,nav_state=self.nav)
        self.log.get_dataset=lambda k:SimpleNamespace(data=status) if k=='vehicle_status' else original(k)

    def check(self,blocked=True):
        return verify(self.log,self.review,1.,10.,38_000_000,blocked_return=blocked)

    def test_level_search_checks_return_and_final_independently(self):
        result=self.check()
        self.assertEqual(result['survey']['samples'],0)
        self.assertIsNone(result['survey']['median_gain'])
        self.assertEqual(result['return']['median_gain'],.3)
        self.assertEqual(result['final']['median_gain'],.3)
        with self.assertRaisesRegex(ValueError,'Insufficient'):
            self.check(blocked=False)

    def test_no_substitution_for_nonlevel_bad_or_incomplete_evidence(self):
        for i in [51,121,231]:
            with self.subTest(time=i):
                backup=self.output.copy()
                self.output[i:i+20]+=.1
                with self.assertRaisesRegex(ValueError,'height rate response'):
                    self.check()
                self.output[:]=backup
        self.tecs['height_rate_direct'][32]=0.
        with self.assertRaisesRegex(ValueError,'level search'):
            self.check()
        self.tecs['height_rate_direct'][32]=np.nan
        self.rate[112:150]=.01
        with self.assertRaisesRegex(ValueError,'Insufficient'):
            self.check()

    def test_bad_single_changing_sample_cannot_hide_in_level_search(self):
        self.rate[50]=.21
        with self.assertRaisesRegex(ValueError,'level search'):
            self.check()

    def test_cannot_use_another_mode_or_time_constant(self):
        self.nav[125]=23
        with self.assertRaisesRegex(ValueError,'Return'):
            self.check()
        self.nav[125]=5
        self.tecs['altitude_time_constant'][125]=1.
        with self.assertRaisesRegex(ValueError,'time constant'):
            self.check()
