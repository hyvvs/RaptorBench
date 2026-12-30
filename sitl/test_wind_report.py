"""Small synthetic streams test independent wind reconstruction and coverage."""
from types import SimpleNamespace
import unittest
import numpy as np
from wind_report import flow,measure,report


class Wind(unittest.TestCase):
    def setUp(self):
        time=np.arange(0,20_000_001,50000)
        self.air=dict(timestamp_sample=time,true_airspeed_m_s=np.full(len(time),11.5))
        self.vel=dict(timestamp=time,z=np.full(len(time),-30.),
                      vx=np.zeros(len(time)),vy=np.full(len(time),10.),vz=np.zeros(len(time)))
        data=dict(airspeed=self.air,vehicle_local_position_groundtruth=self.vel,
                  position_setpoint_triplet={'timestamp':[10000000],'current.valid':[True],'current.type':[4]})
        self.log=SimpleNamespace(get_dataset=lambda name:SimpleNamespace(data=data[name]),
                                  initial_parameters=dict(FW_LND_FL_TIME=.5,FW_LND_FLALT=.5,FW_LND_FL_SINK=.25,
                                                          FW_T_SPDWEIGHT=1.))

    def test_surface_layer_and_direction(self):
        t=np.zeros(4)
        h=np.array([-.1,0.,1.,3.])
        for profile,north,east in [('head',0.,-1.5),('tail',0.,1.),('cross',1.5,0.),
                                   ('calm',0.,0.),('gust',1.,-.5)]:
            n,e=flow(profile,t,h)
            np.testing.assert_allclose(n,[0,0,north/2,north])
            np.testing.assert_allclose(e,[0,0,east/2,east])
        n,e=flow('gust',np.arange(100),np.ones(100)*30.)
        self.assertGreater(np.ptp(n),1.5)
        self.assertGreater(np.ptp(e),.9)

    def test_logged_tas_requires_correct_sign(self):
        metrics=report(self.log,dict(wind='head',flare_time=.5),1.,9.,dict(first_ground_sample_us=19e6))
        self.assertEqual(metrics['survey']['pitot_rmse_mps'],0.)
        self.assertEqual(metrics['final']['still_air_rmse_mps'],1.5)
        for profile in ('tail','calm','cross'):
            with self.assertRaisesRegex(ValueError,'disagree'):
                measure(self.log,profile,1.,9.)

    def test_no_credit_for_unobservable_wind(self):
        self.air['true_airspeed_m_s'][:]=10.
        with self.assertRaisesRegex(ValueError,'distinction'):
            report(self.log,dict(wind='cross',flare_time=.5),1.,9.,dict(first_ground_sample_us=19e6))

    def test_dropouts_and_nonfinite_data(self):
        for topic,name in ((self.vel,'vx'),(self.air,'true_airspeed_m_s')):
            old=topic[name].copy()
            topic[name][35]=float('nan')
            with self.assertRaises(ValueError):
                measure(self.log,'head',1.,9.)
            topic[name]=old
        for topic in (self.vel,self.air):
            saved=topic.copy()
            for k,v in saved.items():
                if v is not None:
                    topic[k]=np.delete(v,slice(50,65))
            with self.assertRaises(ValueError):
                measure(self.log,'head',1.,9.)
            topic.update(saved)

    def test_flare_must_match_test(self):
        with self.assertRaisesRegex(ValueError,'flare'):
            report(self.log,dict(wind='head',flare_time=.3),1.,9.,dict(first_ground_sample_us=19e6))
