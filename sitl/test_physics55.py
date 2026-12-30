"""Numerical and evidence regressions for the read-only simulation replays."""
from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

import physics55 as p


class Flight:
    """Short fixture with one SIH-like landing and known ground travel."""
    def __init__(self):
        self.initial_parameters = dict(p.SIH_DEFAULTS)
        self.topics = {}
        self.data_list = []
        self.dropouts = []
        self.changed_parameters = []
        self.file_corruption = False
        t = np.arange(601)*.02
        ones = np.ones_like(t)
        zeros = np.zeros_like(t)
        self.add('vehicle_status', t, arming_state=np.where((t>=1)&(t<11.5), 2, 1),
                 nav_state=np.select([t<3, t<6], [3, 24], default=5))
        self.add('position_setpoint_triplet', t, **{'current.valid': ones, 'current.type': 4*(t>=6.)})
        # Touchdown at 9.0s with 1m/s sink and 8m/s forward speed,
        # uniform deceleration over one second and 4m of travel.
        u = np.clip(t-9, 0., 1.)
        self.add('vehicle_local_position_groundtruth', t,
                 x=8*(np.minimum(t,9)+u-u*u/2), y=zeros, z=np.minimum(t-9, 0.),
                 vx=8*(1.-u), vy=zeros, vz=1.*(t<9))
        self.add('vehicle_attitude_groundtruth', t,
                 **{f'q[{i}]': zeros if i else ones for i in range(4)})
        self.add('battery_status', t, voltage_v=14*ones, remaining=1.-t*.01)
        self.add('actuator_motors', t, **{'control[0]': .7*(t<9)})
        self.add('actuator_servos', t, **{'control[0]': zeros, 'control[1]': zeros, 'control[2]': zeros})
        self.add('airspeed', t, true_airspeed_m_s=12*ones)

    def add(self, name, t, **data):
        topic = SimpleNamespace(name=name, data={'timestamp': np.rint(t*1.e6).astype(int), **data})
        self.data_list.append(topic)
        self.topics[name] = topic

    def get_dataset(self, name):
        return self.topics[name]


class Profile(unittest.TestCase):
    def test_seeded_sih_variations_are_bounded_and_preserve_tensor(self):
        for seed in range(100):
            row = p.sih_params(seed)
            self.assertEqual(row, p.sih_params(seed))
            self.assertEqual(set(row), set(p.SIH_DEFAULTS))
            self.assertTrue(.294<=row['SIH_MASS']<=.306)
            self.assertTrue(.045<=row['SIH_T_TAU']<=.055)
            self.assertTrue(5.88<=row['SIH_T_MAX']<=6.12)
            self.assertGreater(row['SIH_IXX']*row['SIH_IZZ'], row['SIH_IXZ']**2)
            self.assertAlmostEqual(row['SIH_MASS']/.3, row['SIH_IXX']/.00402, places=5)
        self.assertNotEqual(p.sih_params(3), p.sih_params(4))

    def test_profile_shape_and_mount_sensitivity(self):
        frame = p.Airframe()
        a = p.describe(frame, 0., 1.17)
        b = p.describe(frame, .5, 1.17)
        self.assertAlmostEqual(a['wing_area_m2'], .147)
        self.assertGreater(b['mass_kg'], a['mass_kg'])
        self.assertGreater(b['cg_x_m'], a['cg_x_m'])
        self.assertGreater(b['required_lift_coefficient_at_15mps'], a['required_lift_coefficient_at_15mps'])
        self.assertLess(p.describe(replace(frame, span_m=1.), 0., 1.17)['wing_loading_n_m2'],
                        a['wing_loading_n_m2'])

    def test_validation(self):
        for kwargs in (dict(payload_kg=-1), dict(payload_kg=math.nan), dict(surface='bogus'),
                       dict(ambient_c=math.inf), dict(usable_s=-1), dict(slope_deg=-25),
                       dict(loads=p.Loads(motor_efficiency=0)),
                       dict(airframe=p.Airframe(servo_tau_s=0)), dict(airframe=p.Airframe(lidar_fraction=.1)),
                       dict(battery=p.Battery(start_fraction=0))):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                p.analyse(Flight(), **kwargs)


class Surface(unittest.TestCase):
    def test_contact_and_offset_ground_plane(self):
        r = p.analyse(Flight(), seed=4)
        self.assertEqual(r['evidence'], 'complete', r)
        a = r['landing']['observed']
        self.assertEqual(a['contact_s'], 9.)
        self.assertEqual(a['slide_m'], 4.)
        self.assertEqual(a['peak_slide_decel_100ms_mps2'], 8.)
        self.assertEqual(a['bounce_count'], 0)
        self.assertAlmostEqual(a['down_10cm_mps'], 1.)
        self.assertEqual(r['landing']['overlap'], [])
        self.assertEqual(a['stop_attitude']['pitch_deg'], 0.)
        # The independent replay cannot mutate or replace actual measurements.
        other = p.analyse(Flight(), surface='gravel', slope_deg=5)
        self.assertEqual(a, other['landing']['observed'])
        self.assertNotEqual(r['landing']['model'], other['landing']['model'])

    def test_surface_variation_and_stopping_limits(self):
        rows = {k:p.surface_replay(8., .7, 2., surface=k, seed=3) for k in p.SURFACES}
        self.assertTrue(all(v['status']=='model_stop' for v in rows.values()))
        self.assertGreater(rows['wet_grass']['stop_distance_m'], rows['dry_soil']['stop_distance_m'])
        self.assertGreater(rows['gravel']['first_rebound_m'], rows['sand']['first_rebound_m'])
        self.assertGreater(rows['gravel']['mean_compression_force_n'], rows['sand']['mean_compression_force_n'])
        self.assertEqual(p.surface_replay(8., .7, 2., slope_deg=-10.)['status'], 'no_forward_intercept')
        self.assertEqual(p.surface_replay(1., .7, 2., slope_deg=-15., surface='wet_grass')['status'],
                         'no_static_hold')
        for s in rows.values():
            self.assertTrue(0 < s['friction_work_j'] <= 2.*8**2/2.+1.e-6)
            self.assertAlmostEqual(s['normal_energy_j'], .49)

    def test_body_rotation_and_prop_envelope(self):
        level = p.clearance(p.Airframe(), [1.,0.,0.,0.])
        self.assertAlmostEqual(level['prop_disk_m'], .055)
        self.assertAlmostEqual(level['wing_m'], .09)
        a = math.radians(15)
        self.assertLess(p.clearance(p.Airframe(), [math.cos(a),math.sin(a),0,0])['wing_m'], 0.)
        self.assertLess(p.clearance(p.Airframe(), [math.cos(a),0,math.sin(a),0])['prop_disk_m'], 0.)
        with self.assertRaises(ValueError):
            p.clearance(p.Airframe(), [0.,0.,0.,0.])

    def test_real_bounce_and_quaternion_sign_change(self):
        log = Flight()
        z = log.topics['vehicle_local_position_groundtruth'].data['z']
        z[455:460] = -.12
        q = log.topics['vehicle_attitude_groundtruth'].data['q[0]']
        q[450:] = -1.
        res = p.analyse(log)['landing']['observed']
        self.assertEqual(res['bounce_count'], 1)
        self.assertEqual(res['contact_attitude']['pitch_deg'], 0.)


class Energy(unittest.TestCase):
    def test_loads_sum_to_energy_and_phases(self):
        row = p.analyse(Flight(), usable_s=1.5)
        json.dumps(row, allow_nan=False)
        e = row['energy']
        self.assertAlmostEqual(e['duration_s'], 10.5)
        self.assertAlmostEqual(sum(e['components_wh'].values()), e['total_wh'], places=6)
        self.assertAlmostEqual(sum(q['wh'] for q in e['phases'].values()), e['total_wh'], places=6)
        self.assertAlmostEqual(e['mission_wh_per_usable_minute'], e['total_wh']*40, places=5)
        self.assertAlmostEqual(e['phases']['survey']['s'], 3.)
        self.assertEqual(e['response']['clipped_tail_s'], 0)
        self.assertGreater(e['components_wh']['battery_loss'], 0)
        self.assertGreater(e['battery']['peak_temperature_c'], 20)
        self.assertIsNone(p.analyse(Flight())['energy']['mission_wh_per_usable_minute'])

    def test_discharge_and_return_sensitivity(self):
        pack = p.Battery(nominal_wh=.08)
        a = p.analyse(Flight(), battery=pack)['energy']
        b = p.analyse(Flight(), battery=pack, ambient_c=-5, cycles=100)['energy']
        self.assertGreater(a['capacity_wh'], b['capacity_wh'])
        self.assertGreater(a['battery']['unmet_wh'], 0)
        self.assertEqual(b['battery']['remaining_wh'], 0)
        self.assertTrue(b['observation_budget_at_survey_end']['below_return_allowance'])
        self.assertLessEqual(b['battery']['reserve_crossed_s'], a['battery']['reserve_crossed_s'])

    def test_measured_history_interpolates_without_extrapolation(self):
        pack = p.Battery(capacity_history=((10,50.),(30,40.)))
        self.assertEqual(p.capacity(pack,20,20),45.)
        with self.assertRaises(ValueError):
            p.capacity(pack,31,20)
        with self.assertRaises(ValueError):
            p.capacity(replace(pack, capacity_history=((1, 4), (1, 3))), 1, 20)

    def test_servo_mixing_and_measured_output_preference(self):
        f = Flight()
        t = f.topics['actuator_motors'].data['timestamp']*1.e-6
        f.add('actuator_outputs_sim', t, **{f'output[{i}]': np.ones_like(t) for i in range(4)})
        e = p.analyse(f)['energy']
        self.assertEqual(e['control_source'], 'actuator_outputs_sim')
        self.assertEqual(e['response']['clipped_tail_s'], 10.5)
        self.assertGreater(e['response']['rms_normalized_tail_lag'], 0.)

    def test_px4_nan_is_disarm_only_for_motor_commands(self):
        f = Flight()
        f.topics['actuator_motors'].data['control[0]'][:101] = np.nan
        energy = p.analyse(f)['energy']
        self.assertAlmostEqual(energy['motor_disarm_signal_s'], 1.)
        self.assertLess(energy['total_wh'], p.analyse(Flight())['energy']['total_wh'])
        f.topics['actuator_servos'].data['control[0]'][100] = np.nan
        self.assertIsNone(p.analyse(f)['energy'])


class Evidence(unittest.TestCase):
    def test_missing_and_parameter_integrity(self):
        log = Flight()
        self.assertEqual(p.analyse(log, expected_params=p.SIH_DEFAULTS)['parameter_mismatches'], [])
        log.initial_parameters['SIH_MASS'] = .31
        row = p.analyse(log, expected_params=p.SIH_DEFAULTS)
        self.assertEqual(row['evidence'],'partial')
        self.assertEqual(row['parameter_mismatches'], ['SIH_MASS'])
        log.changed_parameters = [(100, 'SIH_KDV', log.initial_parameters['SIH_KDV'])]
        self.assertNotIn('SIH parameters changed in flight', p.analyse(log)['missing'])
        log.changed_parameters += [(120, 'SIH_KDV', .4), (130, 'SIH_KDV', log.initial_parameters['SIH_KDV'])]
        self.assertIn('SIH parameters changed in flight', p.analyse(log)['missing'])
        with TemporaryDirectory() as d:
            self.assertEqual(p.analyse(Path(d))['evidence'], 'missing')
            self.assertEqual(p.analyse(Path(d)/'missing.ulg')['evidence'], 'missing')
            corrupt = Path(d)/'broken.ulg'
            corrupt.write_bytes(b'Not a ULog file')
            self.assertEqual(p.analyse(corrupt)['evidence'], 'missing')

    def test_missing_evidence_preserves_independent_domains(self):
        log = Flight()
        del log.topics['actuator_motors']
        result = p.analyse(log)
        self.assertIsNone(result['energy'])
        self.assertIsNotNone(result['landing'])
        self.assertEqual(result['evidence'], 'partial')
        log = Flight()
        del log.topics['vehicle_attitude_groundtruth']
        result = p.analyse(log)
        self.assertIsNotNone(result['energy'])
        self.assertIsNone(result['landing'])
        self.assertEqual(result['evidence'], 'partial')

    def test_incomplete_or_corrupt_flights_are_identified(self):
        log = Flight()
        log.dropouts = [1]
        self.assertEqual(p.analyse(log)['evidence'], 'partial')
        log = Flight()
        log.topics['vehicle_status'].data['arming_state'][:] = 1
        self.assertIsNone(p.analyse(log)['energy'])
        log = Flight()
        log.topics['actuator_motors'].data['control[0]'][100] = np.inf
        self.assertIsNone(p.analyse(log)['energy'])
        log = Flight()
        log.topics['vehicle_local_position_groundtruth'].data['timestamp'][450] = 0
        self.assertIsNone(p.analyse(log)['landing'])


if __name__ == '__main__':
    unittest.main()
