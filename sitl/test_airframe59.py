"""Physical identities and conservative failure cases of the offline 5.9 screen."""
import copy
from dataclasses import replace
import math
from pathlib import Path
import unittest

if __package__:
    from . import airframe59 as a
else:
    import airframe59 as a


class Airframe(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = a.review56.read(a.parts55.CATALOG)
        cls.profile = a.review56.read(a.PROFILE)
        cls.audit = a.review56.read(a.review56.ARCHIVE)
        cls.model = a.aircraft(cls.catalog, cls.profile['airframes'][0], cls.profile['tail_chord_m'])

    def point(self, speed=18, bank=0, **updates):
        return a.point(dict(self.model, **updates), self.profile, self.profile['polar'][0], speed, bank)

    def trip(self, wind=None, model=None, **changes):
        config = dict(self.profile, **changes)
        return a.mission(self.model if model is None else model, config,
                         self.profile['winds'][0] if wind is None else wind, 18,
                         self.point(), self.point(bank=config['bank_deg']))

    def test_published_comparison(self):
        result = a.compare(self.profile, self.catalog, self.audit)
        self.assertEqual(result, a.review56.read(Path(__file__).with_name('screen59.json')))
        self.assertEqual(result['survey_speed_records'], 37)
        self.assertEqual(len(result['rows']), 8)
        self.assertEqual([r['logged_max_below'] for r in result['rows'][:2]], [17, 37])

    def test_level_loads_balance_vertical_force_and_pitch_moment(self):
        cg = self.model['cg_x_m']
        wing, tail = self.model['surfaces'].values()
        share = tail[0]*math.cos(math.radians(40.))
        self.assertAlmostEqual(wing[0]+share, 1)
        self.assertAlmostEqual(wing[0]*(.025-cg)+share*(-.40-cg), 0)
        self.assertAlmostEqual(self.model['mass_kg'], 2.48)

    def test_bank_increases_load_and_drag(self):
        bank = 30
        level, turn = self.point(), self.point(bank=bank)
        self.assertGreater(turn['drag_n'], level['drag_n'])
        self.assertGreater(turn['pack_w'], level['pack_w'])
        ratio = math.cos(math.radians(bank))**-.5
        polar = self.profile['polar'][0]
        self.assertAlmostEqual(ratio, a.lift_floor(self.model, polar, bank)/a.lift_floor(self.model, polar, 0))

    def test_tail_angle_changes_panel_area_and_drag(self):
        entry = copy.deepcopy(self.profile['airframes'][0])
        entry['geometry']['tail_cant_deg'] = 50
        model = a.aircraft(self.catalog, entry, self.profile['tail_chord_m'])
        self.assertGreater(model['surfaces']['tail'][1], self.model['surfaces']['tail'][1])
        self.assertGreater(self.point(**model)['drag_n'], self.point()['drag_n'])

    def test_propulsion_and_power_limits_are_independent(self):
        self.assertIn('unknown_thrust', self.point(33)['issues'])
        polar = self.profile['polar'][0]
        for changes, cause in [({'motor_input_limit_w': 10}, 'motor_power'),
                               ({'pack_current_limit_a': 1}, 'pack_current'),
                               ({'max_thrust_by_tas': [[10, 0], [30, 0]]}, 'thrust')]:
            point = a.point(self.model, dict(self.profile, **changes), polar, 18, 0)
            self.assertIn(cause, point['issues'])
        self.assertIn('wing_lift', self.point(12)['issues'])
        point = a.point(self.model, self.profile, dict(polar, tail_cl_limit=.01), 18, 0)
        self.assertIn('tail_lift', point['issues'])

    def test_thrust_table_interpolates_without_extrapolation(self):
        curve = [[5, 6], [10, 5], [20, 2]]
        self.assertEqual(a.thrust(curve, 10), 5)
        self.assertAlmostEqual(a.thrust(curve, 15), 3.5)
        self.assertIsNone(a.thrust(curve, 0))
        self.assertIsNone(a.thrust(curve, 21))

    def test_voltage_loss_and_power_balance(self):
        for resistance in (0, 1e-12, .052):
            pack = replace(self.model['pack'], resistance_ohm=resistance)
            p = self.point(pack=pack)
            self.assertAlmostEqual(p['pack_w'], p['motor_w']+self.model['electronics_w']
                                   +resistance*p['current_a']**2)
        failed = self.point(pack=replace(self.model['pack'], resistance_ohm=1))
        self.assertIsNone(failed['pack_w'])
        self.assertIn('voltage_sag', failed['issues'])

    def test_wind_reversal_preserves_symmetric_round_trip_cost(self):
        still = self.trip()
        wind = self.profile['winds'][1]
        first = self.trip(wind)
        reverse = self.trip(dict(wind, outbound_tail_mps=-wind['outbound_tail_mps']))
        self.assertAlmostEqual(first['return_wh'], reverse['outbound_wh'])
        self.assertAlmostEqual(first['transit_wh'], reverse['transit_wh'])
        self.assertLess(first['survey_min'], still['survey_min'])
        self.assertGreater(first['return_s'], first['outbound_s'])

    def test_accounting_uses_pack_loss_and_reserve_once(self):
        trip = self.trip()
        pack = self.model['pack']
        spent = (self.profile['launch_and_landing_wh']+trip['transit_wh']+
                 self.point(bank=25)['pack_w']*trip['survey_min']/60)
        self.assertAlmostEqual(spent, self.model['capacity_wh']*(pack.start_fraction-pack.reserve_fraction))
        exhausted = self.trip(launch_and_landing_wh=90)
        self.assertIsNone(exhausted['survey_min'])
        self.assertIn('energy', exhausted['issues'])

    def test_unreachable_route_and_excess_mass_give_no_duration(self):
        for tail, cross, issue in [(18, 0, 'return_wind'), (0, 18, 'crosswind'), (-18, 0, 'outbound_wind')]:
            trip = self.trip(dict(name='test', outbound_tail_mps=tail, cross_mps=cross))
            self.assertIn(issue, trip['issues'])
            self.assertIsNone(trip['survey_min'])
        for key in ('mass_ok', 'cg_ok'):
            self.assertIsNone(self.trip(model=dict(self.model, **{key: False}))['survey_min'])

    def test_colder_and_older_pack_reduce_endurance(self):
        c = dict(self.catalog, study=dict(self.catalog['study'], cycles=120, ambient_c=0))
        model = a.aircraft(c, self.profile['airframes'][0], self.profile['tail_chord_m'])
        self.assertLess(self.trip(model=model)['survey_min'], self.trip()['survey_min'])

    def test_reject_bad_version_numbers_and_duplicate_cases(self):
        for bad in [dict(schema='other'), dict(tas_mps=[True]), dict(bank_deg=float('nan')),
                    dict(max_thrust_by_tas=[[5, 1], [5, 2]]), dict(winds=self.profile['winds']*2)]:
            with self.assertRaises(ValueError):
                a.validate(dict(self.profile, **bad))

    def test_reject_mismatched_flight_evidence(self):
        changed = copy.deepcopy(self.audit)
        changed['trials']['follow56d'][0]['seed'] += 1
        with self.assertRaisesRegex(ValueError, 'seed'):
            a.compare(self.profile, self.catalog, changed)


if __name__ == '__main__':
    unittest.main()
