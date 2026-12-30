"""Independent command, setpoint, position and timing checks without PX4."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from vertical_report import report


class VerticalReport(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.work=Path(temp.name)
        self.points=[dict(east_m=6.7,north_m=41.5+14*t,altitude_amsl_m=530+offset,
                          monotonic_s=t+100.,elapsed_s=t,offset_m=offset)
                     for t,offset in ((20.,-4.5),(65.,4.5))]
        self.commands=[]
        self.truth=dict(timestamp=[],alt=[],lat=[],lon=[])
        self.px4=dict(timestamp=[],altitude=[],equivalent_airspeed=[])
        topics={'fixed_wing_longitudinal_setpoint':self.px4,
                'vehicle_global_position_groundtruth':self.truth}
        self.log=SimpleNamespace(get_dataset=lambda name:SimpleNamespace(data=topics[name]))
        for i in range(190,721):
            elapsed=i/10
            stamp=100_000_000+i*100_000
            age=elapsed-(20 if i<650 else 65)
            sign=1 if i<650 else -1
            action=('CLIMB' if sign==1 else 'DESCEND') if 0<=age<3 else None
            target=530.+sign*1.5 if action else 530.
            self.commands.append(dict(bridge='ACTIVE',sent_s=stamp/1e6,
                                      feedback=dict(vertical_action=action),
                                      command=dict(state='AVOID' if action else 'FOLLOW',
                                                   altitude=target,eas=13.)))
            self.px4['timestamp'].append(stamp+20_000)
            self.px4['altitude'].append(target)
            self.px4['equivalent_airspeed'].append(13.)
            self.truth['timestamp'].append(stamp)
            self.truth['alt'].append(530.+sign*max(0.,3.-abs(age-3.))*.4)
            self.truth['lat'].append(47.397742+14*elapsed/111180.)
            self.truth['lon'].append(8.545594)

    def run_check(self):
        (self.work/'obstacles.json').write_text(json.dumps(self.points))
        (self.work/'sortie.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in self.commands))
        return report(self.work,self.log)

    def test_two_directions_and_simultaneous_separation(self):
        result=self.run_check()
        json.dumps(result,allow_nan=False)
        up,down=result['encounters']
        self.assertEqual(up['action'],'CLIMB')
        self.assertEqual(down['action'],'DESCEND')
        for row,sign in ((up,1),(down,-1)):
            self.assertAlmostEqual(row['horizontal_at_pass_m'],6.7,places=1)
            self.assertAlmostEqual(row['vertical_at_pass_m'],5.7,places=1)
            self.assertEqual(row['px4_altitude_change_m'],sign*1.5)
            self.assertAlmostEqual(row['sih_altitude_change_at_pass_m'],sign*1.2,places=1)
            self.assertLess(row['nearest_vertical_m'],5.)
            self.assertGreater(row['nearest_slant_m'],row['nearest_horizontal_m'])

    def test_tag_without_px4_change_fails(self):
        self.px4['altitude']=[530.]*len(self.px4['altitude'])
        with self.assertRaisesRegex(ValueError,'matching PX4 CLIMB'):
            self.run_check()

    def test_tag_without_correct_timing_fails(self):
        for r in self.commands:
            if r['sent_s']>=165.:
                r['feedback']['vertical_action']=None
        with self.assertRaisesRegex(ValueError,'Missing DESCEND'):
            self.run_check()

    def test_px4_change_without_response_fails(self):
        self.truth['alt']=[530.]*len(self.truth['alt'])
        with self.assertRaisesRegex(ValueError,'SIH altitude response'):
            self.run_check()

    def test_speed_increase_fails(self):
        self.commands[10]['command']['eas']=13.01
        with self.assertRaisesRegex(ValueError,'increased speed'):
            self.run_check()

    def test_padded_clearance_applies_after_pass_too(self):
        self.points[0]['east_m']=3.9
        # A later sample at this latitude intersects both padded dimensions.
        self.truth['lat'][-1]=self.truth['lat'][40]
        with self.assertRaisesRegex(ValueError,'padded aircraft volume'):
            self.run_check()

    def test_truth_gap_fails(self):
        for data in self.truth.values():
            del data[35:42]
        with self.assertRaisesRegex(ValueError,'Incomplete vehicle_global'):
            self.run_check()

    def test_missing_reflector_fails(self):
        self.points.pop()
        with self.assertRaisesRegex(ValueError,'two vertical'):
            self.run_check()


if __name__=='__main__':
    unittest.main()
