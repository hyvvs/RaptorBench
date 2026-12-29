"""Simulated stereo archives for a separate camera, with no devices."""
import csv
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import framing_live as fl, identity_guard, bird_stream
else:
    import framing_live as fl, identity_guard, bird_stream


class SecondaryRecorder(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.positions = self.root/"stereo_positions.csv"
        self.checks = self.root/"association.csv"
        self.position_fields = bird_stream._COLUMNS
        self.image_fields = identity_guard.FIELDS
        for path,fields in ((self.positions,self.position_fields),(self.checks,self.image_fields)):
            with path.open("w",newline="") as out:
                csv.writer(out).writerow(fields)
        self.time = 10.
        clock = patch.object(fl.time,"monotonic",side_effect=lambda:self.time)
        clock.start()
        self.addCleanup(clock.stop)
        self.limits = fl.Limits(30.,-10.,15.,20.)

    def open(self,limits=None):
        self.feed = fl.Recorder(self.root,limits or self.limits,separate=True)
        self.addCleanup(self.feed.close)

    def send(self,index,*,stamp=None,image=None,position=None,omit_image=False):
        stamp = self.time if stamp is None else stamp
        common = dict(frame=index,capture_s=stamp,generation=0,state="tracking",segment=1,track_id=4)
        visual = dict(common,encounter=2,decision="continuous") | (image or {})
        point = dict(common,forward_m=5.,right_m=5.,down_m=-5.,range_m=math.sqrt(75),
                     near_m=8.,far_m=9.) | (position or {})
        with self.positions.open("a",newline="") as out:
            csv.DictWriter(out,fieldnames=self.position_fields).writerow(point)
        if not omit_image:
            with self.checks.open("a",newline="") as out:
                csv.DictWriter(out,fieldnames=self.image_fields).writerow(visual)
        return self.feed.poll()

    def test_confirm_separate_camera_and_active_recording(self):
        with self.assertRaisesRegex(ValueError,"separate"):
            fl.Recorder(self.root,self.limits)
        (self.root/"manifest.json").write_text("{}")
        with self.assertRaisesRegex(ValueError,"live"):
            fl.Recorder(self.root,self.limits,separate=True)
        self.assertFalse(list(self.root.glob("recorder_aim_*")))

    def test_limits_and_vector_rate(self):
        self.open()
        self.assertEqual(self.send(0)["reason"],"acquiring")
        last = (0.,0.)
        for frame in range(1,26):
            self.time += .1
            event = self.send(frame)
            self.assertTrue(event["valid"])
            self.assertEqual(event["valid_until_s"],self.time+fl.MAX_AGE)
            now = event["yaw_deg"],event["pitch_deg"]
            self.assertLessEqual(math.dist(now,last),2.00001)
            self.assertTrue(0 < now[0] <= 30. and 0 < now[1] <= 15.)
            last = now
        self.assertEqual(last,(30.,15.))
        self.assertIsNone(self.feed.poll())
        self.time += .26
        self.assertEqual(self.feed.poll()["reason"],"no_fresh_pair")
        self.feed.close()
        rows = [json.loads(row) for row in self.feed.path.read_text().splitlines()]
        self.assertEqual([r["seq"] for r in rows],list(range(1,29)))
        self.assertEqual(rows[-1]["reason"],"stopped")
        self.assertIsNone(rows[-1]["yaw_deg"])
        self.assertIsNone(rows[-1]["pitch_deg"])

    def test_abstain_without_fresh_coherent_pair(self):
        self.open()
        self.assertEqual(self.send(0,stamp=9.9)["reason"],"stale_or_future")
        self.assertEqual(self.send(1,stamp=10.4)["reason"],"stale_or_future")
        self.assertEqual(self.send(2,image={"state":"ambiguous"})["reason"],"unconfirmed")
        self.assertEqual(self.send(3,image={"decision":"minimum_crossing"})["reason"],"unconfirmed")
        self.assertEqual(self.send(4,image={"track_id":3})["reason"],"unconfirmed")
        self.assertEqual(self.send(5,position={"forward_m":-1})["reason"],"invalid_position")
        self.assertEqual(self.send(6,position={"range_m":"nan"})["reason"],"invalid_position")
        self.assertEqual(self.send(7,position={"right_m":""})["reason"],"invalid_record")
        self.assertEqual(self.send(8,position={"down_m":"nan"})["reason"],"invalid_position")
        self.assertFalse(any(json.loads(row)["valid"] for row in self.feed.path.read_text().splitlines()))

    def test_image_loss_and_session_end(self):
        self.open(fl.Limits(60,-55,60,1200))
        self.send(0)
        self.time += .1
        event = self.send(1,position={"right_m":-5.,"down_m":5.})
        self.assertAlmostEqual(event["yaw_deg"],-45.)
        self.assertAlmostEqual(event["pitch_deg"],-35.26438968)
        self.time += .05
        self.assertEqual(self.send(2,image={"encounter":3})["reason"],"acquiring")
        self.time += .1
        self.assertEqual(self.send(4)["reason"],"acquiring")
        self.time += .1
        self.assertIsNone(self.send(5,omit_image=True))
        self.time += .2
        self.assertFalse(self.feed.poll()["valid"])
        (self.root/"manifest.json").write_text("{}")
        self.assertEqual(self.feed.poll()["reason"],"survey_finished")
        self.assertTrue(self.feed.output.closed)

    def test_no_replay_after_gap_and_stale_measurement_expires_early(self):
        self.open()
        self.send(0)
        self.time += .32
        event = self.send(1,stamp=10.1)
        self.assertTrue(event["valid"])
        self.time = 10.36
        self.assertEqual(self.feed.poll()["reason"],"no_fresh_pair")
        self.time = 12.
        self.assertEqual(self.send(2)["reason"],"acquiring")
        self.assertEqual(self.send(1)["reason"],"out_of_order")

    def test_limit_errors(self):
        for inputs in ((0,-5,5,10),(10,1,2,20),(10,-2,-1,20),(10,0,0,15),(10,-10,5,0),
                       (20,-20,20,float("inf")),(30,-10,float("nan"),10)):
            with self.assertRaises(ValueError):
                fl.Limits(*inputs)


if __name__ == "__main__":
    unittest.main()
