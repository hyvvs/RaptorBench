"""Interruption tests for the pilot panel. No hardware connections."""
from threading import Event
from unittest.mock import patch
import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
import csv

import numpy as np
if __package__:
    from . import station
    from . import calibrate_pair
    from .scene_watch import SceneWatch
    from .scene_warning import Reading
    from .test_scene_warning import RIG, planes
    from .test_station import FakeCapture
    from .test_survey_link import Wire, sl, c
else:
    import station
    import calibrate_pair
    from scene_watch import SceneWatch
    from scene_warning import Reading
    from test_scene_warning import RIG, planes
    from test_station import FakeCapture
    from test_survey_link import Wire, sl, c


OBSERVED = Reading("observed","Samples only",8.)
ALERT = Reading("near","Near surface",4.)
UNKNOWN = Reading("unknown","Unreliable coverage")


class WatchTest(unittest.TestCase):
    def setUp(self):
        self.watch=SceneWatch(5.)

    def good(self, at=1):
        for i in range(3):
            t=at+i*.05
            self.watch.update(t,OBSERVED,t)
        return self.watch.require(at+.101)

    def test_limit_has_no_default(self):
        for limit in (None, float('nan'), float('inf'), -1, 0,True):
            with self.assertRaises(ValueError):
                SceneWatch(limit)

    def test_unavailable_until_stable(self):
        with self.assertRaises(ValueError):
            self.watch.require(0)
        for t in (1,1.1):
            self.assertFalse(self.watch.update(t,OBSERVED,t).usable)
        self.assertTrue(self.watch.update(1.2,OBSERVED,1.2).usable)

    def test_brief_hazard_aborts_existing_authorization(self):
        v=self.good()
        self.watch.update(1.15, ALERT, 1.16)
        self.watch.update(1.2, UNKNOWN, 1.21)
        resumed=self.good(1.3)
        self.assertNotEqual(v,resumed)
        self.assertEqual(self.watch.trip_since(v).state,"near")
        with self.assertRaisesRegex(ValueError,"New pilot"):
            self.watch.require(1.41,v)

    def test_blind_then_recovered(self):
        v=self.good()
        self.watch.update(1.2, UNKNOWN, 1.2)
        self.assertNotEqual(v,self.good(1.25))

    def test_stale_with_and_without_poll(self):
        v=self.good()
        self.assertFalse(self.watch.snapshot(1.51).usable)
        v2=self.good(2.)
        self.assertNotEqual(v2,v)
        self.assertNotEqual(v2,self.good(3.))

    def test_repeated_timestamps_late_data_clock_reversal(self):
        self.good()
        for start,end in ((1.1,1.1),(1.2,1.61),(2.,1.9),(float('nan'),2.),(2.,float('nan'))):
            self.assertFalse(self.watch.update(start,OBSERVED,end).usable)

    def test_defence_against_missing_or_contradictory_depth(self):
        self.good()
        for i,d in enumerate((None,5.,float("nan"),4.,-1.)):
            now=1.2+.05*i
            reading=Reading("observed","invalid test input",d)
            self.assertFalse(self.watch.update(now,reading,now).usable)

    def test_camera_is_independent_of_species_detection(self):
        # Plain camera preview. No detection, model or bird bbox involved.
        pairs=[np.hstack(planes()) for _ in range(3)]
        pairs.extend((np.hstack(planes(18)),np.zeros_like(pairs[0])))
        statuses=[]
        def picture(left,row):
            statuses.append(self.watch.snapshot(station.time.monotonic()).state)
            self.assertIsNone(row["range_m"])
        with patch.object(station,"Capture",return_value=FakeCapture(pairs,None)), \
                patch.object(calibrate_pair,"load_rig",return_value=RIG):
            station.process_stream(station.Settings(0,calibration="fixture"),Event(),Event(),
                                   picture,scene=self.watch)
        self.assertEqual(statuses,["waiting","waiting","observed","near","unknown"])

    def test_recorded_warning_is_joined_by_frame(self):
        with TemporaryDirectory() as directory:
            dest=Path(directory)/"capture"
            cam=FakeCapture([np.hstack(planes(18)),np.zeros((144,480,3),np.uint8)],dest)
            options=station.Settings(0,calibration="fixture",output=dest)
            with patch.object(station,"Capture",return_value=cam), \
                    patch.object(calibrate_pair,"load_rig",return_value=RIG):
                station.process_stream(options,Event(),Event(),lambda *_:None,scene=self.watch)
            with (dest/"forward.csv").open() as stream:
                rows=list(csv.DictReader(stream))
            self.assertEqual([(r["frame"],r["state"]) for r in rows],[("0","near"),("1","unknown")])
            self.assertLess(float(rows[0]["nearest_depth_bound_m"]),5)
            self.assertEqual(rows[1]["nearest_depth_bound_m"],"")

    def test_recorded_clip_rejected(self):
        with patch.object(calibrate_pair,'load_rig',return_value=RIG), \
                self.assertRaisesRegex(ValueError,"live calibrated"):
            station.process_stream(station.Settings("recorded.avi",calibration="fixture"),
                                   Event(), Event(), lambda *_:None, scene=self.watch)

    def test_warning_after_approval_vetoes_serial_write(self):
        wire=Wire()
        link=sl.Link(wire,13,Event())
        v=self.good()
        link.inhibit_check=lambda:self.watch.require(1.3,v)
        self.watch.update(1.2,ALERT,1.2)
        for command,par in [(c.MAV_CMD_DO_SET_STANDARD_MODE,c.MAV_STANDARD_MODE_MISSION),
                            (c.MAV_CMD_DO_CHANGE_SPEED,0)]:
            packet=c.MAVLink_command_long_message(13,1,command,0,par,0,0,0,0,0,0)
            with self.assertRaises(ValueError):
                link._send(packet)
        self.assertEqual(wire.sent,[])
