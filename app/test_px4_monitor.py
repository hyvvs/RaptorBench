"""Integration with real MAVLink packet encoding, local pseudo-terminal and camera worker."""
import csv
import importlib.util
import math
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch, Mock

import numpy as np
if __package__:
    from . import px4_monitor as px, station, perception, flight_review as fr
    from .test_station import FakeCapture, detection
    from .model_catalog import Selection, file_digest
else:
    import px4_monitor as px
    import station, perception, flight_review as fr
    from test_station import FakeCapture, detection
    from model_catalog import Selection, file_digest

try:
    from pymavlink.dialects.v20 import common as c
    import serial
except ImportError:
    c=None


def packet(msg,system=4,comp=1,v1=False):
    return msg.pack(c.MAVLink(None,srcSystem=system,srcComponent=comp),force_mavlink1=v1)


def beat(*,autopilot=12,vehicle=1,armed=False,**options):
    return packet(c.MAVLink_heartbeat_message(vehicle,autopilot,128 if armed else 0,0,3,3),**options)


def pose(roll=15,pitch=-7,**options):
    return packet(c.MAVLink_attitude_message(4000,math.radians(roll),math.radians(pitch),0,0,0,0),**options)


def hud(ground=16,air=18,**options):
    return packet(c.MAVLink_vfr_hud_message(air,ground,150,0,31,0),**options)


@unittest.skipIf(c is None,"Install requirements-px4.txt for packet tests")
class TestPX4(unittest.TestCase):
    def setUp(self):
        self.m = px.Monitor()

    def test_fragmented_and_concatenated_mavlink_v1_v2(self):
        for v1 in (True,False):
            m=px.Monitor()
            payload=beat(v1=v1)+pose(v1=v1)+hud(v1=v1)
            m.ingest(payload[:6],1.)
            self.assertEqual(m.snapshot(1.05)["px4_link"],"waiting")
            m.ingest(payload[6:],1.1)
            row=m.snapshot(1.15)
            self.assertEqual((row["px4_link"],row["px4_system_id"],row["px4_armed"]),("receiving",4,0))
            self.assertEqual((row["px4_roll_deg"],row["px4_pitch_deg"]),(15,-7))
            self.assertEqual((row["px4_hud_ground_mps"],row["px4_hud_air_mps"]),(16,18))
            self.assertEqual(row["px4_hud_age_ms"],50.)
            self.assertIn("Disarmed",px.status_text(row))
            self.assertIsNone(m.parser.file)

    def test_reject_gcs_nonpx4_and_mixed_components(self):
        m=self.m
        m.ingest(hud()+beat(comp=2)+beat(vehicle=6)+beat(autopilot=3),1)
        self.assertEqual(m.snapshot(1.05)["px4_link"],"waiting")
        m.ingest(beat()+pose(comp=100)+hud(system=3),1.2)
        d=m.snapshot(1.3)
        self.assertIsNone(d["px4_hud_ground_mps"])
        self.assertIsNone(d["px4_roll_deg"])

    def test_bad_packet_then_recover(self):
        bad=bytearray(beat())
        bad[-2]^=64
        self.m.ingest(b"junk"+bad,1)
        self.assertEqual(self.m.snapshot(1)["px4_link"],"waiting")
        self.m.ingest(beat(armed=True),2)
        self.assertEqual(self.m.snapshot(2)["px4_armed"],1)

    def test_only_one_controller(self):
        self.m.ingest(beat()+hud()+beat(system=55),1)
        self.m.ingest(beat()+hud(),2)
        self.assertEqual(self.m.snapshot(2),px.empty("multiple_px4"))

    def test_independent_expiration_and_recovery(self):
        self.m.ingest(beat()+pose()+hud(),1)
        self.assertIsNone(self.m.snapshot(1.51)["px4_roll_deg"])
        self.assertEqual(self.m.snapshot(1.51)["px4_hud_ground_mps"],16)
        self.assertIsNone(self.m.snapshot(2.01)["px4_hud_ground_mps"])
        self.assertEqual(self.m.snapshot(4.01),px.empty("stale"))
        self.m.ingest(hud()+beat(),5)
        self.assertIsNone(self.m.snapshot(5)["px4_hud_ground_mps"])

    def test_no_future_samples_attached_after_inference(self):
        self.m.ingest(beat()+hud(),.1)
        self.m.ingest(hud(ground=25),.4)
        self.assertEqual(self.m.snapshot(.2)["px4_hud_ground_mps"],16)
        self.assertEqual(self.m.snapshot(.5)["px4_hud_ground_mps"],25)
        self.assertEqual(self.m.snapshot(.05),px.empty("waiting"))
        with self.assertRaises(ValueError):self.m.ingest(beat(),.15)

    def test_invalid_fields_and_zero(self):
        self.m.ingest(beat()+hud(0,0)+pose(),1)
        self.assertEqual(self.m.snapshot(1)["px4_hud_ground_mps"],0)
        self.m.ingest(hud(float("nan"),-1)+pose(pitch=-100),1.1)
        row=self.m.snapshot(1.1)
        self.assertIsNone(row["px4_hud_air_mps"])
        self.assertIsNone(row["px4_hud_ground_mps"])
        self.assertIsNone(row["px4_roll_deg"])

    def test_nonserial_input_rejected(self):
        with patch.object(px,"ports",return_value=["COM4"]):
            with self.assertRaises(ValueError):px.Receiver("udp:127.0.0.1:8888")

    def test_saved_video_cannot_receive_current_readings(self):
        camera=FakeCapture([np.zeros((144,256,3),np.uint8)],None)
        camera.is_live=False
        receiver=Mock()
        rows=[]
        with patch.object(station,"Capture",return_value=camera):
            station.process_stream(station.Settings(Path("record.avi")),threading.Event(),
                threading.Event(),lambda image,r:rows.append(r),receiver)
        receiver.snapshot.assert_not_called()
        self.assertEqual(rows[0]["px4_link"],"recorded_clip")

    @unittest.skipUnless(hasattr(os,"openpty"),"POSIX pseudo-terminal required")
    def test_usb_serial_to_frame_csv_and_review_no_return_bytes(self):
        import select
        master,slave=os.openpty()
        self.addCleanup(os.close,master)
        self.addCleanup(os.close,slave)
        device=os.ttyname(slave)
        with patch.object(px,"ports",return_value=[device]):
            receiver=px.Receiver(device)
        self.addCleanup(receiver.close)
        def until(test):
            end=time.monotonic()+3
            while time.monotonic()<end:
                if test():return
                time.sleep(.005)
            self.fail(f"Timeout: {receiver.problem}")
        until(lambda: receiver.snapshot()["px4_link"]=="waiting")
        os.write(master,beat()+pose()+hud())
        until(lambda: receiver.snapshot()["px4_hud_ground_mps"]==16)
        with tempfile.TemporaryDirectory() as work:
            folder=Path(work).resolve()
            model=folder/"species.pt"
            model.write_bytes(b"mock")
            choice=Selection(model,file_digest(model),"detect",14,"golden_eagle")
            cfg=station.Settings(0,detector=model,selection=choice,output=folder/"run")
            vision=Mock(task="detect",names={14:"golden_eagle"},predictor=None)
            vision.track.return_value=detection(4)
            fake=FakeCapture([np.zeros((128,200,3),np.uint8)],cfg.output)
            rows=[]
            with patch.object(station,"Capture",return_value=fake),patch.object(
                    perception,"_load_models",return_value=(vision,None)):
                station.process_stream(cfg,threading.Event(),threading.Event(),
                                       lambda frame,row:rows.append(row),receiver)
            row,=rows
            self.assertEqual(row["detector_label"],"golden_eagle")
            self.assertEqual(row["px4_hud_ground_mps"],16)
            self.assertEqual(row["px4_pitch_deg"],-7)
            self.assertEqual(row["px4_link"],"receiving")
            obs=cfg.output/"observations.csv"
            with obs.open() as stream:
                stored,=csv.DictReader(stream)
            self.assertEqual(float(stored["px4_hud_air_mps"]),18)
            self.assertFalse(any(k in stored for k in ("latitude","longitude","lon","lat","gps")))
            review=fr.build_report(obs,folder/"review")
            self.assertEqual(review["speed_source"],"usb_hud_unverified")
            self.assertEqual(review["matched"],1)
        self.assertEqual(select.select([master],[],[],.05)[0],[])
        receiver.close()
        self.assertFalse(receiver.alive)
        self.assertEqual(receiver.snapshot(),px.empty("off"))
        self.assertEqual(select.select([master],[],[],.05)[0],[])


if __name__=="__main__":
    unittest.main()
