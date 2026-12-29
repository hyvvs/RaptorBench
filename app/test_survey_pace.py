"""Synthetic camera data. Values below are test fixtures, not flight settings."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace
import json
import unittest
from unittest.mock import patch, Mock

import numpy as np
if __package__:
    from . import station, stereo, perception, calibrate_pair, survey_pace as sp
    from .model_catalog import Selection, file_digest
    from .test_station import FakeCapture, detection
    from .test_area_guard import Mixed, plan as study_plan, ag, rb
    from . import survey_session as ss, survey_link as sl
else:
    import station, stereo, perception, calibrate_pair, survey_pace as sp
    from model_catalog import Selection, file_digest
    from test_station import FakeCapture, detection
    from test_area_guard import Mixed, plan as study_plan, ag, rb
    import survey_session as ss, survey_link as sl


class PaceTests(unittest.TestCase):
    def setUp(self):
        temp=TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name).resolve()
        model=self.root/"test.pt"
        model.write_bytes(b"fixture")
        sel=Selection(model,file_digest(model),"detect",14,"golden_eagle")
        self.cfg=station.Settings(0,model,selection=sel,calibration=self.root/"pair.json",minimum=1.,desired=3.)
        self.pace=sp.Pace(self.cfg,11,15,.3)

    def sample(self,i,gap=2.,**updates):
        row=dict(frame=i,segment=1,track_id=5,count=1,state="tracking",range_m=gap,
                 near_m=gap-.15,far_m=gap+.15,detector_sha256=self.cfg.selection.digest,
                 detector_class_id=14,detection_score=.95,stereo_matches=8,stereo_score=.99,
                 x1=50,x2=140,y1=25,y2=80)
        row.update(updates)
        return sp.Sample(.25*i,192,96,row)

    def decide(self, values, speed=13):
        for i,v in enumerate(values):
            self.pace.observe(self.sample(i,v),.25*i)
        return self.pace.request(.25*(len(values)-1),speed)

    def test_slow_inside_goal(self):
        self.assertAlmostEqual(self.decide([2.]*5),12.915)

    def test_open_gap_respects_step_and_ceiling(self):
        self.assertEqual(self.decide([4.,4.,5.,6.,7.],14.9),15)
        self.assertIsNone(self.pace.request(1.2,15))

    def test_closing_no_acceleration(self):
        self.assertIsNone(self.decide([8.,7.,6.,5.,4.]))

    def test_deadband(self):
        self.assertIsNone(self.decide([3.]*5))

    def test_too_little_history(self):
        self.assertIsNone(self.decide([2.]*4))

    def test_unreliable_measurement_fails(self):
        for args in [dict(count=2),dict(state='ambiguous'),dict(near_m=1),dict(range_m=float('nan')),
                     dict(detector_sha256="changed"),dict(detector_class_id=15),dict(stereo_matches=0),
                     dict(x2=192),dict(y2=26),dict(stereo_score=.89),dict(detection_score=.79),
                     dict(far_m=10),dict(track_id=None),dict(near_m=None)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                self.sample(0,**args).check(self.cfg,0)

    def test_track_changes_and_delays(self):
        self.pace.observe(self.sample(0),0)
        for sample,now in [(self.sample(1,track_id=6),.25),(self.sample(1,segment=2),.25),
                           (self.sample(2),.5),(self.sample(1),2.),(self.sample(0),0.)]:
            with self.assertRaises(ValueError):
                self.pace.observe(sample,now)

    def test_limits_and_source(self):
        for cfg in [replace(self.cfg,source=Path("clip.avi")),replace(self.cfg,calibration=None),
                    replace(self.cfg,desired=None),replace(self.cfg,minimum=None)]:
            with self.assertRaises(ValueError):
                sp.validate_profile(cfg)
        for args in [(14,14,.2),(13,14,0),(13,14,1.1),(12,14,float("inf"))]:
            with self.assertRaises(ValueError):
                sp.Pace(self.cfg,*args)

    def test_recorded_file_cannot_feed_live_callback(self):
        cam=FakeCapture([np.zeros((96,192,3),np.uint8)],None)
        cam.is_live=False
        hook=Mock()
        with patch.object(station,'Capture',return_value=cam):
            station.process_stream(station.Settings(Path('video.avi')),Event(),Event(),
                                   lambda image,row:None,live_sample=hook)
        hook.assert_not_called()

    def test_stereo_to_serial_and_loss(self):
        path=self.root/'study.plan'
        path.write_text(json.dumps(study_plan()))
        s=ss.Session(self.cfg,'unused',13,path,self.root,warning_m=1.5,margin_m=2)
        wire=Mixed()
        s.link=sl.Link(wire,13,s.stop,s.note)
        s.link.area_guard=s.boundary
        s.link.inhibit_check=s._before_send
        def telemetry(**kw):
            wire.telemetry(stamp=int(1000*wire.now),**kw)
            while wire.in_waiting:
                s.link.pump()
        clock=SimpleNamespace(monotonic=lambda:wire.now)
        with patch.object(sl,'time',clock),patch.object(ss,'time',clock), \
                patch.object(ag,'time',clock),patch.object(rb,'time',clock):
            telemetry()
            plan=s.link.inspect(path)
            good=SimpleNamespace(state="observed",message="test samples",nearest_m=2.)
            for shift in [.1,.05,0]:
                s.scene.update(wire.now-shift,good,wire.now)
            s.capture(wire.now,192,96,self.sample(0).row)
            wire.armed=True
            telemetry()
            s._handle("start",(plan.signature,s.scene.require(wire.now),s.boundary_token()))
            telemetry(airborne=True,seq=2)
            s.capture(wire.now,192,96,self.sample(0).row)
            s.scene.update(wire.now,good,wire.now)
            s._handle("pace",(11.,15.,.4,(1,5),s.scene.require(wire.now),s.boundary_token()))
            # Known disparity and mock detector. Use the actual matching, measurement,
            # gating, range controller and MAVLink encoding/ACK path.
            rig=stereo.Rig(192,96,500.,.08,1,55,.5,True,True,"left_right")
            left=np.random.default_rng(42).integers(0,255,(96,192,3),dtype=np.uint8)
            pair=np.hstack([left,np.roll(left,-20,axis=1)])
            cam=FakeCapture([pair]*6,s.cfg.output)
            model=Mock(task="detect",names={14:"golden_eagle"},predictor=None)
            model.track.side_effect=[detection(5)]*5+[detection(None)]
            def consume(_,w,h,row):
                wire.now+=.24
                telemetry(airborne=True,seq=2)
                s.scene.update(wire.now,good,wire.now)
                s.capture(wire.now,w,h,row)
                s._tick()
            with patch.object(perception,'_load_models',return_value=(model,None)), \
                    patch.object(station,'Capture',return_value=cam), \
                    patch.object(calibrate_pair,'load_rig',return_value=rig):
                station.process_stream(s.cfg,Event(),Event(),lambda *args:None,live_sample=consume)
            self.assertEqual([m.command for m in wire.commands],[262,178])
            self.assertTrue(14.6 <= wire.commands[-1].param2 < 15)
            self.assertIsNone(s.pace)
            self.assertFalse(s.link.pacing)
            self.assertTrue((s.cfg.output/'observations.csv').exists())
            s.capture(wire.now,192,96,self.sample(6).row)
            s._tick()
            self.assertEqual(len(wire.commands),2)

if __name__=="__main__":
    unittest.main()
