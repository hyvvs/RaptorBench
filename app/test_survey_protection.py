"""Synthetic regression checks. No serial port or camera is opened."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import json
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import station, survey, survey_session as ss
    from .survey_pace import Pace, Sample
    from .test_area_guard import ag, sl, Mixed, plan
else:
    import station, survey, survey_session as ss
    from survey_pace import Pace, Sample
    from test_area_guard import ag, sl, Mixed, plan


class Protections(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name).resolve()
        model = SimpleNamespace(path=root/"mock.pt", digest="fixture", class_id=14, label="eagle")
        self.cfg = station.Settings(0, model.path, selection=model, calibration=root/"pair.json",
                                    minimum=1., desired=3.)
        path = root/"study.plan"
        path.write_text(json.dumps(plan()))
        self.job = ss.Session(self.cfg, "unused", 13, path, root, warning_m=1.5, margin_m=2)
        for module in (ss, sl, ag):
            clock = patch.object(module, "time", SimpleNamespace(monotonic=lambda: 1.))
            clock.start()
            self.addCleanup(clock.stop)
        wire = Mixed()
        link = sl.Link(wire, 13, self.job.stop)
        link.area_guard = self.job.boundary
        wire.telemetry()
        while wire.in_waiting:
            link.pump()
        link.inspect(path)
        self.job.boundary.approve(link, self.job.boundary_token())
        self.job.link = Mock(pacing=True, leg=2, seen=link.seen, fence_breached=False)
        self.job.link.conditions.return_value = 2
        self.job.link.fresh.side_effect = link.fresh
        reading = SimpleNamespace(state="observed", nearest_m=2., message="fixture")
        for at in (.8, .9, 1.):
            self.job.scene.update(at, reading, 1.)
        self.job.scene_permission = self.job.scene.require(1.)

    def sample(self, i):
        row = dict(frame=i, segment=1, track_id=5, count=1, state="tracking", range_m=2.,
                   near_m=1.85, far_m=2.15, detector_sha256="fixture", detector_class_id=14,
                   detection_score=.95, stereo_matches=8, stereo_score=.99, x1=50, x2=140,
                   y1=25, y2=80)
        return Sample(i/4, 192, 96, row)

    def primed(self):
        pace = Pace(self.cfg, 11., 15., .3)
        for i in range(5):
            pace.observe(self.sample(i), i/4)
        return pace

    def test_bad_profile_clears_previous_detector_and_path(self):
        entry = ["", Mock()]
        target = Mock()
        for bad in (ValueError("broken JSON"), replace(self.cfg, selection=None)):
            with patch.object(station, "read_profile", side_effect=[self.cfg, bad]):
                survey._camera_choice("valid.json", entry, target)
                self.assertEqual(entry[0], "valid.json")
                with self.assertRaises(ValueError):
                    survey._camera_choice("bad.json", entry, target)
            self.assertEqual(entry[0], "")
            entry[1].set.assert_called_with("Choose…")
            self.assertNotIn("eagle", target.set.call_args.args[0])

    def test_legacy_allows_review_but_blocks_both_session_actions_and_final_transmission(self):
        root = self.job.path.parent
        path = root/"map.json"
        path.write_text('{"margin_m":2,"exclusions":[]}')
        job = ss.Session(self.cfg, "unused", 13, path, root, warning_m=1.5)
        wire = Mixed()
        job.link = sl.Link(wire, 13, job.stop)
        job.link.inhibit_check = job._before_send
        wire.telemetry()
        while wire.in_waiting:
            job.link.pump()
        job._handle("read", ())
        signature = job.link.plan.signature
        self.assertTrue(signature)
        job.capture(1., 192, 96, self.sample(4).row)
        for check in (job.boundary_token, job._before_send,
                      lambda: job._handle("start", (signature, 0, 0)),
                      lambda: job._handle("pace", (11.,15.,.3,(1,5),0,0))):
            with self.assertRaisesRegex(ValueError, "recording and review only"):
                check()
        self.assertFalse(job.link.pacing)
        self.assertFalse(wire.commands)

    def test_log_fault_survives_reset_and_reapproval_but_return_is_available(self):
        job = self.job
        job.capture(1., 192, 96, self.sample(4).row)
        self.assertTrue(job.ready())
        job.event_file = Mock()
        job.event_file.flush.side_effect = OSError("disk full")
        job.note("trigger")
        self.assertTrue(job.log_failed.is_set())
        with self.assertRaisesRegex(ValueError, "log failed"):
            job.clear_operator_stop()
        with self.assertRaisesRegex(ValueError, "log failed"):
            job._handle("reset", ())
        self.assertTrue(job.block.is_set())
        job.block.clear()  # Even a direct clear cannot remove the fault.
        job.reset.clear()
        job.capture(1., 192, 96, self.sample(5).row)
        self.assertFalse(job.ready())
        for operation in ("start", "pace"):
            with self.assertRaises(ValueError):
                job._handle(operation, ())
        job.link.start.assert_not_called()
        job.link.enable.assert_not_called()
        job._handle("return", ())
        job.link.return_home.assert_called_once()

    def test_frame_arriving_during_log_vetoes_speed(self):
        job = self.job
        job.pace = self.primed()
        job.latest = job.pace.window[-1]
        def late_frame(message):
            if message.startswith("Range "):
                job.capture(1., 192, 96, dict(self.sample(5).row, state="lost"))
        with patch.object(job, "note", side_effect=late_frame):
            job._tick()
        self.assertEqual(job.latest.row["state"], "lost")
        job.link.airspeed.assert_not_called()
        self.assertIsNone(job.pace)
        self.assertFalse(job.link.pacing)

    def test_overflow_at_final_veto_blocks_speed(self):
        job = self.job
        job.pace = self.primed()
        job.latest = job.pace.window[-1]
        job._before_send()
        job.overflow = True
        with self.assertRaisesRegex(ValueError, "Unreviewed"):
            job._before_send()

    def test_unconfirmed_speed_is_never_repeated(self):
        for status in ("unchanged", "wrong direction", "too little", "stale", "missing"):
            with self.subTest(status=status):
                pace = self.primed()
                first = pace.request(1., 13., measured_at=1.)
                self.assertLess(first, 13.)
                actual = {"unchanged": 13., "wrong direction": 13.1, "too little": 12.99}.get(status, first)
                for i in range(5, 29):
                    now = i/4
                    pace.observe(self.sample(i), now)
                    at = {"stale": 1., "missing": None}.get(status, now)
                    if now < 7:
                        self.assertIsNone(pace.request(now, actual, measured_at=at))
                    else:
                        with self.assertRaisesRegex(ValueError, "not been confirmed"):
                            pace.request(now, actual, measured_at=at)

    def test_fresh_speed_response_allows_existing_interval(self):
        pace = self.primed()
        first = pace.request(1., 13., measured_at=1.)
        for i in range(5, 13):
            now = i/4
            pace.observe(self.sample(i), now)
            result = pace.request(now, first, measured_at=now)
            if now < 3:
                self.assertIsNone(result)
        self.assertIsNotNone(result)
