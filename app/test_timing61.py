"""Check geometry reuse and exact freshness boundaries with an in-memory wire."""
import unittest
from unittest.mock import patch
from threading import Event
from types import SimpleNamespace

if __package__:
    from . import test_flight_input as fi, survey_link
else:
    import test_flight_input as fi, survey_link


class Review(unittest.TestCase):
    def setUp(self):
        self.env=fi.PilotTests()
        self.env.setUp()
        self.addCleanup(self.env.doCleanups)
        self.addCleanup(self.env.tearDown)
        self.pilot=self.env.pilot

    def test_only_one_geometry_calculation_across_repeated_reviews(self):
        self.env.activate()
        area=self.pilot.area
        original=type(area).clearance
        calls=[]
        def record(region,point):
            calls.append(point)
            return original(region,point)
        with patch.object(type(area),'clearance',record):
            self.env.position(1100,10000001)
            self.env.attitude(1100)
            first=self.pilot.check(23,True)
            again=self.pilot.check(23,True)
            self.assertEqual(first,again)
            self.assertEqual(calls,[(1.0000001,2.)])
            # An excursion and return in the same read still invalidate the review.
            self.env.position(1150,10100000)
            self.env.position(1200,10000001)
            with self.assertRaises(ValueError):
                self.pilot.check(23,True)
            self.assertEqual(calls[-2:],[(1.01,2.),(1.0000001,2.)])

    def test_cached_geometry_cannot_mask_changed_health_or_plan(self):
        self.env.activate()
        token=self.pilot.guard.status.serial
        with patch.object(self.pilot.guard,'_fence_health',lambda:False):
            with self.assertRaisesRegex(ValueError,'geofence'):
                self.pilot.guard.require(self.pilot.link,token)
        self.assertGreater(self.pilot.guard.status.serial,token)
        self.env.path.write_bytes(self.env.path.read_bytes()+b' ')
        with self.assertRaisesRegex(ValueError,'file changed'):
            self.pilot.check(23,True)

    def test_fresh_through_350_ms_then_reject_one_ns_over(self):
        wire=survey_link.Link(self.env.wire,13,Event())
        packet=object()
        seen=22.205
        wire.seen['GLOBAL_POSITION_INT']=(seen,1,packet)
        def read(now):
            with patch.object(survey_link,'time',SimpleNamespace(monotonic=lambda:now)):
                return wire.fresh('GLOBAL_POSITION_INT',.35)
        self.assertIs(read(seen+.35),packet)
        with self.assertRaises(ValueError) as ctx:
            read(seen+.350000001)
        self.assertEqual(str(ctx.exception),
                         'Missing or stale GLOBAL_POSITION_INT. Check the dedicated MAVLink stream.')
        if hasattr(ctx.exception, 'add_note'):
            self.assertIn('Age 350000001 ns, limit 350000000 ns.', ctx.exception.__notes__)
        with self.assertRaisesRegex(ValueError,'clock reversal'):
            read(seen-.000000001)


if __name__=='__main__':
    unittest.main()
