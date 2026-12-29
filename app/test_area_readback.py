"""Receive-only fence protocol checks with an isolated scripted MAVLink 2 peer."""
from struct import pack, unpack
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from .test_survey_link import Wire, sl, c
    from . import area_readback as rb
else:
    from test_survey_link import Wire, sl, c
    import area_readback as rb


def area():
    ring = ((1., 2.), (1.002, 2.), (1.002, 2.002), (1., 2.002))
    return SimpleNamespace(shapes=(
        SimpleNamespace(inclusion=True, points=ring, radius=None),
        SimpleNamespace(inclusion=False, points=((1.001, 2.001),), radius=25.)))


class FenceWire(Wire):
    def __init__(self):
        super().__init__()
        self.action = 3
        self.parameter_type = c.MAV_PARAM_TYPE_INT32
        self.parameter_name = b"GF_ACTION"
        self.count_type = c.MAV_MISSION_TYPE_FENCE
        self.items = []
        polygon, circle = area().shapes
        def add(cmd, point, value):
            self.items.append(c.MAVLink_mission_item_int_message(
                sl.GCS, sl.COMPONENT, len(self.items), c.MAV_FRAME_GLOBAL_INT, cmd,
                0, 0, value, 0, 0, 0, round(point[0]*1e7), round(point[1]*1e7), 0.,
                c.MAV_MISSION_TYPE_FENCE))
        # Deliberately reorder shapes and reverse and rotate the polygon.
        add(c.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, circle.points[0], circle.radius)
        for index in (2,1,0,3):
            add(c.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, polygon.points[index], 4)
        self.count = len(self.items)

    def write(self, data):
        req, = self.parser.parse_buffer(data)
        self.sent.append(req)
        assert req.target_system == 13 and req.target_component == 1
        assert req.get_srcSystem() == sl.GCS and req.get_srcComponent() == sl.COMPONENT
        kind = req.get_type()
        if kind == "PARAM_REQUEST_READ":
            assert req.param_id == "GF_ACTION" and req.param_index == -1
            encoded = (unpack("<f", pack("<i", self.action))[0]
                       if type(self.action) is int else self.action)
            self.emit(c.MAVLink_param_value_message(self.parameter_name, encoded,
                                                     self.parameter_type, 1, 0))
        else:
            assert req.mission_type == c.MAV_MISSION_TYPE_FENCE
            if kind == "MISSION_REQUEST_LIST":
                self.emit(c.MAVLink_mission_count_message(sl.GCS, sl.COMPONENT, self.count,
                                                          self.count_type))
            elif kind == "MISSION_REQUEST_INT":
                self.emit(self.items[req.seq])
            elif kind == "MISSION_ACK":
                assert req.type == c.MAV_MISSION_ACCEPTED
            else:
                raise AssertionError(f"Unapproved message {kind}")
        return len(data)


class FenceReadbackTests(unittest.TestCase):
    def setUp(self):
        self.wire = FenceWire()
        self.link = sl.Link(self.wire, 13, Event())
        clock = SimpleNamespace(monotonic=lambda: self.wire.now)
        for module in (rb, sl):
            mock = patch.object(module, "time", clock)
            mock.start()
            self.addCleanup(mock.stop)
        self.heartbeat()

    def heartbeat(self):
        self.wire.heartbeat()
        while self.wire.in_waiting:
            self.link.pump()

    def verify(self):
        try:
            return rb.verify_fence(self.link, area())
        finally:
            self.assertEqual(self.link.mission_type, c.MAV_MISSION_TYPE_MISSION)
            self.assertFalse(self.wire.commands)

    def test_read_only_transfer_and_arm_state(self):
        for value, name in [(3,"Return"), (2,"Hold"), (5,"Land")]:
            self.wire.action = value
            self.wire.armed = value == 2
            self.heartbeat()
            self.wire.sent.clear()
            self.assertIn(name, self.verify())
            self.assertEqual([msg.get_type() for msg in self.wire.sent],
                             ["MISSION_REQUEST_LIST"] + ["MISSION_REQUEST_INT"] * 5
                             + ["MISSION_ACK", "PARAM_REQUEST_READ"])

    def test_action_and_encoding(self):
        for value in (0,1,4,6,-1,3.0):
            self.wire.action = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "GF_ACTION"):
                self.verify()
        self.wire.parameter_type = c.MAV_PARAM_TYPE_REAL32
        with self.assertRaisesRegex(ValueError, "type"):
            self.verify()

    def test_missing_wrong_action(self):
        self.wire.parameter_name = b"OTHER"
        with self.assertRaises(TimeoutError):
            self.verify()

    def test_bad_counts(self):
        for n in (0,1,4,257):
            self.wire.count = n
            with self.subTest(n=n), self.assertRaises(ValueError):
                self.verify()

    def test_circle_tolerance(self):
        self.wire.items[0].param1 += .005
        self.wire.items[0].x += 1
        self.assertIn("matched", self.verify())
        self.wire.items[0].param1 += .02
        with self.assertRaisesRegex(ValueError, "differs"):
            self.verify()

    def test_geometry_and_unsupported_shapes(self):
        for index, field, value in [(0,"x",10100000), (0,"param1",0),
                (0,"param1",float("nan")), (1,"param1",3), (2,"param1",3.9),
                (0,"command",c.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION),
                (0,"command",c.MAV_CMD_NAV_FENCE_RETURN_POINT),
                (1,"frame",c.MAV_FRAME_MISSION), (1,"param2",1), (2,"z",9),
                (1,"x",self.wire.items[2].x-10)]:
            item = self.wire.items[index]
            with self.subTest(index=index,field=field,value=value), \
                    patch.object(item,field,value),self.assertRaises(ValueError):
                self.heartbeat()
                self.verify()

    def test_wrong_order_cannot_match_equal_vertex_set(self):
        a,b = self.wire.items[1:3]
        a.x,b.x = b.x,a.x
        a.y,b.y = b.y,a.y
        with self.assertRaisesRegex(ValueError,"differs"):
            self.verify()

    def test_cache_is_not_a_response(self):
        self.verify()
        self.wire.count_type = c.MAV_MISSION_TYPE_MISSION
        with self.assertRaises(TimeoutError):
            self.verify()

    def test_wrong_sequence_rejected(self):
        self.wire.items[1].seq = 0
        with self.assertRaises(TimeoutError):
            self.verify()

    def test_other_client_rejected(self):
        self.wire.items[0].target_component = sl.COMPONENT-1
        with self.assertRaises(TimeoutError):
            self.verify()

    def test_stale_heartbeat(self):
        self.wire.now += 3
        with self.assertRaisesRegex(ValueError,"HEARTBEAT"):
            self.verify()
        self.assertEqual(self.wire.sent,[])


if __name__ == "__main__":
    unittest.main()
