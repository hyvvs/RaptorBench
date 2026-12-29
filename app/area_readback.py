"""Read-only, point-in-time comparison of a PX4 horizontal fence.

All traffic uses the session's exclusively owned, addressed MAVLink 2 link.
The only outbound messages are requests for fence data, a receipt ACK for a
complete download, and a parameter read. Matching does not validate the
installed firmware, estimate, altitude, breach response or containment.
"""
from math import isfinite, isnan
from struct import pack, unpack
import time

from pymavlink.dialects.v20 import common as c

if __package__:
    from .field_area import Area, Shape
else:
    from field_area import Area, Shape


_FENCE = c.MAV_MISSION_TYPE_FENCE
_POLYGON = {c.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION: True,
            c.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION: False}
_CIRCLE = {c.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION: True,
           c.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION: False}
_GLOBAL = (c.MAV_FRAME_GLOBAL_INT, c.MAV_FRAME_GLOBAL,
           c.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, c.MAV_FRAME_GLOBAL_RELATIVE_ALT)
_LIMIT = 256


def _download(link, end):
    """The ACK confirms transfer, not geometry agreement or approval."""
    previous = link.mission_type
    if previous != c.MAV_MISSION_TYPE_MISSION:
        raise ValueError("A different plan transfer is active.")
    try:
        link.mission_type = _FENCE
        reply = link._ask(c.MAVLink_mission_request_list_message(link.system, 1, _FENCE),
                          "MISSION_COUNT", end, lambda m: m.mission_type == _FENCE)
        if not 1 <= reply.count <= _LIMIT:
            raise ValueError(f"PX4 must report 1–{_LIMIT} fence items.")
        items = []
        for i in range(reply.count):
            if time.monotonic() >= end:
                raise TimeoutError("PX4 fence download timed out.")
            request = c.MAVLink_mission_request_int_message(link.system, 1, i, _FENCE)
            items.append(link._ask(request, "MISSION_ITEM_INT", end,
                                   lambda m: m.mission_type == _FENCE and m.seq == i))
        link._send(c.MAVLink_mission_ack_message(link.system, 1, c.MAV_MISSION_ACCEPTED, _FENCE))
        return items
    finally:
        link.mission_type = previous


def _point(item):
    if (item.frame not in _GLOBAL or abs(item.x) > 900000000 or abs(item.y) > 1800000000
            or not isfinite(item.param1)
            or any(v != 0 and not isnan(v) for v in (item.param2, item.param3, item.param4, item.z))):
        raise ValueError("Unsupported onboard fence coordinates, groups or fields.")
    return item.x / 1e7, item.y / 1e7


def _shapes(items):
    i = 0
    while i < len(items):
        first = items[i]
        if first.command in _CIRCLE:
            centre = _point(first)
            if first.param1 <= 0:
                raise ValueError("Invalid onboard fence circle.")
            yield _CIRCLE[first.command], (centre,), first.param1
            i += 1
        elif first.command in _POLYGON:
            _point(first)
            n = int(first.param1)
            if n != first.param1 or n < 3 or i+n > len(items):
                raise ValueError("Invalid onboard fence vertex count.")
            part = items[i:i+n]
            if any(p.command != first.command or p.param1 != n or p.frame != first.frame
                   for p in part):
                raise ValueError("Inconsistent onboard fence polygon.")
            vertices = tuple(_point(p) for p in part)
            if len(set(vertices)) != n:
                raise ValueError("Repeated onboard fence vertex.")
            yield _POLYGON[first.command], vertices, None
            i += n
        else:
            raise ValueError(f"Unsupported onboard fence item {first.command}.")


def _same_point(a, b):
    # QGroundControl may truncate while PX4 rounds degree coordinates to E7.
    return (abs(a[0] - b[0]) <= 1.000001e-7
            and abs((a[1] - b[1] + 180) % 360 - 180) <= 1.000001e-7)


def _same(shape, inclusion, points, radius):
    n = len(points)
    if shape.inclusion != inclusion or len(shape.points) != n:
        return False
    if radius is not None:
        return (shape.radius is not None and abs(shape.radius-radius) <= .01
                and _same_point(shape.points[0], points[0]))
    if shape.radius is not None:
        return False
    # Compare ordered edges, allowing either winding and any first vertex.
    for i, point in enumerate(points):
        if _same_point(shape.points[0], point):
            for direction in (1, -1):
                if all(_same_point(p, points[(i+direction*j) % n])
                       for j, p in enumerate(shape.points)):
                    return True
    return False


def _action(link, end):
    # PX4 sends INT32 as its raw 4 bytes in the float container. A numeric
    # float converted to an integer could misread a disabled or unknown mode.
    reply = link._ask(c.MAVLink_param_request_read_message(link.system, 1, b"GF_ACTION", -1),
                      "PARAM_VALUE", end, lambda m: m.param_id == "GF_ACTION")
    if reply.param_type != c.MAV_PARAM_TYPE_INT32:
        raise ValueError("Unexpected type for PX4 GF_ACTION.")
    value, = unpack("<i", pack("<f", reply.param_value))
    if value in (0, 1):
        raise ValueError("PX4 GF_ACTION is disabled or warning only.")
    if value == 4:
        raise ValueError("PX4 GF_ACTION is flight termination. Stop and review independently.")
    if value not in (2, 3, 5):
        raise ValueError("Unknown PX4 GF_ACTION or unsupported encoding.")
    return {2: "Hold", 3: "Return", 5: "Land"}[value]


def verify_fence(link, area):
    """Compare an already validated field_area.Area to the connected PX4.

    The caller owns the session and checks vehicle identity, flight state
    and operator permissions. A grounded, armed recheck is read-only too.
    Raises ValueError or TimeoutError on mismatch or missing data.
    """
    heartbeat = link.fresh("HEARTBEAT")
    armed = bool(heartbeat.base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED)
    end = time.monotonic() + (5 if armed else 15)
    pending = list(area.shapes)
    expected = sum(len(s.points) for s in pending)
    if not 1 <= expected <= _LIMIT or sum(s.inclusion for s in pending) != 1:
        raise ValueError(f"Use one inclusion fence and at most {_LIMIT} total items.")
    items = _download(link, end)
    if len(items) != expected:
        raise ValueError("The number of onboard fence items differs from your plan.")
    reported = tuple(_shapes(items))
    for shape in reported:
        matches = [i for i, s in enumerate(pending) if _same(s, *shape)]
        if len(matches) != 1:
            raise ValueError("PX4 fence differs from the selected area or is ambiguous.")
        pending.pop(matches[0])
    if pending:
        raise ValueError("PX4 is missing part of the selected fence.")
    # Even sub-centimetre wire rounding may merge edges in a narrow region.
    # Require the transmitted geometry to satisfy the same local validity checks.
    Area(tuple(Shape(*s) for s in reported))
    if time.monotonic() >= end:
        raise TimeoutError("PX4 fence comparison timed out.")
    action = _action(link, end)
    if bool(link.fresh("HEARTBEAT").base_mode & c.MAV_MODE_FLAG_SAFETY_ARMED) != armed:
        raise ValueError("Arming state changed during fence review.")
    return f"PX4 horizontal fence matched at readback. GF_ACTION = {action}. Enforcement unverified."
