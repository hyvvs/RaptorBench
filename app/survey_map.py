"""Screen straight waypoint chords against manually mapped horizontal circles.

The local plane is tangent to WGS84 at the first point. This does not model
actual flight paths, terrain, altitude, turns or changes in the environment.
"""
import json
import math
from pathlib import Path


def _unique(pairs):
    values = dict(pairs)
    if len(values) != len(pairs):
        raise ValueError("The exclusion map contains a duplicate field.")
    return values


def _read(path):
    try:
        source = Path(path)
        if not source.is_file():
            raise ValueError("Select an exclusion map file.")
        with source.open("rb") as stream:
            data = stream.read(1_048_577)
        if len(data) > 1_048_576:
            raise ValueError("Choose an exclusion map of 1 MiB or less.")
        return json.loads(data.decode("utf-8-sig"), object_pairs_hook=_unique)
    except (OSError, TypeError, RecursionError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError("Cannot read the exclusion map. Choose a valid UTF-8 JSON file.") from exc


def _number(value, name):
    if type(value) in (int, float):
        try:
            if math.isfinite(value):
                return float(value)
        except OverflowError:
            pass
    raise ValueError(f"{name} must be a finite number.")


def _positive(value, name):
    metres = _number(value, name)
    if metres <= 0:
        raise ValueError(f"{name} must be greater than zero metres.")
    return metres


def _angles(point, name):
    if not isinstance(point, (list, tuple)) or len(point) != 2:
        raise ValueError(f"{name} needs a latitude and longitude in degrees.")
    lat = _number(point[0], f"{name} latitude")
    lon = _number(point[1], f"{name} longitude")
    if abs(lat) > 80 or abs(lon) > 180:
        raise ValueError(f"{name} is outside the supported latitude ±80° or longitude ±180°.")
    return math.radians(lat), math.radians(lon)


def _earth(phi, lam):
    # EPSG 7030 and method 9602, ellipsoidal height zero for every point.
    f = 1 / 298.257223563
    e2 = f * (2 - f)
    n = 6378137 / math.sqrt(1 - e2 * math.sin(phi)**2)
    r = n * math.cos(phi)
    return r * math.cos(lam), r * math.sin(lam), n * (1 - e2) * math.sin(phi)


def _plane(first):
    phi, lam = _angles(first, "Point 1")
    x0, y0, z0 = _earth(phi, lam)
    sp, cp, sl, cl = math.sin(phi), math.cos(phi), math.sin(lam), math.cos(lam)

    def project(point, name):
        x, y, z = _earth(*_angles(point, name))
        dx, dy, dz = x - x0, y - y0, z - z0
        # Check in 3D before projecting. An antipodal point can project near zero.
        if math.hypot(dx, dy, dz) > 10_000:
            raise ValueError(f"{name} is more than 10 km from the start. Use a local map.")
        return -sl * dx + cl * dy, -sp * (cl * dx + sl * dy) + cp * dz

    return project


def _distance(start, end, centre):
    vx, vy = end[0] - start[0], end[1] - start[1]
    px, py = centre[0] - start[0], centre[1] - start[1]
    length2 = vx * vx + vy * vy
    t = min(1., max(0., (px * vx + py * vy) / length2)) if length2 else 0.
    return math.hypot(px - t * vx, py - t * vy)


def check_map(points, path):
    """Return a short screening summary or raise ValueError on conflict or bad data.

    Pass all (latitude, longitude) pairs, including start and finish, in order.
    The JSON file must contain margin_m and a list named exclusions. Each circle
    requires lat, lon and radius_m. This function never adds a return segment.
    """
    if not isinstance(points, (list, tuple)) or not 2 <= len(points) <= 1000:
        raise ValueError("Provide 2 to 1000 route points, including start and finish.")
    project = _plane(points[0])
    route = [project(p, f"Point {i}") for i, p in enumerate(points, 1)]
    data = _read(path)
    if not isinstance(data, dict) or set(data) != {"margin_m", "exclusions"}:
        raise ValueError("The map must contain only margin_m and exclusions.")
    margin = _positive(data["margin_m"], "Map margin")
    circles = data["exclusions"]
    if not isinstance(circles, list) or len(circles) > 1000:
        raise ValueError("Use a list of up to 1000 mapped exclusions.")
    for i, circle in enumerate(circles, 1):
        if not isinstance(circle, dict) or set(circle) != {"lat", "lon", "radius_m"}:
            raise ValueError(f"Exclusion {i} must contain only lat, lon and radius_m.")
        centre = project((circle["lat"], circle["lon"]), f"Exclusion {i}")
        radius = _positive(circle["radius_m"], f"Exclusion {i} radius")
        for leg, (a, b) in enumerate(zip(route, route[1:]), 1):
            # Treat tangency and sub-micrometre rounding at the boundary as conflicts.
            if _distance(a, b, centre) <= radius + margin + 1e-6:
                raise ValueError(f"Leg {leg} conflicts with exclusion {i} including the map margin.")
    count = len(circles)
    summary = f"{count} mapped {'circle' if count == 1 else 'circles'}, {margin} m margin."
    if not count:
        return summary + " Empty map. No obstacles screened."
    return summary + " Straight horizontal legs only. No turn, terrain or live obstacle checks."
