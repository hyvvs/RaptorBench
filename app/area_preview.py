"""North-up, local map of a validated study area. No map tiles or network access."""

from math import floor, isfinite, log10

if __package__:
    from .survey_map import _plane
else:
    from survey_map import _plane


_PAPER, _INK, _GREEN = "#f3f6f2", "#17363c", "#03695d"
_BLUE, _RUST = "#264db0", "#a43b1d"
_LABEL = ("TkDefaultFont", -12)
_BOLD = ("TkDefaultFont", -12, "bold")


def _scale(length):
    """Round down a maximum bar length in metres to a legible 1, 2, 5 step."""
    base = 10. ** floor(log10(length))
    return max(mult * base for mult in (1, 2, 5) if mult * base <= length)


def _legend(c, w, h, planned=False):
    y = h - 19
    c.create_rectangle(0, h - 38, w, h, fill="white", outline="")
    c.create_line(0, h - 38, w, h - 38, fill="#cedcd7")
    for x, name, fill, edge in [
        (16, "Study area", "#c5e7db", _GREEN),
        (16 + w / 3, "Exclusion", "#ffdcc3", _RUST),
    ]:
        c.create_rectangle(x, y - 5, x + 13, y + 5, fill=fill, outline=edge, width=2)
        c.create_text(x + 21, y, text=name, fill=_INK, font=_LABEL, anchor="w")
    x = 16 + 2 * w / 3
    c.create_oval(x, y - 5, x + 10, y + 5, fill=_BLUE, outline="")
    c.create_text(x + 19, y, text="Survey lines" if planned else "Aircraft", fill=_INK, font=_LABEL, anchor="w")


def draw(canvas, area, point=None, *, passes=(), connected=False):
    """Redraw a dedicated Tk Canvas. Pass None for unavailable aircraft position.

    Fit is fixed by the fence, never by position. Coordinates are latitude then
    longitude in degrees. The map shows the actual outline, without a buffer.
    """
    c = canvas
    c.delete("all")
    w, h = c.winfo_width(), c.winfo_height()
    if w < 2 or h < 2:
        return  # Tk has not laid out the widget yet.
    c.create_rectangle(0, 0, w, h, fill=_PAPER, outline="")
    if w < 360 or h < 235 or area is None:
        label = "Open a plan to see its boundary." if area is None else "Enlarge the preview."
        c.create_text(w / 2, h / 2, text=label, width=w - 2, fill=_INK, font=_BOLD)
        return

    # Use the same tangent plane as the clearance checks. Draw exclusions last.
    shapes = sorted(area.shapes, key=lambda s: not s.inclusion)
    project = _plane(shapes[0].points[0])
    outlines, bounds = [], []
    for shape in shapes:
        points = [project(p, "Fence") for p in shape.points]
        outlines.append((shape, points))
        if shape.radius is None:
            bounds.extend(points)
        else:
            (x, y), r = points[0], shape.radius
            bounds.extend(((x - r, y - r), (x + r, y + r)))
    xs, ys = zip(*bounds)
    left, right, bottom, top = min(xs), max(xs), min(ys), max(ys)
    if not (left < right and bottom < top):
        raise ValueError("The study area has no usable extent.")
    scale = min((w - 60) / (right - left), (h - 148) / (top - bottom))
    cx, cy = .5 * w, .5 * (h - 36)
    east, north = .5 * (left + right), .5 * (bottom + top)

    def xy(x, y):
        return cx + (x - east) * scale, cy - (y - north) * scale

    metres = _scale(min(108, w * .23) / scale)
    bar = metres * scale
    grid = bar if bar < 74 else .5 * bar
    # Bound grid iteration by the viewport, including for narrow fence shapes.
    for i in range(-int(cx / grid), int(cx / grid) + 1):
        x = cx + i * grid
        c.create_line(x, 0, x, h - 38, fill="#e1e9e3")
    for i in range(-int(cy / grid), int(cy / grid) + 1):
        y = cy + i * grid
        c.create_line(0, y, w, y, fill="#e1e9e3")

    for shape, points in outlines:
        fill, edge = ("#c5e7db", _GREEN) if shape.inclusion else ("#ffdcc3", _RUST)
        style = dict(fill=fill, outline=edge, width=2)
        if shape.radius is None:
            coords = [n for p in points for n in xy(*p)]
            c.create_polygon(*coords, **style)
        else:
            x, y = xy(*points[0])
            r = scale * shape.radius
            c.create_oval(x - r, y - r, x + r, y + r, **style)

    for pair in passes:
        a, b = [xy(*project(p, "Observation line")) for p in pair]
        if connected:
            c.create_line(*a, *b, fill=_BLUE, width=2, arrow="last",arrowshape=(6,7,3))
        else:
            c.create_line(*a, *b, fill=_BLUE, width=2)
    if connected and passes:
        home=xy(*project(passes[0][0],"Launch"))
        x,y=home
        c.create_oval(x-5,y-5,x+5,y+5,fill="#ec9c2a",outline=_INK)
        c.create_text(x,y-12,text="Home",fill=_INK,font=_BOLD)
    c.create_text(16, 20, anchor="w", text="Fence preview", fill=_INK, font=_BOLD)
    x = w - 24
    c.create_text(x, 12, text="N", fill=_INK, font=_BOLD)
    c.create_polygon(x, 22, x + 7, 40, x, 36, x - 7, 40, fill=_INK)
    y = h - 56
    c.create_line(16, y - 6, 16, y, 16 + bar, y, 16 + bar, y - 6, width=2, fill=_INK)
    length = f"{metres / 1000:g} km" if metres >= 1000 else f"{metres:g} m"
    c.create_text(24 + bar, y - 2, text=length, fill=_INK, anchor="w", font=_LABEL)

    message, colour = ("Independent samples" if passes else "No position"), "#52685f"
    if connected and passes:
        message="Launch and search only"
    if point is not None:
        try:
            x, y = xy(*project(point, "Position"))
        except (ValueError, OverflowError):
            message, colour = "Position outside local map", _RUST
        else:
            if isfinite(x) and isfinite(y) and 11 <= x <= w - 11 and 40 <= y <= h - 80:
                c.create_oval(x - 8, y - 8, x + 8, y + 8, outline=_BLUE, fill="white", width=1)
                c.create_oval(x - 5, y - 5, x + 5, y + 5, outline="", fill=_BLUE)
                message, colour = "Position shown", _BLUE
            else:
                message, colour = "Position off map", _RUST
    c.create_text(w - 16, h - 58, text=message, anchor="e", font=_BOLD, fill=colour)
    _legend(c, w, h, bool(passes))
