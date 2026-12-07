"""Operational zones of the ATLAS campus for spatial occupancy (Phase 9).

Zones are taken from the compiled scene, never invented: every navigation corridor (``navigation.corridors``:
centre, size, capacity) and every station (``stations``: goal pose; a disc of ``station_radius`` around it,
the same occupancy disc the fleet coordinator uses). Each zone has a convex polygon (world frame, counter-
clockwise) and a deterministic grid of sample points used for camera coverage and visibility.
"""
from dataclasses import dataclass, field
import math
import numpy as np

STATION_RADIUS = 1.5


@dataclass(frozen=True)
class Zone:
    id: str
    kind: str                      # corridor | segment | station
    polygon: tuple                 # ((x, y), ...) counter-clockwise, world frame
    capacity: int | None = None    # corridors: robots allowed at once (1 = narrow)
    width: float | None = None     # corridors: clear width across the travel direction (m)
    parent: str | None = None      # segments: the corridor they belong to
    samples: np.ndarray = field(default=None, compare=False, repr=False)

    @property
    def centre(self):
        p = np.asarray(self.polygon)
        return float(p[:, 0].mean()), float(p[:, 1].mean())

    def contains(self, x, y, margin=0.):
        return point_in_convex(self.polygon, x, y, margin)


def point_in_convex(polygon, x, y, margin=0.):
    """True when (x, y) lies inside the convex CCW polygon grown by ``margin`` metres."""
    pts = list(polygon)
    for (ax, ay), (bx, by) in zip(pts, pts[1:]+pts[:1]):
        ex, ey = bx-ax, by-ay
        length = math.hypot(ex, ey) or 1.
        if (ex*(y-ay)-ey*(x-ax))/length < -margin:
            return False
    return True


def rectangle(cx, cy, sx, sy):
    hx, hy = sx/2, sy/2
    return ((cx-hx, cy-hy), (cx+hx, cy-hy), (cx+hx, cy+hy), (cx-hx, cy+hy))


def disc(cx, cy, r, sides=16):
    return tuple((cx+r*math.cos(2*math.pi*k/sides), cy+r*math.sin(2*math.pi*k/sides)) for k in range(sides))


def sample_points(polygon, spacing=1.0, max_points=400):
    """Grid points (spacing m, centred cells) inside a convex polygon; at least the centroid."""
    p = np.asarray(polygon, float)
    (x0, y0), (x1, y1) = p.min(0), p.max(0)
    step = spacing
    while ((x1-x0)/step+1)*((y1-y0)/step+1) > max_points:
        step *= 1.25
    xs = np.arange(x0+step/2, x1, step) if x1-x0 > step else np.array([(x0+x1)/2])
    ys = np.arange(y0+step/2, y1, step) if y1-y0 > step else np.array([(y0+y1)/2])
    gx, gy = np.meshgrid(xs, ys)
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    keep = np.array([point_in_convex(polygon, x, y, 1e-6) for x, y in pts], bool)
    pts = pts[keep]
    if not len(pts):
        pts = p.mean(0, keepdims=True)
    return pts


def load_zones(scene_raw, station_radius=STATION_RADIUS, spacing=1.0, segment_length=12.):
    """Zones of a compiled scene (the ``Scene.raw`` dict or the JSON document).

    A corridor longer than ``segment_length`` is split along its length into equal segments
    (``<corridor>#NN``, kind ``segment``, ``parent`` = corridor): a camera usually sees part of a long aisle,
    and occupancy is reported where it was observed. Shorter corridors are one zone (kind ``corridor``)."""
    zones = []
    for c in scene_raw.get('navigation', {}).get('corridors', ()):
        (cx, cy), (sx, sy) = c['centre'], c['size']
        capacity, width = int(c.get('capacity', 1)), float(min(sx, sy))
        length = max(sx, sy)
        n = max(1, int(math.ceil(length/segment_length-1e-9))) if segment_length else 1
        if n == 1:
            poly = rectangle(cx, cy, sx, sy)
            zones.append(Zone(c['id'], 'corridor', poly, capacity, width, None, sample_points(poly, spacing)))
            continue
        along_x = sx >= sy
        for k in range(n):
            offset = -length/2+(k+.5)*length/n
            poly = rectangle(cx+offset, cy, length/n, sy) if along_x else rectangle(cx, cy+offset, sx, length/n)
            zones.append(Zone(f"{c['id']}#{k+1:02d}", 'segment', poly, capacity, width, c['id'], sample_points(poly, spacing)))
    for s in scene_raw.get('stations', ()):
        poly = disc(s['pose'][0], s['pose'][1], station_radius)
        zones.append(Zone(s['id'], 'station', poly, 1, 2*station_radius, None, sample_points(poly, spacing*.75)))
    ids = [z.id for z in zones]
    if len(set(ids)) != len(ids):
        raise ValueError('zone ids must be unique (corridor and station ids collide)')
    return zones


def zones_at(zones, x, y, margin=0.):
    return [z for z in zones if z.contains(x, y, margin)]
