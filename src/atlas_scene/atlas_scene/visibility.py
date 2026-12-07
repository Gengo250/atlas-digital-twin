"""Line-of-sight from a camera to floor points over the static campus (Phase 9 camera coverage).

A 2.5D height map (``HeightMap``): each cell holds the top of the tallest physical static primitive over it
(compiled scene layers, ``Scene.solid_mask``: the same physical set the engine and LiDAR use) or of a coarse
solid. Rack bays are treated as filled up to their uprights (conservative: a camera is never assumed to see
through a rack). ``visible`` ray-marches the segment camera → floor point and reports the points whose ray
stays above the height map. Dynamic bodies (people, vehicles, objects) are not part of the map: occlusion by
them is handled by the perception pipeline per detection.
"""
import math
import numpy as np

# Coarse solids carry no height in the scene: physical top used when no primitive covers the cell.
SOLID_TOP = {'Parede': 14., 'Parede das docas': 14., 'Estante': 7.3, 'Pilar': 15., 'Pilar do mezanino': 5.2,
             'Célula de produção': 2.6, 'Mesa de inspeção': .95, 'Palete no chão': 1.2, 'Extintor': 1.1,
             'Estação de recarga': 1.6, 'Grade de proteção': 1.2, 'Esteira de triagem': 1.1, 'Escada do mezanino': 5.2}


class HeightMap:
    def __init__(self, scene, resolution=.25, solid_tops=None, min_height=.05, max_base=2.5):
        from .scene import rasterize, rectangle
        self.resolution = float(resolution)
        x0, y0, x1, y1 = -75., -56., 75., 56.
        building = scene.raw.get('building', {})
        if 'interior' in building:
            i = building['interior']
            x0, x1, y0, y1 = i['x_min'], i['x_max'], i['y_min'], i['y_max']
        self.origin = (x0-2., y0-2.)
        self.shape = (int(math.ceil((y1-y0+4.)/self.resolution)), int(math.ceil((x1-x0+4.)/self.resolution)))
        top = np.zeros(self.shape, np.float32)
        tops = dict(SOLID_TOP, **(solid_tops or {}))
        for s in scene.solids:
            h = tops.get(s['tag'])
            if h:
                mask = rasterize([rectangle(s['x'], s['y'], s['length'], s['width'], s['yaw'])], self.origin, self.resolution, self.shape)
                top[mask] = np.maximum(top[mask], h)
        for shape, prims in scene.primitives.items():
            # Standing structure only: parts starting above ``max_base`` (roof, beams, lights, signs) are
            # overhead; rack beams are covered by the rack uprights' footprint.
            keep = scene.solid_mask(prims) & (prims.z_max > min_height) & (prims.z_min < max_base)
            for (x, y, z, length, width, _h, yaw), zmax in zip(prims.data[keep], prims.z_max[keep]):
                poly = rectangle(x, y, length, width, yaw) if shape == 'cube' else _circle(x, y, length)
                mask = rasterize([poly], self.origin, self.resolution, self.shape)
                if mask.any():
                    top[mask] = np.maximum(top[mask], float(zmax))
        self.top = top
        # Overhead structure (beams, mezzanine decks, signs: parts starting above ``max_base``) as one band
        # per cell [lowest bottom, highest top]; a ray crossing a cell inside its band is blocked. Thin
        # parts (< 0.12 m across) and the roof (non-solid layer) are not occluders.
        low = np.full(self.shape, np.inf, np.float32)
        high = np.zeros(self.shape, np.float32)
        for shape, prims in scene.primitives.items():
            keep = scene.solid_mask(prims) & (prims.z_min >= max_base)
            data, zmin, zmax = prims.data[keep], prims.z_min[keep], prims.z_max[keep]
            for (x, y, z, length, width, _h, yaw), lo, hi in zip(data, zmin, zmax):
                if shape == 'cube' and min(length, width) < .12:
                    continue
                poly = rectangle(x, y, length, width, yaw) if shape == 'cube' else _circle(x, y, length)
                mask = rasterize([poly], self.origin, self.resolution, self.shape)
                if mask.any():
                    low[mask] = np.minimum(low[mask], float(lo))
                    high[mask] = np.maximum(high[mask], float(hi))
        self.over_low, self.over_high = low, high

    def cell(self, x, y):
        c = ((np.asarray(x)-self.origin[0])/self.resolution).astype(int)
        r = ((np.asarray(y)-self.origin[1])/self.resolution).astype(int)
        return np.clip(r, 0, self.shape[0]-1), np.clip(c, 0, self.shape[1]-1)

    def height(self, x, y):
        r, c = self.cell(x, y)
        return self.top[r, c]

    def visible(self, camera, points, target_height=.3, step=None, skip_end=.4):
        """Boolean per floor point: the ray camera (x, y, z) → (px, py, target_height) clears the height map.

        ``target_height``: the point of the object that must be seen (default 0.3 m: the bottom of a box or a
        person's legs). The last ``skip_end`` metres before the point are not tested (the target cell itself).
        """
        pts = np.asarray(points, float).reshape(-1, 2)
        if not len(pts):
            return np.zeros(0, bool)
        cx, cy, cz = map(float, camera)
        step = step or self.resolution*.8
        dx, dy = pts[:, 0]-cx, pts[:, 1]-cy
        dist = np.hypot(dx, dy)
        n = int(np.ceil(dist.max()/step))+1
        t = np.linspace(0., 1., n)[None, :]                       # (1, n)
        reach = 1.-skip_end/np.maximum(dist, 1e-6)                # per point
        xs, ys = cx+dx[:, None]*t, cy+dy[:, None]*t
        zs = cz+(target_height-cz)*t
        r, c = self.cell(xs, ys)
        h = self.top[r, c]
        overhead = (zs >= self.over_low[r, c]) & (zs <= self.over_high[r, c])
        blocked = ((h > zs) | overhead) & (t < reach[:, None]) & (t > 0.)
        # A camera mounted on a structure (wall, pillar) starts inside its cell: ignore the first metre.
        blocked &= (dist[:, None]*t) > 1.
        return ~blocked.any(axis=1)


def _circle(x, y, r, sides=12):
    a = np.arange(sides)*2*np.pi/sides
    return np.column_stack([x+r*np.cos(a), y+r*np.sin(a)])
