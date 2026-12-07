"""Ground-plane coverage of the campus cameras (Phase 15): geometric visibility vs the detector's operating range.

Two notions, never confused:

    geometric   a floor point can appear in the image: in front of the camera, inside the frame (margin), within
                the camera's scene range, and a clear line of sight to an object's lower part (0.3 m) over the
                static campus (atlas_scene.visibility height map: racks, walls, overhead structure)
    effective   additionally inside the envelope where the live pipeline turns a detection into a floor position
                (atlas_vision/projection.py rules, applied to a nominal 0.5 m object standing on that point):
                ground contact not at the bottom border (``truncated``), within the validated projection range
                (``out_of_range``), position uncertainty within the limit (``uncertain``), and an apparent size
                the detector resolves at the source's inference size (``min_object_px``)

Effective coverage is a model-based ESTIMATE of where blockages can be detected and localised, not a guarantee:
dynamic occluders (forklifts, pallets on the floor), lighting and the detector's recall are not part of it.
The grid is over the building interior's free floor (cells whose static height is below ``floor_max_height``).
Zones (corridors / segments / stations, atlas_scene.zones) are classified from their 1 m sample points by
the union over the selected cameras: full (>= 90 % of the zone effectively covered), partial (> 0), none.
"""
import base64
import json
import math
import sys
import numpy as np
from .paths import REPO, SCENE

NOMINAL_HEIGHT_M = .5         # nominal object standing on the floor point (a box / pallet / cone class object)
TARGET_HEIGHT_M = .3          # line-of-sight target (as atlas_vision/coverage.py)


def _scene_modules():
    root = str(REPO/'src/atlas_scene')
    if root not in sys.path:
        sys.path.insert(0, root)
    from atlas_scene.scene import Scene
    from atlas_scene.visibility import HeightMap
    from atlas_scene.zones import load_zones
    return Scene, HeightMap, load_zones


class CoverageAnalysis:
    def __init__(self, scene_path=SCENE, resolution=1.0, floor_max_height=.15, image=(1280, 720), max_range_m=35.,
                 max_sigma_m=1.2, min_object_px=10., inference_size=960, bottom_margin_px=2, margin=.02):
        from .calibration import fixed_from_scene
        Scene, HeightMap, load_zones = _scene_modules()
        self.raw = json.loads(open(scene_path).read())
        self.scene = Scene.load(scene_path)
        self.heights = HeightMap(self.scene)
        self.zones = load_zones(self.raw)
        self.cameras = {c['id']: c for c in self.raw['cameras']}
        self.image = image
        self.models = {cid: fixed_from_scene(c, *image) for cid, c in self.cameras.items()}
        self.params = {'resolution_m': resolution, 'floor_max_height_m': floor_max_height, 'image': list(image),
                       'max_range_m': max_range_m, 'max_sigma_m': max_sigma_m, 'min_object_px': min_object_px,
                       'inference_size': inference_size, 'nominal_object_height_m': NOMINAL_HEIGHT_M,
                       'line_of_sight_target_m': TARGET_HEIGHT_M}
        self.max_range, self.max_sigma, self.min_px = max_range_m, max_sigma_m, min_object_px
        self.inference_scale = inference_size/float(image[0])
        self.bottom_margin, self.margin = bottom_margin_px, margin
        interior = self.raw['building']['interior']
        xs = np.arange(interior['x_min']+resolution/2, interior['x_max'], resolution)
        ys = np.arange(interior['y_min']+resolution/2, interior['y_max'], resolution)
        self.grid = {'x0': float(xs[0]-resolution/2), 'y0': float(ys[0]-resolution/2), 'nx': len(xs), 'ny': len(ys), 'resolution': resolution}
        gx, gy = np.meshgrid(xs, ys)                       # row = y, column = x
        self.cells = np.column_stack([gx.ravel(), gy.ravel()])
        self.floor = self.heights.height(self.cells[:, 0], self.cells[:, 1]) < floor_max_height
        self._per_camera = {}

    # ------------------------------------------------------------------ one camera
    def evaluate_points(self, cam_id, points):
        """(geometric, effective) boolean arrays for floor ``points`` (N×2) seen from fixed camera ``cam_id``."""
        return self.evaluate_model(self.models[cam_id], self.cameras[cam_id].get('range', 45.), points)

    def evaluate_model(self, model, scene_range, points, max_range=None):
        pts = np.asarray(points, float).reshape(-1, 2)
        n = len(pts)
        if not n:
            return np.zeros(0, bool), np.zeros(0, bool)
        w, h = model.intrinsics.width, model.intrinsics.height
        cam = np.asarray(model.t, float)
        dist = np.hypot(pts[:, 0]-cam[0], pts[:, 1]-cam[1])
        ground, dg = model.project(np.column_stack([pts, np.zeros(n)]))
        target, dt = model.project(np.column_stack([pts, np.full(n, TARGET_HEIGHT_M)]))
        top, dtop = model.project(np.column_stack([pts, np.full(n, NOMINAL_HEIGHT_M)]))
        mu, mv = self.margin*w, self.margin*h
        in_frame = (dt > .3) & (target[:, 0] >= mu) & (target[:, 0] <= w-mu) & (target[:, 1] >= mv) & (target[:, 1] <= h-mv)
        geometric = in_frame & (dist <= scene_range)
        if geometric.any():
            idx = np.nonzero(geometric)[0]
            geometric[idx] = self.heights.visible(cam, pts[idx], target_height=TARGET_HEIGHT_M)
        # effective: projection.py's rejection rules on a nominal object at the point
        contact_ok = (dg > .3) & (ground[:, 1] < h-self.bottom_margin-1) & (ground[:, 0] >= 0) & (ground[:, 0] <= w)
        box_h = np.where(dtop > .3, ground[:, 1]-top[:, 1], 0.)
        size_ok = box_h*self.inference_scale >= self.min_px
        sigma = self._sigma(model, ground, box_h)
        effective = geometric & contact_ok & size_ok & (dist <= (max_range or self.max_range)) & (sigma <= self.max_sigma)
        return geometric, effective

    def _sigma(self, model, ground, box_h, pixel_sigma=2., frac=.04, half_depth=.25):
        """Position uncertainty of the contact point (projection.py: pixel sigma + 4 % of the box height)."""
        sv = pixel_sigma+frac*np.maximum(box_h, 1.)
        up = np.column_stack([ground[:, 0], ground[:, 1]-sv])
        down = np.column_stack([ground[:, 0], ground[:, 1]+sv])
        p1, ok1 = model.ground_points(up, min_depression=.02)
        p2, ok2 = model.ground_points(down, min_depression=.02)
        spread = np.where(ok1 & ok2, np.linalg.norm(p1[:, :2]-p2[:, :2], axis=1)/2, np.inf)
        return np.hypot(spread, half_depth/2)

    def camera_grid(self, cam_id):
        if cam_id not in self._per_camera:
            geo = np.zeros(len(self.cells), bool)
            eff = np.zeros(len(self.cells), bool)
            idx = np.nonzero(self.floor)[0]
            g, e = self.evaluate_points(cam_id, self.cells[idx])
            geo[idx], eff[idx] = g, e
            self._per_camera[cam_id] = (geo, eff)
        return self._per_camera[cam_id]

    def camera_zones(self, cam_id):
        """{zone: effectively covered fraction} of the zones this camera covers (cached)."""
        key = ('zones', cam_id)
        if key not in self._per_camera:
            self._per_camera[key] = {z['zone']: z['effective'] for z in self.zone_report([cam_id]) if z['effective'] > 0}
        return self._per_camera[key]

    def footprint(self, model, max_range, samples=24):
        """Frustum ∩ floor within ``max_range`` (no occlusion): polygon (list of [x, y]) or []."""
        w, h = model.intrinsics.width, model.intrinsics.height
        border = ([(u, h-1) for u in np.linspace(0, w-1, samples)] + [(w-1, v) for v in np.linspace(h-1, 0, samples)]
                  + [(u, 0) for u in np.linspace(w-1, 0, samples)] + [(0, v) for v in np.linspace(0, h-1, samples)])
        pts, ok = model.ground_points(np.asarray(border, float), min_depression=.01)
        cam = np.asarray(model.t, float)
        out = []
        for (x, y, *_), valid, (u, v) in zip(pts, ok, border):
            if valid:
                d = math.hypot(x-cam[0], y-cam[1])
                if d > max_range:
                    x, y = cam[0]+(x-cam[0])*max_range/d, cam[1]+(y-cam[1])*max_range/d
                out.append([round(float(x), 2), round(float(y), 2)])
            else:                                  # above the horizon: the floor ray is cut at max range
                ray = model.rays(np.array([[u, v]]))[0]
                n = math.hypot(ray[0], ray[1])
                if n > 1e-6:
                    out.append([round(float(cam[0]+ray[0]/n*max_range), 2), round(float(cam[1]+ray[1]/n*max_range), 2)])
        return out

    # ------------------------------------------------------------------ sets of cameras
    def union(self, cam_ids):
        geo = np.zeros(len(self.cells), np.uint8)
        eff = np.zeros(len(self.cells), np.uint8)
        for cid in cam_ids:
            g, e = self.camera_grid(cid)
            geo += g
            eff += e
        return geo, eff

    def zone_report(self, cam_ids, full=.9):
        out = []
        for z in self.zones:
            pts = np.asarray(z.samples if z.samples is not None else [z.centre], float).reshape(-1, 2)
            geo_any = np.zeros(len(pts), bool)
            eff_any = np.zeros(len(pts), bool)
            eff_count = np.zeros(len(pts), int)
            by_cam = {}
            for cid in cam_ids:
                g, e = self.evaluate_points(cid, pts)
                geo_any |= g
                eff_any |= e
                eff_count += e
                if e.any():
                    by_cam[cid] = round(float(e.mean()), 3)
            frac = float(eff_any.mean())
            out.append({'zone': z.id, 'kind': z.kind, 'parent': z.parent, 'capacity': z.capacity, 'samples': len(pts),
                        'geometric': round(float(geo_any.mean()), 3), 'effective': round(frac, 3),
                        'overlap': round(float((eff_count >= 2).mean()), 3), 'cameras': by_cam,
                        'class': 'full' if frac >= full else 'partial' if frac > 0 else 'none'})
        return out

    def summary(self, cam_ids):
        geo, eff = self.union(cam_ids)
        floor = self.floor
        n = max(1, int(floor.sum()))
        zones = self.zone_report(cam_ids)
        corridor = [z for z in zones if z['kind'] in ('corridor', 'segment')]
        return {'cameras': list(cam_ids), 'floor_cells': int(floor.sum()),
                'floor_geometric': round(float((geo[floor] > 0).sum())/n, 3), 'floor_effective': round(float((eff[floor] > 0).sum())/n, 3),
                'floor_overlap': round(float((eff[floor] > 1).sum())/n, 3),
                'corridor_zones': {k: sum(1 for z in corridor if z['class'] == k) for k in ('full', 'partial', 'none')},
                'corridor_effective_mean': round(float(np.mean([z['effective'] for z in corridor])), 3) if corridor else None,
                'zones': zones}


_ANALYSIS = None


def analysis():
    global _ANALYSIS
    if _ANALYSIS is None:
        _ANALYSIS = CoverageAnalysis()
    return _ANALYSIS


def _b64(array):
    return base64.b64encode(np.asarray(array, np.uint8).tobytes()).decode()


def coverage_payload(perception=None):
    """GET /api/v1/perception/coverage: grid counts for all fixed cameras and for those monitoring now, camera
    markers / footprints, per-zone classes, and the current footprint of onboard cameras with a recent frame."""
    a = analysis()
    fixed = sorted(a.cameras)
    active = fixed
    if perception is not None:
        active = sorted(s.camera_id for sid, s in perception.specs.items() if s.kind == 'sim_fixed'
                        and perception.runtime[sid].settings.occupancy and perception.inference_state(sid)[0] in ('running', 'starting'))
    sets = {}
    for name, ids in (('all', fixed), ('active', active)):
        geo, eff = a.union(ids)
        s = a.summary(ids)
        sets[name] = {'cameras': ids, 'geometric_count': _b64(geo), 'effective_count': _b64(eff),
                      **{k: v for k, v in s.items() if k != 'zones'}, 'zones': [{k: z[k] for k in ('zone', 'class', 'effective', 'geometric', 'overlap')}
                                                                                for z in s['zones']]}
    cameras = []
    for cid in fixed:
        c, m = a.cameras[cid], a.models[cid]
        geo, eff = a.camera_grid(cid)
        cameras.append({'id': cid, 'source_id': f'fixed:{cid}', 'label': c.get('label', cid), 'position': c['position'], 'yaw': c['yaw'],
                        'pitch': c['pitch'], 'horizontal_fov': c['horizontal_fov'], 'range_m': c.get('range'),
                        'effective_range_m': a.max_range, 'footprint': a.footprint(m, a.max_range), 'monitoring': cid in active,
                        'floor_geometric_cells': int(geo.sum()), 'floor_effective_cells': int(eff.sum()), 'zones': a.camera_zones(cid)})
    onboard = []
    if perception is not None:
        from .calibration import from_frame_header
        rng = float(perception.config.get('onboard_max_range_m', 15.))
        for sid, spec in perception.specs.items():
            header = perception.camera_headers.get(sid)
            if spec.kind != 'sim_onboard' or not header or 'intrinsics' not in header:
                continue
            m = from_frame_header(header)
            onboard.append({'source_id': sid, 'robot_id': spec.robot_id, 'position': [round(float(v), 2) for v in m.t],
                            'footprint': a.footprint(m, rng), 'effective_range_m': rng})
    return {'grid': {**a.grid, 'floor': _b64(a.floor)}, 'params': a.params, 'sets': sets, 'cameras': cameras, 'onboard': onboard,
            'note': 'effective = estimated detection/localisation envelope for a 0.5 m object; geometric = can appear in the image. '
                    'Neither is a detection guarantee (dynamic occluders, lighting, detector recall).'}
