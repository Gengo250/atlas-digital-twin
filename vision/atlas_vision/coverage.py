"""Floor coverage of a camera per monitored zone (Phase 9).

For each zone (atlas_scene.zones: corridor segments, station discs) the fraction of its sample points that the
camera can see: in front of it, inside the image (with a margin), within range, and with a clear line of sight
over the static campus (atlas_scene.visibility height map). The Gateway's occupancy manager uses it to decide
whether a missing detection means "observed free" (covered) or "not observed" (uncovered): coverage is what makes
absence evidence. Dynamic occluders (a forklift in front of the camera) are not part of it.
Fixed cameras: computed once per calibration version. Onboard cameras: per frame, for the zones near the robot.
"""
import json
import math
import sys
import numpy as np
from .paths import REPO, SCENE


def _scene_modules():
    root = str(REPO/'src/atlas_scene')
    if root not in sys.path:
        sys.path.insert(0, root)
    from atlas_scene.scene import Scene
    from atlas_scene.visibility import HeightMap
    from atlas_scene.zones import load_zones
    return Scene, HeightMap, load_zones


class CoverageModel:
    def __init__(self, scene_path=SCENE, target_height=.3, margin=.03):
        Scene, HeightMap, load_zones = _scene_modules()
        raw = json.loads(open(scene_path).read())
        self.zones = load_zones(raw)
        self.heights = HeightMap(Scene.load(scene_path))
        pts, owner = [], []
        for i, z in enumerate(self.zones):
            s = np.asarray(z.samples if z.samples is not None else [z.centre], float).reshape(-1, 2)
            pts.append(s)
            owner.append(np.full(len(s), i))
        self.points = np.concatenate(pts)
        self.owner = np.concatenate(owner)
        self.counts = np.bincount(self.owner, minlength=len(self.zones)).astype(float)
        self.target_height, self.margin = target_height, margin
        self.cache = {}

    def compute(self, model, max_range):
        cam = np.asarray(model.t, float)
        d = np.hypot(self.points[:, 0]-cam[0], self.points[:, 1]-cam[1])
        near = np.nonzero(d <= max_range)[0]
        if not len(near):
            return {}
        world = np.column_stack([self.points[near], np.full(len(near), self.target_height)])
        pix, depth = model.project(world)
        w, h = model.intrinsics.width, model.intrinsics.height
        mu, mv = self.margin*w, self.margin*h
        inside = (depth > .3) & (pix[:, 0] >= mu) & (pix[:, 0] <= w-mu) & (pix[:, 1] >= mv) & (pix[:, 1] <= h-mv)
        idx = near[inside]
        if not len(idx):
            return {}
        seen = self.heights.visible(cam, self.points[idx], target_height=self.target_height)
        hits = np.bincount(self.owner[idx[seen]], minlength=len(self.zones))
        frac = hits/np.maximum(self.counts, 1)
        return {self.zones[i].id: round(float(frac[i]), 3) for i in np.nonzero(frac > 0)[0]}

    def fixed(self, source_id, version, model, max_range):
        key = (source_id, version)
        if key not in self.cache:
            self.cache[key] = self.compute(model, max_range)
        return self.cache[key]
