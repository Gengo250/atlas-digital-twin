"""Detections → world-coordinate observations on the floor (Phase 9).

The ground contact of a detected object is the bottom-centre of its box (the lowest visible point of an
object standing on the floor), intersected with the floor plane through the calibrated camera model. The
object's centre is then estimated one class-typical half depth further along the viewing direction.
Uncertainty is propagated numerically from the pixel uncertainty of the contact point (bottom edge and
centre column) plus the class half depth. Observations are refused, with a reason, rather than guessed:

  calibration_invalid   no valid calibration (or no robot pose for an onboard camera)
  truncated             the box touches the bottom image border: the contact point is not visible
  occluded              the contact point lies inside the box of a closer detection
  no_ground             the contact ray does not descend to the floor (at or above the horizon)
  out_of_range          farther than ``max_range_m`` from the camera
  uncertain             position uncertainty above ``max_sigma_m``
  outside_area          outside the monitored area (building interior)
Estimated coordinates are estimates (with ``sigma_m``), never ground truth.
"""
from dataclasses import dataclass
import math
import numpy as np

# Typical horizontal footprint (length, width) of each class, metres: scene catalogue (pallet, box, cone),
# AMR URDF, forklift collision box, a standing person. Used for the centre offset and occupancy footprints.
FOOTPRINT = {'person': (.5, .5), 'forklift': (2.6, 1.2), 'amr': (.97, .61), 'pallet': (1.22, 1.02), 'box': (.62, .52), 'cone': (.42, .42)}


@dataclass(frozen=True)
class ProjectionConfig:
    max_range_m: float = 30.
    max_sigma_m: float = 1.5
    pixel_sigma: float = 2.0            # base pixel uncertainty of the contact point
    box_sigma_fraction: float = .04     # + fraction of the box height (bottom edge sharpness)
    bottom_margin_px: int = 2           # a box within this many pixels of the bottom border is truncated
    area: tuple | None = None           # (x_min, x_max, y_min, y_max) monitored area; None = everywhere
    min_depression: float = .02


@dataclass
class Observation:
    x: float
    y: float
    sigma_m: float
    contact: tuple          # (x, y) of the ground contact point
    distance_m: float
    footprint: tuple        # class footprint (length, width)


def project(model, detections, config: ProjectionConfig):
    """For each detection dict (``bbox_xyxy``, ``label``): (Observation, None) or (None, reason)."""
    if model is None:
        return [(None, 'calibration_invalid') for _ in detections]
    h = model.intrinsics.height
    out = []
    boxes = [d['bbox_xyxy'] for d in detections]
    cam_xy = model.t[:2]
    for i, d in enumerate(detections):
        x0, y0, x1, y1 = boxes[i]
        if y1 >= h-config.bottom_margin_px:
            out.append((None, 'truncated'))
            continue
        u, v = (x0+x1)/2, y1
        if any(j != i and boxes[j][3] > y1+2 and boxes[j][0] <= u <= boxes[j][2] and boxes[j][1] <= v <= boxes[j][3]
               for j in range(len(boxes))):
            out.append((None, 'occluded'))
            continue
        bh, bw = max(1., y1-y0), max(1., x1-x0)
        sv = config.pixel_sigma+config.box_sigma_fraction*bh
        su = config.pixel_sigma+.1*bw
        probe = np.array([(u, v), (u, v-sv), (u, v+sv), (u-su, v), (u+su, v)])
        pts, valid = model.ground_points(probe, min_depression=config.min_depression)
        if not valid[0]:
            out.append((None, 'no_ground'))
            continue
        contact = pts[0]
        dist = float(math.hypot(contact[0]-cam_xy[0], contact[1]-cam_xy[1]))
        if dist > config.max_range_m:
            out.append((None, 'out_of_range'))
            continue
        # A probe above the horizon means the far side is unbounded: maximal uncertainty.
        spread_v = float(np.linalg.norm(pts[1]-pts[2]))/2 if valid[1] and valid[2] else math.inf
        spread_u = float(np.linalg.norm(pts[3]-pts[4]))/2 if valid[3] and valid[4] else math.inf
        fp = FOOTPRINT.get(d.get('label'), (.6, .6))
        half_depth = min(fp)/2
        sigma = math.hypot(max(spread_v, spread_u), half_depth/2)
        if not math.isfinite(sigma) or sigma > config.max_sigma_m:
            out.append((None, 'uncertain'))
            continue
        bearing = math.atan2(contact[1]-cam_xy[1], contact[0]-cam_xy[0])
        x, y = contact[0]+half_depth*math.cos(bearing), contact[1]+half_depth*math.sin(bearing)
        if config.area is not None:
            ax0, ax1, ay0, ay1 = config.area
            if not (ax0 <= x <= ax1 and ay0 <= y <= ay1):
                out.append((None, 'outside_area'))
                continue
        out.append((Observation(float(x), float(y), float(sigma), (float(contact[0]), float(contact[1])), dist, fp), None))
    return out
