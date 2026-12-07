"""Camera calibration: pinhole intrinsics, extrinsics, ground-plane homography, persistence (Phase 9).

Conventions: ROS world (x east, y north, z up, metres); camera optical frame REP 103 (x right, y down,
z forward). ``Extrinsics.rotation`` has the optical axes in the world as columns, so
``X_world = R @ X_optical + position``.

Sources of a calibration (``method``):
 * ``simulated_renderer`` - derived from the twin's renderer configuration: fixed cameras from the scene
   (position, yaw, pitch, vertical FOV; square pixels), onboard cameras from the URDF mount export
   (amr.cameras.json) composed with the robot pose. Cross-checked against the projection the renderer
   reports in every frame header (``from_frame_header``).
 * ``opencv_checkerboard`` - a physical camera calibrated with ``scripts/calibrate_camera.py`` (OpenCV
   ``calibrateCamera`` on checkerboard images, then ``solvePnP`` on surveyed floor points for the pose).
A physical camera without such data has no valid calibration; it is never assumed calibrated.
"""
from dataclasses import asdict, dataclass, field
import hashlib
import json
import math
from pathlib import Path
import time
import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    distortion: tuple = (0., 0., 0., 0., 0.)   # OpenCV k1, k2, p1, p2, k3

    @property
    def K(self):
        return np.array([[self.fx, 0., self.cx], [0., self.fy, self.cy], [0., 0., 1.]])

    def scaled(self, width, height):
        """Same camera at another image size (pixel grid rescaled)."""
        sx, sy = width/self.width, height/self.height
        return Intrinsics(self.fx*sx, self.fy*sy, self.cx*sx, self.cy*sy, int(width), int(height), tuple(self.distortion))

    @classmethod
    def from_vertical_fov(cls, vfov, width, height):
        fy = (height/2)/math.tan(vfov/2)
        return cls(fy, fy, width/2, height/2, int(width), int(height))

    @classmethod
    def from_horizontal_fov(cls, hfov, width, height):
        fx = (width/2)/math.tan(hfov/2)
        return cls(fx, fx, width/2, height/2, int(width), int(height))


@dataclass(frozen=True)
class Extrinsics:
    rotation: tuple      # 3×3 row-major; columns = optical x, y, z in the world
    position: tuple      # camera centre in the world

    @property
    def R(self):
        return np.asarray(self.rotation, float).reshape(3, 3)

    @property
    def t(self):
        return np.asarray(self.position, float)


def _axes_from_yaw_pitch(yaw, pitch):
    """Optical axes of a camera aimed by yaw (about +z from +x) and pitch (depression, positive down)."""
    c, s, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    forward = np.array([cp*c, cp*s, -sp])
    right = np.array([s, -c, 0.])
    up = np.array([sp*c, sp*s, cp])
    return np.column_stack([right, -up, forward])          # optical x, y (down), z


def _quat_matrix(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class CameraModel:
    def __init__(self, intrinsics: Intrinsics, extrinsics: Extrinsics):
        self.intrinsics, self.extrinsics = intrinsics, extrinsics
        self.K, self.R, self.t = intrinsics.K, extrinsics.R, extrinsics.t
        self.K_inv = np.linalg.inv(self.K)
        self.distorted = any(abs(d) > 0 for d in intrinsics.distortion)

    # ---------------------------------------------------------------- projection
    def project(self, points_world):
        """Pixels (N×2) and depth along the optical axis (N) of world points; depth <= 0 is behind."""
        p = np.asarray(points_world, float).reshape(-1, 3)
        cam = (p-self.t)@self.R                                # world → optical (R orthonormal)
        depth = cam[:, 2]
        if self.distorted:
            import cv2
            pix, _ = cv2.projectPoints(cam.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K, np.asarray(self.intrinsics.distortion))
            return pix.reshape(-1, 2), depth
        with np.errstate(divide='ignore', invalid='ignore'):
            uv = (cam@self.K.T)[:, :2]/depth[:, None]
        return uv, depth

    def rays(self, pixels):
        """Unit ray directions in the world through pixel centres (N×2, continuous pixel coordinates)."""
        uv = np.asarray(pixels, float).reshape(-1, 2)
        if self.distorted:
            import cv2
            norm = cv2.undistortPoints(uv.reshape(-1, 1, 2), self.K, np.asarray(self.intrinsics.distortion)).reshape(-1, 2)
            d = np.column_stack([norm, np.ones(len(norm))])
        else:
            d = np.column_stack([uv, np.ones(len(uv))])@self.K_inv.T
        d = d@self.R.T
        return d/np.linalg.norm(d, axis=1, keepdims=True)

    def ground_points(self, pixels, plane_z=0., min_depression=.02):
        """Intersections of pixel rays with the plane z = plane_z: (N×2 points, N bool valid).

        Invalid: the ray does not descend towards the plane by at least ``min_depression`` (sin of the
        angle below the horizon), i.e. it points at or above the horizon."""
        d = self.rays(pixels)
        valid = d[:, 2] < -min_depression
        with np.errstate(divide='ignore', invalid='ignore'):
            s = (plane_z-self.t[2])/d[:, 2]
        valid &= s > 0
        pts = self.t[None, :2]+d[:, :2]*s[:, None]
        pts[~valid] = np.nan
        return pts, valid

    def homography(self, plane_z=0.):
        """3×3 H mapping homogeneous floor points (x, y, 1) on z = plane_z to pixels (undistorted)."""
        Rt = self.R.T                                            # world → optical
        tc = -Rt@self.t
        H = self.K@np.column_stack([Rt[:, 0], Rt[:, 1], Rt[:, 2]*plane_z+tc])
        return H/H[2, 2]

    def ground_from_homography(self, pixels, plane_z=0.):
        H_inv = np.linalg.inv(self.homography(plane_z))
        uv = np.column_stack([np.asarray(pixels, float).reshape(-1, 2), np.ones(len(np.asarray(pixels).reshape(-1, 2)))])
        w = uv@H_inv.T
        return w[:, :2]/w[:, 2:3]

    def footprint(self, max_range, plane_z=0., samples=24):
        """Floor polygon seen by the camera, clipped to ``max_range`` metres from the camera (world)."""
        w, h = self.intrinsics.width, self.intrinsics.height
        border = [(u, h-1) for u in np.linspace(0, w-1, samples)]
        border += [(w-1, v) for v in np.linspace(h-1, 0, samples)]
        border += [(u, 0) for u in np.linspace(w-1, 0, samples)]
        border += [(0, v) for v in np.linspace(0, h-1, samples)]
        pts, valid = self.ground_points(np.array(border), plane_z)
        cx, cy = self.t[:2]
        out = []
        d_all = self.rays(np.array(border))
        for (u, v), p, ok, d in zip(border, pts, valid, d_all):
            if ok and math.hypot(p[0]-cx, p[1]-cy) <= max_range:
                out.append((float(p[0]), float(p[1])))
            else:
                # Ray at or above the horizon, or beyond range: the range limit along its bearing.
                bearing = math.atan2(d[1], d[0])
                if math.hypot(d[0], d[1]) > 1e-6:
                    out.append((cx+max_range*math.cos(bearing), cy+max_range*math.sin(bearing)))
        return out

    def depression(self, pixels):
        return -self.rays(pixels)[:, 2]


# -------------------------------------------------------------------- model constructors
def fixed_from_scene(cam, width=None, height=None):
    """Simulated fixed camera from its scene record (renderer: vertical FOV, square pixels)."""
    width = int(width or cam['resolution'][0])
    height = int(height or cam['resolution'][1])
    intr = Intrinsics.from_vertical_fov(cam['vertical_fov'], width, height)
    R = _axes_from_yaw_pitch(cam['yaw'], cam['pitch'])
    return CameraModel(intr, Extrinsics(tuple(R.ravel()), tuple(map(float, cam['position']))))


def mount_transform(mount):
    """base_link → optical frame of an onboard camera (URDF export): (R 3×3, t 3)."""
    qx, qy, qz, qw = mount['quaternion_xyzw']
    return _quat_matrix(qx, qy, qz, qw), np.asarray(mount['position'], float)


def onboard_model(mount, base, width=None, height=None):
    """Onboard camera at robot base pose ``base`` = (x, y, z, yaw) in the world (square pixels, horizontal
    FOV from the URDF; the vertical FOV follows from the image size, as the renderer and Gazebo do)."""
    width = int(width or mount['resolution'][0])
    height = int(height or mount['resolution'][1])
    intr = Intrinsics.from_horizontal_fov(mount['horizontal_fov'], width, height)
    R_bc, t_bc = mount_transform(mount)
    x, y, z, yaw = base
    c, s = math.cos(yaw), math.sin(yaw)
    R_wb = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    R = R_wb@R_bc
    t = R_wb@t_bc+np.array([x, y, z])
    return CameraModel(intr, Extrinsics(tuple(R.ravel()), tuple(t)))


def from_frame_header(camera):
    """The projection the renderer reports for a frame (render worker ``camera`` header)."""
    i = camera['intrinsics']
    intr = Intrinsics(i['fx'], i['fy'], i['cx'], i['cy'], int(i['width']), int(i['height']), tuple(i.get('distortion', (0,)*5)))
    R = np.column_stack([np.asarray(a, float) for a in camera['optical_axes_world']])
    return CameraModel(intr, Extrinsics(tuple(R.ravel()), tuple(map(float, camera['position_world']))))


def model_difference_px(a, b, points_world):
    """Max pixel distance between two camera models' projections of the same world points (in front)."""
    pa, da = a.project(points_world)
    pb, db = b.project(points_world)
    keep = (da > .1) & (db > .1)
    if not keep.any():
        return None
    return float(np.max(np.linalg.norm(pa[keep]-pb[keep], axis=1)))


# -------------------------------------------------------------------- persistence
@dataclass
class Calibration:
    """A versioned calibration record of one source (JSON-serialisable)."""
    source_id: str
    source_kind: str                     # sim_fixed | sim_onboard | physical
    method: str                          # simulated_renderer | opencv_checkerboard | manual
    intrinsics: dict
    extrinsics: dict | None              # fixed cameras: world pose; onboard: None (mount + robot pose)
    mount: dict | None = None            # onboard: base_link → optical (URDF export)
    ground_plane_z: float = 0.
    homography: list | None = None
    reprojection_error_px: float | None = None
    reprojection_points: int = 0
    valid: bool = True
    validity_reason: str | None = None
    created_at: str = field(default_factory=lambda: time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()))
    notes: str = ''
    version: str = ''

    def content_hash(self):
        body = {k: v for k, v in asdict(self).items() if k not in ('version', 'created_at')}
        return hashlib.sha256(json.dumps(body, sort_keys=True, default=float).encode()).hexdigest()[:16]

    def finalize(self):
        self.version = self.content_hash()
        return self

    def to_json(self):
        return json.dumps(asdict(self), indent=1, default=float)

    def model(self, base=None):
        intr = Intrinsics(**{k: (tuple(v) if k == 'distortion' else v) for k, v in self.intrinsics.items()})
        if self.extrinsics is not None:
            e = self.extrinsics
            return CameraModel(intr, Extrinsics(tuple(np.asarray(e['rotation'], float).ravel()), tuple(e['position'])))
        if self.mount is None or base is None:
            raise ValueError(f'{self.source_id}: onboard calibration needs the robot base pose')
        m = dict(self.mount, resolution=[intr.width, intr.height])
        model = onboard_model(m, base, intr.width, intr.height)
        return CameraModel(intr, model.extrinsics)


def calibration_for_fixed(cam, width, height, notes=''):
    model = fixed_from_scene(cam, width, height)
    intr = asdict(model.intrinsics)
    intr['distortion'] = list(intr['distortion'])
    return Calibration(source_id=cam['id'], source_kind='sim_fixed', method='simulated_renderer', intrinsics=intr,
                       extrinsics={'rotation': model.R.tolist(), 'position': model.t.tolist()},
                       homography=model.homography().tolist(), notes=notes or 'derived from the scene camera record and '
                       'the render worker projection (vertical FOV, square pixels, no distortion)').finalize()


def calibration_for_onboard(robot_id, mount, width, height, notes=''):
    intr = asdict(Intrinsics.from_horizontal_fov(mount['horizontal_fov'], width, height))
    intr['distortion'] = list(intr['distortion'])
    return Calibration(source_id=robot_id, source_kind='sim_onboard', method='simulated_renderer', intrinsics=intr,
                       extrinsics=None, mount={'position': list(mount['position']), 'quaternion_xyzw': list(mount['quaternion_xyzw']),
                                               'horizontal_fov': mount['horizontal_fov'], 'frame_id': mount.get('frame_id')},
                       notes=notes or 'URDF mount (amr.cameras.json) composed with the robot pose of each frame').finalize()


class CalibrationStore:
    """Versioned calibration files: <root>/<source_id>/<version>.json and <source_id>/active.json."""

    def __init__(self, root):
        self.root = Path(root)

    def save(self, calibration, activate=True):
        calibration.finalize()
        d = self.root/calibration.source_id
        d.mkdir(parents=True, exist_ok=True)
        (d/f'{calibration.version}.json').write_text(calibration.to_json())
        if activate:
            (d/'active.json').write_text(json.dumps({'version': calibration.version}))
        return calibration.version

    def load(self, source_id, version=None):
        d = self.root/source_id
        if version is None:
            pointer = d/'active.json'
            if not pointer.is_file():
                return None
            version = json.loads(pointer.read_text())['version']
        path = d/f'{version}.json'
        if not path.is_file():
            return None
        data = json.loads(path.read_text())
        return Calibration(**data)

    def versions(self, source_id):
        d = self.root/source_id
        return sorted(p.stem for p in d.glob('*.json') if p.stem != 'active') if d.is_dir() else []
