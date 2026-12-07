#!/usr/bin/env python3
"""Calibrate a physical camera for the perception service (Phase 9): intrinsics, then floor pose.

Two steps, both with OpenCV; the result is a versioned record in ``vision/calibrations/<source_id>/`` that
``atlas_vision.perception`` loads for that source (``CalibrationStore``). Without it a physical source produces
detections but no world positions (and no occupancy evidence): a camera is never assumed calibrated.

1. Intrinsics, from checkerboard views (20+ views covering the whole image, several tilts):

    python scripts/calibrate_camera.py intrinsics --images 'captures/cam_a/*.png' --board 9x6 --square 0.025 \
        --out calibrations/cam_a.intrinsics.json
    python scripts/calibrate_camera.py intrinsics --device 0 --board 9x6 --square 0.025 --views 25 --out ...

   ``--board`` counts INNER corners (columns x rows). Writes K, distortion, RMS and per-view reprojection errors;
   views with an error above ``--max-view-error`` are dropped and the calibration repeated once.

2. Pose in the world frame of the twin, from surveyed floor points (``solvePnP``):

    python scripts/calibrate_camera.py extrinsics --source-id usb:0 --intrinsics calibrations/cam_a.intrinsics.json \
        --points survey.csv [--image frame.png]

   ``survey.csv``: ``x,y,z,u,v`` per row (world metres, pixel column/row in an image of the calibrated size), at
   least 6 well-spread points on the floor, surveyed in the twin's world frame (scene coordinates). With
   ``--image`` the reprojected points are drawn into ``<out>.check.png`` for a visual check.

Acceptance (both must hold, otherwise the record is saved with ``valid: false`` and the reason): intrinsics RMS
≤ ``--max-rms`` (default 1.0 px) and floor reprojection error ≤ ``--max-floor-error`` (default 3.0 px) over ≥ 6
points. The record states method ``opencv_checkerboard``; it describes what was measured, nothing more. No physical
camera has been calibrated in this repository yet (no lab hardware was available): the tool is tested on synthetic
checkerboard projections (tests/test_calibrate_camera.py), not on a real lens.
"""
import argparse
import csv
import glob
import json
import sys
from pathlib import Path
import numpy as np

VISION = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION))


def board_points(cols, rows, square):
    obj = np.zeros((rows*cols, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)*square
    return obj


def find_corners(gray, cols, rows):
    import cv2
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(gray, (cols, rows), flags)
    if not ok:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)


def calibrate_views(views, size, cols, rows, square, max_view_error=None):
    """``views``: list of (name, corners Nx1x2). Returns the intrinsics report (dict)."""
    import cv2
    obj = board_points(cols, rows, square)

    def run(selected):
        rms, K, dist, rvecs, tvecs = cv2.calibrateCamera([obj]*len(selected), [c for _, c in selected], size, None, None)
        errors = []
        for (_, c), r, t in zip(selected, rvecs, tvecs):
            proj, _ = cv2.projectPoints(obj, r, t, K, dist)
            errors.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2)-c.reshape(-1, 2))**2, axis=1)))))
        return rms, K, dist, errors

    if len(views) < 3:
        raise ValueError(f'{len(views)} usable checkerboard views; at least 3 needed (20+ recommended)')
    rms, K, dist, errors = run(views)
    dropped = []
    if max_view_error is not None and any(e > max_view_error for e in errors):
        keep = [v for v, e in zip(views, errors) if e <= max_view_error]
        dropped = [v[0] for v, e in zip(views, errors) if e > max_view_error]
        if len(keep) >= 3:
            views = keep
            rms, K, dist, errors = run(views)
    d = dist.ravel().tolist()+[0.]*5
    return {'width': int(size[0]), 'height': int(size[1]), 'fx': float(K[0, 0]), 'fy': float(K[1, 1]), 'cx': float(K[0, 2]),
            'cy': float(K[1, 2]), 'distortion': d[:5], 'rms_px': float(rms), 'views': [n for n, _ in views],
            'view_errors_px': [round(e, 4) for e in errors], 'dropped_views': dropped,
            'board': {'inner_corners': [cols, rows], 'square_m': square}}


def collect_images(pattern, cols, rows):
    import cv2
    views, size = [], None
    for path in sorted(glob.glob(pattern)):
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        if size is None:
            size = (img.shape[1], img.shape[0])
        elif size != (img.shape[1], img.shape[0]):
            raise ValueError(f'{path}: {img.shape[1]}x{img.shape[0]} differs from {size[0]}x{size[1]}')
        corners = find_corners(img, cols, rows)
        if corners is not None:
            views.append((Path(path).name, corners))
        else:
            print(f'  no board found: {path}')
    return views, size


def collect_device(device, cols, rows, count, interval_s=1.5):
    import time
    import cv2
    cap = cv2.VideoCapture(int(device) if str(device).isdigit() else device)
    if not cap.isOpened():
        raise IOError(f'camera {device} could not be opened')
    views, size, last = [], None, 0.
    try:
        while len(views) < count:
            ok, bgr = cap.read()
            if not ok:
                raise IOError('camera stream interrupted')
            if time.time()-last < interval_s:
                continue
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            size = (gray.shape[1], gray.shape[0])
            corners = find_corners(gray, cols, rows)
            if corners is not None:
                views.append((f'frame_{len(views):03d}', corners))
                last = time.time()
                print(f'  view {len(views)}/{count}: move the board to a new position/tilt')
    finally:
        cap.release()
    return views, size


def read_survey(path):
    rows = list(csv.DictReader(open(path)))
    world = np.array([[float(r['x']), float(r['y']), float(r.get('z') or 0.)] for r in rows], float)
    pixels = np.array([[float(r['u']), float(r['v'])] for r in rows], float)
    return world, pixels


def solve_pose(intr, world, pixels):
    """World pose of the camera from surveyed points: (rotation 3x3 optical axes as columns, position, per-point error)."""
    import cv2
    K = np.array([[intr['fx'], 0, intr['cx']], [0, intr['fy'], intr['cy']], [0, 0, 1]], float)
    dist = np.asarray(intr['distortion'], float)
    if len(world) < 4:
        raise ValueError(f'{len(world)} surveyed points; solvePnP needs at least 4 (6+ for acceptance)')
    ok, rvec, tvec = cv2.solvePnP(world, pixels, K, dist, flags=cv2.SOLVEPNP_ITERATIVE if len(world) >= 6 else cv2.SOLVEPNP_EPNP)
    if not ok:
        raise ValueError('solvePnP failed')
    rvec, tvec = cv2.solvePnPRefineLM(world, pixels, K, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(world, rvec, tvec, K, dist)
    err = np.linalg.norm(proj.reshape(-1, 2)-pixels, axis=1)
    R_cw, _ = cv2.Rodrigues(rvec)                 # world → camera
    rotation = R_cw.T                              # optical axes in the world (columns)
    position = (-R_cw.T@tvec).ravel()
    return rotation, position, err


def cmd_intrinsics(args):
    cols, rows = map(int, args.board.lower().split('x'))
    views, size = (collect_images(args.images, cols, rows) if args.images else collect_device(args.device, cols, rows, args.views))
    if size is None:
        raise SystemExit('no image read')
    report = calibrate_views(views, size, cols, rows, args.square, args.max_view_error)
    report['accepted'] = report['rms_px'] <= args.max_rms
    report['note'] = 'OpenCV calibrateCamera on checkerboard views; physical lens measurement'
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(report, indent=1))
    print(json.dumps({k: report[k] for k in ('width', 'height', 'fx', 'fy', 'cx', 'cy', 'rms_px', 'accepted')}, indent=1))
    print(f'{len(report["views"])} views used, {len(report["dropped_views"])} dropped → {args.out}')


def cmd_extrinsics(args):
    from atlas_vision.calibration import Calibration, CalibrationStore, CameraModel, Extrinsics, Intrinsics
    intr = json.loads(Path(args.intrinsics).read_text())
    world, pixels = read_survey(args.points)
    rotation, position, err = solve_pose(intr, world, pixels)
    floor_err = float(np.sqrt(np.mean(err**2)))
    reasons = []
    if intr['rms_px'] > args.max_rms:
        reasons.append(f'intrinsics RMS {intr["rms_px"]:.2f} px > {args.max_rms}')
    if len(world) < 6:
        reasons.append(f'{len(world)} surveyed points < 6')
    if floor_err > args.max_floor_error:
        reasons.append(f'floor reprojection RMS {floor_err:.2f} px > {args.max_floor_error}')
    keys = ('fx', 'fy', 'cx', 'cy', 'width', 'height', 'distortion')
    model = CameraModel(Intrinsics(**{k: (tuple(intr[k]) if k == 'distortion' else intr[k]) for k in keys}),
                        Extrinsics(tuple(rotation.ravel()), tuple(position)))
    cal = Calibration(source_id=args.source_id, source_kind='physical', method='opencv_checkerboard',
                      intrinsics={k: intr[k] for k in keys}, extrinsics={'rotation': rotation.tolist(), 'position': position.tolist()},
                      ground_plane_z=args.plane_z, homography=model.homography(args.plane_z).tolist(),
                      reprojection_error_px=round(floor_err, 3), reprojection_points=int(len(world)), valid=not reasons,
                      validity_reason='; '.join(reasons) or None,
                      notes=(args.notes or '')+f' intrinsics {Path(args.intrinsics).name} (RMS {intr["rms_px"]:.3f} px, '
                      f'{len(intr.get("views", ()))} views); pose from {len(world)} surveyed floor points')
    store = CalibrationStore(Path(args.store))
    version = store.save(cal, activate=not reasons or args.activate_invalid)
    print(json.dumps({'source_id': cal.source_id, 'version': version, 'valid': cal.valid, 'reason': cal.validity_reason,
                      'camera_position_m': [round(float(v), 3) for v in position], 'floor_error_rms_px': round(floor_err, 3),
                      'per_point_error_px': [round(float(e), 2) for e in err]}, indent=1))
    if args.image:
        import cv2
        img = cv2.imread(args.image)
        proj, _ = model.project(world)
        for (u, v), (pu, pv) in zip(pixels, proj):
            cv2.circle(img, (int(u), int(v)), 6, (0, 255, 0), 2)
            cv2.drawMarker(img, (int(pu), int(pv)), (0, 0, 255), cv2.MARKER_CROSS, 12, 2)
        out = Path(args.store)/args.source_id/f'{version}.check.png'
        cv2.imwrite(str(out), img)
        print(f'check image (green: surveyed, red: reprojected) → {out}')
    if reasons:
        raise SystemExit(f'calibration NOT accepted: {cal.validity_reason}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('intrinsics')
    g = a.add_mutually_exclusive_group(required=True)
    g.add_argument('--images', help="glob of checkerboard images, e.g. 'captures/*.png'")
    g.add_argument('--device', help='camera index or /dev/videoN (interactive capture)')
    a.add_argument('--board', required=True, help='inner corners COLSxROWS, e.g. 9x6')
    a.add_argument('--square', type=float, required=True, help='square side, metres')
    a.add_argument('--views', type=int, default=25)
    a.add_argument('--max-view-error', type=float, default=1.5)
    a.add_argument('--max-rms', type=float, default=1.0)
    a.add_argument('--out', required=True)
    a.set_defaults(func=cmd_intrinsics)
    e = sub.add_parser('extrinsics')
    e.add_argument('--source-id', required=True, help='perception source id, e.g. usb:0 or rtsp:dock_a')
    e.add_argument('--intrinsics', required=True)
    e.add_argument('--points', required=True, help='CSV x,y,z,u,v of surveyed floor points')
    e.add_argument('--image', help='frame the pixels were picked in (writes a check image)')
    e.add_argument('--plane-z', type=float, default=0.)
    e.add_argument('--max-rms', type=float, default=1.0)
    e.add_argument('--max-floor-error', type=float, default=3.0)
    e.add_argument('--store', default=str(VISION/'calibrations'))
    e.add_argument('--notes', default='')
    e.add_argument('--activate-invalid', action='store_true', help='make an unaccepted record active (it stays valid: false)')
    e.set_defaults(func=cmd_extrinsics)
    args = ap.parse_args()
    args.func(args)


if __name__ == '__main__':
    main()
