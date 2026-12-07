#!/usr/bin/env python3
"""Probe the fixed industrial cameras: render, detect, compare with ground truth (Phase 9 audit tool).

    source /opt/ros/jazzy/setup.bash && source ../install/setup.bash
    uv run python scripts/probe_fixed_cameras.py --sessions 3 --output ../evidence/perception/fixed_probe

For each session (lite engine world with random objects, dataset-style) and each scene camera: renders an
RGB + instance-ID frame at the requested resolution, runs the trained detector, matches predictions to the
instance-mask ground truth (IoU >= 0.5), checks the calibration derived from the scene record against the
projection the renderer reports, and measures the floor projection error of matched detections against the
engine's object positions (ground truth used for evaluation only). Writes a JSON report + a few annotated frames.
"""
import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from atlas_vision import annotate, calibration, classes, projection, scenarios  # noqa: E402
from atlas_vision.matching import iou  # noqa: E402
from atlas_vision.paths import SCENE, VISION  # noqa: E402
from atlas_vision.render_worker import RenderWorker  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--sessions', type=int, default=3)
    p.add_argument('--width', type=int, default=1280)
    p.add_argument('--height', type=int, default=720)
    p.add_argument('--imgsz', type=int, nargs='+', default=[640, 960, 1280])
    p.add_argument('--conf', type=float, default=.25)
    p.add_argument('--model', default='runs/results/latest/checkpoints/best.pt')
    p.add_argument('--seed', type=int, default=7)
    p.add_argument('--output', default=str(VISION.parent/'evidence/perception/fixed_probe'))
    a = p.parse_args()
    from atlas_scene.scene import Scene
    from amr_lite_sim import robot_model
    from ultralytics import YOLO
    from atlas_vision.models import resolve_checkpoint
    out = Path(a.output); out.mkdir(parents=True, exist_ok=True)
    scene = Scene.load(str(SCENE)); model_r = robot_model.load()
    config = yaml.safe_load((VISION/'configs/generation.yaml').read_text())
    names = classes.names()
    ckpt = resolve_checkpoint(a.model)
    yolo = YOLO(str(ckpt))
    cams = scene.raw['cameras']
    stats = {s: defaultdict(lambda: {'gt': 0, 'tp': 0, 'fp': 0}) for s in a.imgsz}
    calib_diff, proj_err, proj_rej = [], defaultdict(list), defaultdict(int)
    with RenderWorker(port=8767, mode='auto') as worker:
        for s in range(a.sessions):
            session = scenarios.Session(scene, model_r, config, scenarios.session_seed(a.seed, s), [r for r in ('amr_01', 'amr_02', 'amr_03')])
            session.advance(5.)
            positions = {}
            w = session.world
            positions.update({k.id: (k.x, k.y) for k in w.workers}); positions.update({f.id: (f.pose[0], f.pose[1]) for f in w.forklifts})
            positions.update({o.id: (o.x, o.y) for o in w.obstacles.values()}); positions.update({r.id: (r.drive.x, r.drive.y) for r in w.robots.values()})
            for cam in cams:
                frame = worker.render({'type': 'render', 'camera_id': cam['id'], 'width': a.width, 'height': a.height, 'night': session.night,
                                       'ids': True, 'dt': .5, 'state': session.state()})
                derived = calibration.fixed_from_scene(cam, a.width, a.height)
                reported = calibration.from_frame_header(frame.header['camera'])
                grid = np.array([[x, y, 0.] for x in np.linspace(-60, 60, 13) for y in np.linspace(-45, 45, 10)])
                d = calibration.model_difference_px(derived, reported, grid)
                if d is not None:
                    calib_diff.append(d)
                labelled, _ = annotate.boxes(frame, 25, 4)
                for imgsz in a.imgsz:
                    r = yolo.predict(cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR), imgsz=imgsz, conf=a.conf, verbose=False, device=0)[0]
                    preds = [{'bbox_xyxy': [float(v) for v in b], 'class_id': int(c), 'label': names[int(c)], 'confidence': float(q)}
                             for b, c, q in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy(), r.boxes.conf.cpu().numpy())]
                    used = set()
                    for g in labelled:
                        stats[imgsz][g['kind']]['gt'] += 1
                        best, bi = 0, None
                        for i, q in enumerate(preds):
                            if i in used or q['class_id'] != g['class_id']:
                                continue
                            v = iou(g['bbox_xyxy'], q['bbox_xyxy'])
                            if v > best:
                                best, bi = v, i
                        if best >= .5:
                            used.add(bi); stats[imgsz][g['kind']]['tp'] += 1
                            if imgsz == a.imgsz[-1]:
                                obs, why = projection.project(derived, [preds[bi]], projection.ProjectionConfig(max_range_m=45))[0]
                                key = g['id'].rsplit('_box_', 1)[0].removesuffix('_pallet')
                                if obs is None:
                                    proj_rej[why] += 1
                                elif key in positions:
                                    proj_err[g['kind']].append((math.dist((obs.x, obs.y), positions[key]), obs.sigma_m))
                    for i, q in enumerate(preds):
                        if i not in used:
                            stats[imgsz][q['label']]['fp'] += 1
                    if s == 0 and imgsz == a.imgsz[-1]:
                        img = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
                        for g in labelled:
                            x0, y0, x1, y1 = g['bbox_xyxy']; cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 0), 1)
                        for q in preds:
                            x0, y0, x1, y1 = map(int, q['bbox_xyxy']); cv2.rectangle(img, (x0, y0), (x1, y1), (0, 0, 255), 2)
                            cv2.putText(img, f"{q['label']} {q['confidence']:.2f}", (x0, max(10, y0-3)), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255), 1)
                        cv2.imwrite(str(out/f"s{s}_{cam['id']}_{imgsz}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
            print(f'session {s} done', flush=True)
    report = {'model': str(ckpt), 'resolution': [a.width, a.height], 'conf': a.conf, 'sessions': a.sessions, 'cameras': [c['id'] for c in cams],
              'calibration_max_diff_px': {'max': max(calib_diff) if calib_diff else None, 'n': len(calib_diff)},
              'detection': {str(k): {c: dict(v, recall=round(v['tp']/v['gt'], 3) if v['gt'] else None,
                                             precision=round(v['tp']/(v['tp']+v['fp']), 3) if v['tp']+v['fp'] else None)
                                     for c, v in sorted(st.items())} for k, st in stats.items()},
              'projection_error_m': {c: {'n': len(v), 'median': round(float(np.median([e for e, _ in v])), 3),
                                         'p90': round(float(np.percentile([e for e, _ in v], 90)), 3),
                                         'median_sigma': round(float(np.median([s for _, s in v])), 3)} for c, v in proj_err.items() if v},
              'projection_rejections': dict(proj_rej),
              'note': 'Ground truth (instance masks, engine positions) used for evaluation only.'}
    (out/'report.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
