#!/usr/bin/env python3
"""Camera coverage report (Phase 15): the 8 fixed cameras and the 3 onboard cameras.

    .venv/bin/python scripts/coverage_report.py [--scene <scene.json>] [--compare <older scene.json>] \
        [--events data/sequences_fixed/metadata/events.json ...] --out ../evidence/phase15/coverage

Writes coverage_report.json and coverage_map.png (geometric vs effective floor coverage, camera footprints) to
--out. With --compare, the same analysis of an older scene (e.g. before a camera re-orientation) is reported
next to it (camera by camera, floor and corridor totals, and which annotated blockage positions each scene
covers). Definitions: atlas_vision/coverage_map.py (geometric = can appear in the image; effective = estimated
detection and localisation envelope of a 0.5 m object under the live projection rules). Effective coverage is
an estimate, not a detection guarantee.

Onboard cameras move with their robot: their coverage is reported as the floor footprint of one camera at a
nominal pose (robot on an open floor point, heading east), its area within the onboard projection range, and
the share of the free floor any AMR camera saw over a recorded set of robot poses when --poses is given.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from atlas_vision.calibration import fixed_from_scene, onboard_model  # noqa: E402
from atlas_vision.coverage_map import CoverageAnalysis  # noqa: E402
from atlas_vision.paths import SCENE  # noqa: E402

MOUNT = ROOT.parent/'web/digital-twin/public/robots/amr.cameras.json'


def polygon_area(poly):
    if len(poly) < 3:
        return 0.
    x, y = np.asarray(poly, float).T
    return float(abs(np.dot(x, np.roll(y, 1))-np.dot(y, np.roll(x, 1)))/2)


def analyse(scene, events):
    a = CoverageAnalysis(scene_path=str(scene))
    ids = sorted(a.cameras)
    cameras = []
    for cid in ids:
        c = a.cameras[cid]
        geo, eff = a.camera_grid(cid)
        m = a.models[cid]
        h = c['position'][2]
        vfov = c.get('vertical_fov', .9)
        bottom = c['pitch']+vfov/2
        cameras.append({'id': cid, 'label': c.get('label', cid), 'position': c['position'], 'yaw': c['yaw'], 'pitch': c['pitch'],
                        'near_field_blind_m': round(h/math.tan(bottom), 2) if bottom < math.pi/2 else 0.,
                        'floor_geometric_cells': int(geo[a.floor].sum()), 'floor_effective_cells': int(eff[a.floor].sum()),
                        'footprint_area_m2': round(polygon_area(a.footprint(m, a.max_range)), 1), 'zones': a.camera_zones(cid)})
    summary = a.summary(ids)
    corridor = [z for z in summary['zones'] if z['kind'] in ('corridor', 'segment')]
    out = {'scene': str(scene), 'scene_sha256': a.raw['metadata'].get('scene_sha256'), 'params': a.params, 'cameras': cameras,
           'floor_cells': summary['floor_cells'], 'floor_geometric': summary['floor_geometric'], 'floor_effective': summary['floor_effective'],
           'floor_overlap': summary['floor_overlap'], 'corridor_zones': summary['corridor_zones'],
           'corridor_effective_mean': summary['corridor_effective_mean'],
           'uncovered_corridor_zones': sorted(z['zone'] for z in corridor if z['class'] == 'none'),
           'partial_corridor_zones': sorted(z['zone'] for z in corridor if z['class'] == 'partial')}
    if events:
        rows = []
        for path in events:
            for e in json.loads(Path(path).read_text()):
                pt = np.array([[e['x'], e['y']]])
                seen = {cid: tuple(bool(v[0]) for v in a.evaluate_points(cid, pt)) for cid in ids}
                rows.append({'set': Path(path).parents[1].name, 'event_id': e['event_id'], 'zone': e['zone'], 'kind': e['kind'],
                             'geometric': sorted(c for c, (g, _) in seen.items() if g), 'effective': sorted(c for c, (_, f) in seen.items() if f)})
        out['annotated_events'] = {'count': len(rows), 'geometric': sum(1 for r in rows if r['geometric']),
                                   'effective': sum(1 for r in rows if r['effective']), 'events': rows}
    return a, out


def onboard(a, mount_path=MOUNT, max_range=15.):
    mount = json.loads(Path(mount_path).read_text())['cameras'][0]
    m = onboard_model(mount, (0., 0., 0., 0.))
    poly = a.footprint(m, max_range)
    near = min(math.hypot(x, y) for x, y in poly) if poly else None
    return {'optics': {'horizontal_fov': mount['horizontal_fov'], 'resolution': mount['resolution'], 'mount_height_m': mount['position'][2]},
            'effective_range_m': max_range, 'footprint_at_nominal_pose': poly, 'footprint_area_m2': round(polygon_area(poly), 1),
            'nearest_floor_point_m': round(near, 2) if near is not None else None,
            'cameras': ['onboard:amr_01', 'onboard:amr_02', 'onboard:amr_03'],
            'note': 'mobile: coverage follows the robot; the live footprint of each AMR camera is drawn by the 3D twin coverage overlay'}


def plot(a, report, path, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    geo, eff = a.union(sorted(a.cameras))
    g = a.grid
    cls = np.full(len(a.cells), np.nan)
    cls[a.floor] = 0
    cls[a.floor & (geo > 0)] = 1
    cls[a.floor & (eff == 1)] = 2
    cls[a.floor & (eff >= 2)] = 3
    img = cls.reshape(g['ny'], g['nx'])
    fig, ax = plt.subplots(figsize=(14, 10.5), dpi=110)
    ax.set_facecolor('#1b2330')
    cmap = ListedColormap(['#5d2431', '#a5782c', '#2f9e62', '#36d1b6'])
    ax.imshow(img, origin='lower', cmap=cmap, vmin=0, vmax=3, interpolation='nearest',
              extent=[g['x0'], g['x0']+g['nx']*g['resolution'], g['y0'], g['y0']+g['ny']*g['resolution']])
    for c in report['cameras']:
        cam = a.cameras[c['id']]
        x, y = cam['position'][:2]
        fp = a.footprint(a.models[c['id']], a.max_range)
        if fp:
            px, py = zip(*(fp+[fp[0]]))
            ax.plot(px, py, color='#e8f6ff', lw=.8, alpha=.7)
        ax.plot([x, x+8*math.cos(cam['yaw'])], [y, y+8*math.sin(cam['yaw'])], color='#ffffff', lw=1.5)
        ax.scatter([x], [y], s=40, color='#ffffff', zorder=3)
        ax.annotate(cam.get('label', c['id']).split(' · ')[0], (x, y), xytext=(4, 4), textcoords='offset points', color='white', fontsize=8)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color='#36d1b6', label='efetiva, 2+ câmeras'), Patch(color='#2f9e62', label='efetiva (estimativa de detecção)'),
                       Patch(color='#a5782c', label='só geométrica'), Patch(color='#5d2431', label='sem cobertura fixa')],
              loc='lower left', fontsize=8, framealpha=.85)
    ax.set_title(f"{title}: piso livre — geométrica {report['floor_geometric']*100:.1f} %, efetiva {report['floor_effective']*100:.1f} %; "
                 f"corredores {report['corridor_zones']}", fontsize=10)
    ax.set_xlabel('x (m, leste)')
    ax.set_ylabel('y (m, norte)')
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--scene', default=str(SCENE))
    p.add_argument('--compare', help='an older scene file to report next to --scene')
    p.add_argument('--events', nargs='*', default=[], help='metadata/events.json of annotated sequences')
    p.add_argument('--out', required=True)
    a = p.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    analysis, report = analyse(a.scene, a.events)
    report['onboard'] = onboard(analysis)
    plot(analysis, report, out/'coverage_map.png', 'Câmeras fixas (cena atual)')
    if a.compare:
        old_analysis, old = analyse(a.compare, a.events)
        plot(old_analysis, old, out/'coverage_map_before.png', 'Câmeras fixas (antes)')
        report['before'] = old
        report['delta'] = {'floor_geometric': round(report['floor_geometric']-old['floor_geometric'], 4),
                           'floor_effective': round(report['floor_effective']-old['floor_effective'], 4),
                           'cameras': {c['id']: {'pitch': [o['pitch'], c['pitch']], 'near_field_blind_m': [o['near_field_blind_m'], c['near_field_blind_m']],
                                                 'floor_effective_cells': [o['floor_effective_cells'], c['floor_effective_cells']],
                                                 'floor_geometric_cells': [o['floor_geometric_cells'], c['floor_geometric_cells']]}
                                       for c, o in zip(report['cameras'], old['cameras']) if c != o}}
        if 'annotated_events' in report:
            report['delta']['annotated_events'] = {k: [old['annotated_events'][k], report['annotated_events'][k]] for k in ('geometric', 'effective')}
    (out/'coverage_report.json').write_text(json.dumps(report, indent=1, ensure_ascii=False)+'\n')
    print(json.dumps({k: report[k] for k in ('floor_geometric', 'floor_effective', 'corridor_zones', 'uncovered_corridor_zones')}, ensure_ascii=False))
    if a.compare:
        print(json.dumps(report['delta'], ensure_ascii=False)[:2000])


if __name__ == '__main__':
    main()
