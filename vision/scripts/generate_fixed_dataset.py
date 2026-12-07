#!/usr/bin/env python3
"""Synthetic fixed-industrial-camera dataset and annotated sequences (Phase 13 dataset completion).

    source /opt/ros/jazzy/setup.bash && source ../install/setup.bash
    uv run python scripts/generate_fixed_dataset.py --sessions 24 --steps 8 --dt 2.0 --output data/synthetic_fixed
    uv run python scripts/generate_fixed_dataset.py --sessions 12 --steps 90 --dt 0.333 --events 2 \
        --cameras cam_06,cam_07 --split-all test --output data/sequences_fixed --seed 9001

Why: the onboard-camera model (Phase 7) does not transfer to the high, oblique views of the scene's fixed
cameras (evidence/perception/fixed_probe: pallet/box recall ~0). This generator renders those views from the
lite engine's exact state (same worker, same instance-ID ground truth as generate_dataset.py) and adds what
operational evaluation needs: temporally consistent sequences (consecutive engine steps per session, the
instance id of every object = track ground truth), scripted blockage events (an object placed in a corridor
zone a camera monitors at a known time and removed later: ground-truth blockage start/end), object world
positions and per-zone ground-truth occupancy. Splits are per session (never per frame). Ground truth is
written for training/evaluation only; nothing here reaches the live pipeline.

Output: images/{split}/*.jpg, labels/{split}/*.txt (YOLO), metadata/frames.jsonl (one record per image:
camera, sequence, step, sim time, calibration, objects with instance ids, world positions, zone occupancy,
active events), metadata/events.json (blockage intervals), metadata/generation.json (config, hashes, seeds).
"""
import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path
import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from atlas_vision import annotate, calibration, classes, scenarios  # noqa: E402
from atlas_vision.paths import SCENE, VISION  # noqa: E402
from atlas_vision.render_worker import RenderWorker  # noqa: E402
from generate_dataset import SPLITS, assign_splits, git_commit, object_positions  # noqa: E402


def monitored_zones(scene, zones, heightmap, cam, width, height, max_range=35., min_coverage=.5):
    """Corridor/segment zones the camera sees (fraction of visible sample points >= min_coverage)."""
    model = calibration.fixed_from_scene(cam, width, height)
    x, y, z = cam['position']
    out = {}
    for zone in zones:
        if zone.kind == 'station':
            continue
        pts = zone.samples
        uv, d = model.project(np.column_stack([pts, np.full(len(pts), .3)]))
        inside = (d > 0) & (uv[:, 0] >= 0) & (uv[:, 0] < width) & (uv[:, 1] >= 0) & (uv[:, 1] < height) \
            & (np.hypot(pts[:, 0]-x, pts[:, 1]-y) < max_range)
        frac = float((heightmap.visible((x, y, z), pts) & inside).mean())
        if frac >= min_coverage:
            out[zone.id] = round(frac, 3)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--sessions', type=int, default=24)
    p.add_argument('--steps', type=int, default=8, help='frames per camera per session (a sequence)')
    p.add_argument('--dt', type=float, default=2.0, help='simulated seconds between consecutive frames')
    p.add_argument('--events', type=int, default=1, help='scripted blockage events per session (monitored corridors)')
    p.add_argument('--cameras', default='all')
    p.add_argument('--event-zones', default=None,
                   help='comma-separated zones for scripted events (default: the zones the rendered cameras monitor). Phase 15: '
                        'pins the event population so that the same seed reproduces the same events under another camera '
                        'configuration (regression comparison) or draws a new, independent set from the same population.')
    p.add_argument('--width', type=int, default=1280)
    p.add_argument('--height', type=int, default=720)
    p.add_argument('--seed', type=int, default=4242)
    p.add_argument('--split-all', choices=SPLITS, help='put every session in one split (evaluation sequences)')
    p.add_argument('--output', default=str(VISION/'data/synthetic_fixed'))
    p.add_argument('--browser', default='auto')
    p.add_argument('--port', type=int, default=8766)
    p.add_argument('--jpeg-quality', type=int, default=92)
    p.add_argument('--overwrite', action='store_true')
    a = p.parse_args()
    from atlas_scene.scene import Scene
    from atlas_scene.visibility import HeightMap
    from atlas_scene.zones import load_zones
    from amr_lite_sim import robot_model
    config = yaml.safe_load((VISION/'configs/generation.yaml').read_text())
    run_config = {'base': config, 'args': {k: v for k, v in vars(a).items() if k not in ('output', 'overwrite', 'browser', 'port')}}
    config_hash = hashlib.sha256(json.dumps(run_config, sort_keys=True).encode()).hexdigest()[:16]
    out = Path(a.output)
    if out.exists() and any(out.rglob('*.jpg')) and not a.overwrite:
        sys.exit(f'{out} already holds images; use --overwrite or another --output')
    for kind in ('images', 'labels'):
        for split in SPLITS:
            d = out/kind/split
            d.mkdir(parents=True, exist_ok=True)
            for old in d.iterdir():
                old.unlink()
    (out/'metadata').mkdir(parents=True, exist_ok=True)
    scene = Scene.load(str(SCENE))
    model = robot_model.load()
    zones = load_zones(scene.raw)
    zone_by_id = {z.id: z for z in zones}
    heightmap = HeightMap(scene)
    cams = [c for c in scene.raw['cameras'] if a.cameras in ('all', '') or c['id'] in a.cameras.split(',')]
    coverage = {c['id']: monitored_zones(scene, zones, heightmap, c, a.width, a.height) for c in cams}
    event_zones = sorted({z for cov in coverage.values() for z in cov}) if not a.event_zones else sorted(a.event_zones.split(','))
    unknown = set(event_zones)-set(zone_by_id)
    if unknown:
        sys.exit(f'unknown event zones: {sorted(unknown)}')
    # ground-truth occupancy for every zone an event can use AND every zone a camera monitors (false-positive scoring)
    occupancy_zones = sorted(set(event_zones) | {z for cov in coverage.values() for z in cov})
    split_of = {s: a.split_all for s in range(a.sessions)} if a.split_all else assign_splits(a.sessions, config['split'], a.seed)
    names = classes.names()
    robots = [s['robot_id'] for s in scene.section('spawns') if s['active']]
    t0 = time.monotonic()
    events_out, written = [], 0
    generation = {'kind': 'fixed_camera_sequences', 'seed': a.seed, 'config': run_config, 'config_sha256_16': config_hash,
                  'scene_sha256': scene.scene_sha256, 'git_commit': git_commit(), 'cameras': [c['id'] for c in cams],
                  'resolution': [a.width, a.height], 'coverage': coverage, 'event_zones': event_zones,
                  'camera_poses': {c['id']: {k: c[k] for k in ('position', 'yaw', 'pitch', 'horizontal_fov', 'vertical_fov')} for c in cams},
                  'classes': names, 'sessions': {}}
    with RenderWorker(port=a.port, mode=a.browser, log_path=str(out/'metadata/render_worker.log')) as worker, \
            open(out/'metadata/frames.jsonl', 'w') as records:
        if worker.hello['scene_sha256'] != scene.scene_sha256:
            sys.exit('render worker scene differs from the engine scene: rebuild the web bundle')
        generation['renderer'] = worker.hello
        for s in range(a.sessions):
            seed = scenarios.session_seed(a.seed, s)
            session = scenarios.Session(scene, model, config, seed, robots)
            rng = np.random.default_rng(seed+1)
            split = split_of[s]
            # Scripted blockage events: an object in a monitored corridor zone from step i0 to i1 (exclusive).
            planned = []
            for k in range(a.events if event_zones else 0):
                i0 = int(rng.integers(1, max(2, a.steps//3)))
                i1 = int(rng.integers(min(a.steps, i0+max(2, a.steps//3)), a.steps+1))
                planned.append({'event_id': f's{s:03d}_e{k}', 'zone': str(rng.choice(event_zones)), 'kind': str(rng.choice(['pallet', 'box', 'pallet', 'cone'])),
                                'start_step': i0, 'end_step': i1, 'obstacle_id': None})
            generation['sessions'][str(s)] = {'split': split, 'seed': seed, 'night': session.night, 'events': planned}
            for step in range(a.steps):
                if step:
                    session.advance(a.dt)
                for ev in planned:
                    if step == ev['start_step'] and ev['obstacle_id'] is None:
                        zone = zone_by_id[ev['zone']]
                        for _ in range(60):
                            x, y = zone.samples[rng.integers(len(zone.samples))]+rng.uniform(-.4, .4, 2)
                            ob, _ = session.world.add_obstacle(ev['kind'], float(x), float(y), float(rng.uniform(-math.pi, math.pi)))
                            if ob is not None:
                                ev.update(obstacle_id=ob.id, x=ob.x, y=ob.y, start_time=round(session.world.time, 3))
                                break
                        else:
                            ev['failed'] = 'no free spot in the zone'
                    if step == ev['end_step'] and ev['obstacle_id'] and 'end_time' not in ev:
                        session.world.remove_obstacle(ev['obstacle_id'])
                        ev['end_time'] = round(session.world.time, 3)
                state = session.state()
                positions = object_positions(session)
                kinds = {o.id: o.kind for o in session.world.obstacles.values()}
                kinds.update({k.id: 'person' for k in session.world.workers}); kinds.update({f.id: 'forklift' for f in session.world.forklifts})
                kinds.update({r: 'amr' for r in session.world.robots})
                occupancy = {}
                for zid in occupancy_zones:
                    inside = [oid for oid, (ox, oy) in positions.items() if oid in kinds and zone_by_id[zid].contains(ox, oy)]
                    if inside:
                        occupancy[zid] = inside
                active = [ev['event_id'] for ev in planned if ev.get('obstacle_id') and ev['start_step'] <= step < ev['end_step']]
                for cam in cams:
                    frame = worker.render({'type': 'render', 'camera_id': cam['id'], 'width': a.width, 'height': a.height,
                                           'night': session.night, 'ids': True, 'dt': a.dt, 'state': state})
                    labelled, ignored = annotate.boxes(frame, config['annotation']['min_pixels'], config['annotation']['min_box_side'])
                    name = f's{s:03d}_{cam["id"]}_t{step:03d}'
                    cv2.imwrite(str(out/'images'/split/f'{name}.jpg'), cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, a.jpeg_quality])
                    (out/'labels'/split/f'{name}.txt').write_text('\n'.join(annotate.yolo_lines(labelled, a.width, a.height))+('\n' if labelled else ''))
                    for o in labelled+ignored:
                        key = o['id'].rsplit('_box_', 1)[0].removesuffix('_pallet')
                        if key in positions:
                            o['world_xy'] = [round(positions[key][0], 3), round(positions[key][1], 3)]
                    records.write(json.dumps({
                        'image': f'images/{split}/{name}.jpg', 'label': f'labels/{split}/{name}.txt', 'split': split, 'session': s,
                        'sequence': f's{s:03d}_{cam["id"]}', 'camera_id': cam['id'], 'step': step, 'sim_time': round(frame.sim_time, 3),
                        'night': session.night, 'width': a.width, 'height': a.height, 'camera': frame.header['camera'],
                        'objects': labelled, 'ignored': ignored,
                        'world_objects': {oid: {'kind': kinds[oid], 'xy': [round(x, 3), round(y, 3)]} for oid, (x, y) in positions.items() if oid in kinds},
                        'zone_occupancy': {z: v for z, v in occupancy.items() if z in coverage[cam['id']]},
                        'monitored_zones': coverage[cam['id']], 'active_events': active, 'config_sha256_16': config_hash})+'\n')
                    written += 1
            for ev in planned:
                events_out.append({**ev, 'session': s, 'split': split})
            rate = written/(time.monotonic()-t0)
            print(f'session {s+1}/{a.sessions}: {written} frames, {rate:.1f} frames/s', flush=True)
    generation.update(frames=written, seconds=round(time.monotonic()-t0, 1), finished=time.strftime('%Y-%m-%dT%H:%M:%S%z'))
    (out/'metadata/events.json').write_text(json.dumps(events_out, indent=1))
    (out/'metadata/generation.json').write_text(json.dumps(generation, indent=1, default=str))
    print(f'{written} frames → {out}')


if __name__ == '__main__':
    main()
