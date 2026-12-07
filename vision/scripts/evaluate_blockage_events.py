#!/usr/bin/env python3
"""Blockage-EVENT evaluation (Phase 14 quantitative criterion: >= 90 % of annotated blockage events detected).

    PYTHONPATH=../src/digital_twin_gateway:../src/atlas_scene uv run python scripts/evaluate_blockage_events.py \
        --run runs/results/2026-12-06_001 [--data data/sequences_fixed] [--device cuda]

What is measured is the OPERATIONAL outcome, not object-detection recall: every frame of the annotated fixed-camera
sequences goes through the same chain as the live service — the model (real inference), ByteTrack (SourceTracker),
ground projection with the frame's camera model (rejection rules included), fixed-camera coverage — and the
resulting observation batches are fed to the Gateway's own OccupancyManager (same code, default OccupancyConfig,
occupancy clock = simulation time of the frames). A predicted blockage is an interval during which a corridor zone is
BLOCKED. Ground truth comes only from the generator's metadata (metadata/events.json); it never reaches the chain.

Definitions
    Ground-truth blockage event   an object (pallet / box / cone) placed by the generator inside a monitored corridor
                                  zone at start_time and removed at end_time (simulation seconds), per session.
    Detection deadline            the event must be detected while the object is present: a predicted BLOCKED
                                  interval that starts in [start_time - 0.5 s, end_time] (no credit after removal).
    Zone matching                 the predicted zone is the annotated zone or an adjacent segment of the same
                                  corridor (<corridor>#NN ± 1): an object near a segment boundary lies in both.
    True positive                 a ground-truth event whose zone (± adjacent segment) is BLOCKED in the pipeline at some
                                  moment of the detection window; latency = predicted onset - start_time (simulation s).
                                  When the zone was already BLOCKED before the event because of ANOTHER real static
                                  object (ground-truth occupancy says so), the event is 'masked': operationally the
                                  lane is already closed. Masked events count as detected in `recall` and are excluded
                                  in `recall_strict` (only blockages whose onset falls in the window).
    False negative                a ground-truth event with no BLOCKED state of its zone during the window.
    Ground-truth static episode   any maximal interval during which the generator's per-frame zone occupancy holds a
                                  static object (pallet / box / cone) in a monitored zone: scripted events AND clutter
                                  placed from the session start. Episodes shorter than blockage_confirm_s + 2 s are not
                                  required to be detected (reported apart).
    False positive                a predicted BLOCKED interval that overlaps no ground-truth static episode of its zone
                                  (± adjacent): it would have closed a graph connection and raised an operational alert
                                  for nothing, so FP intervals = false operational alerts.
Event precision = predicted intervals overlapping a ground-truth static episode / all predicted intervals;
event recall = TP / annotated events; F1 from both.

Model selection never uses these sequences (they are a test set; Ultralytics picks best.pt on val).
Output: <run>/reports/blockage_events_<data name>_<device>.json
"""
import argparse
from collections import defaultdict
import hashlib
import json
import math
import re
import sys
import time
from pathlib import Path
import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from atlas_vision.calibration import from_frame_header  # noqa: E402
from atlas_vision.coverage import CoverageModel  # noqa: E402
from atlas_vision.paths import SCENE, VISION  # noqa: E402
from atlas_vision.perception import Detector  # noqa: E402
from atlas_vision.projection import ProjectionConfig, project  # noqa: E402
from atlas_vision.tracking import SourceTracker  # noqa: E402

try:
    from digital_twin_gateway.ops.settings import OccupancyConfig
    from digital_twin_gateway.world.occupancy import OccupancyManager
    from atlas_scene.zones import load_zones
except ImportError as error:  # pragma: no cover - environment hint
    sys.exit(f'{error}: run with PYTHONPATH=../src/digital_twin_gateway:../src/atlas_scene')

SEGMENT = re.compile(r'^(.*)#(\d+)$')


def adjacent(a, b):
    if a == b:
        return True
    ma, mb = SEGMENT.match(a), SEGMENT.match(b)
    return bool(ma and mb and ma.group(1) == mb.group(1) and abs(int(ma.group(2))-int(mb.group(2))) <= 1)


def percentile(values, q):
    return float(np.percentile(values, q)) if values else None


def run_session(frames, detector, coverage_model, zones, image_size, fps, projection, timings):
    occ = OccupancyManager(zones, OccupancyConfig())
    trackers, seq = {}, defaultdict(int)
    open_block, intervals, transitions = {}, [], []
    last_t = None
    for f in frames:
        source = f"fixed:{f['camera_id']}"
        rgb = cv2.cvtColor(cv2.imread(str(f['_path'])), cv2.COLOR_BGR2RGB)
        t0 = time.perf_counter()
        detections, _ = detector.predict(rgb, image_size)
        t1 = time.perf_counter()
        tracker = trackers.get(source) or trackers.setdefault(source, SourceTracker(source, f"s{f['session']}", detector.names, fps=fps))
        result = tracker.update(detections, f['sim_time'])
        per_det = result[0] if result is not None else [None]*len(detections)
        visible = []
        for d, tr in zip(detections, per_det):
            if d['confidence'] < detector.confidence and (tr is None or tr.state != 'confirmed'):
                continue
            d = dict(d)
            if tr is not None:
                d['track_id'], d['track_state'], d['track_hits'] = tr.track_id, tr.state, tr.hits
                d['label'] = tr.class_name or d['label']
            visible.append(d)
        model = from_frame_header(f['camera'])
        version = hashlib.sha256(json.dumps(f['camera']['intrinsics'], sort_keys=True).encode()+f['camera_id'].encode()).hexdigest()[:16]
        observations = []
        for d, (obs, _reason) in zip(visible, project(model, visible, projection)):
            if obs is None or not d.get('track_id') or d.get('track_state') not in ('tentative', 'confirmed'):
                continue
            track = next((x for x in per_det if x is not None and x.track_id == d['track_id']), None)
            if track is not None:
                track.world.append((f['sim_time'], obs.x, obs.y))
            observations.append({'track_id': d['track_id'], 'class_name': d['label'], 'confidence': d['confidence'], 'x': obs.x, 'y': obs.y,
                                 'sigma_m': obs.sigma_m, 'distance_m': obs.distance_m, 'hits': d.get('track_hits'),
                                 'velocity': track.velocity(tracker.config) if track is not None else None})
        cov = coverage_model.fixed(source, version, model, projection.max_range_m)
        seq[source] += 1
        occ.ingest({'source_id': source, 'source_type': 'sim_fixed', 'session': f"s{f['session']}", 'frame_seq': seq[source],
                    'sim_time': f['sim_time'], 'calibration_valid': True, 'calibration_version': version, 'coverage': cov,
                    'observations': observations, 'camera_position': f['camera'].get('position_world')})
        t2 = time.perf_counter()
        timings['inference_ms'].append((t1-t0)*1000)
        timings['chain_ms'].append((t2-t0)*1000)
        last_t = f['sim_time']
        for zone, old, new, reason in occ.evaluate(last_t):
            transitions.append({'t': last_t, 'zone': zone, 'from': old, 'to': new, 'reason': reason})
            if new == 'BLOCKED' and zone not in open_block:
                open_block[zone] = (last_t, reason)
            elif old == 'BLOCKED' and new != 'BLOCKED' and zone in open_block:
                start, why = open_block.pop(zone)
                intervals.append({'zone': zone, 'start': start, 'end': last_t, 'reason': why})
    for zone, (start, why) in open_block.items():
        intervals.append({'zone': zone, 'start': start, 'end': last_t, 'reason': why, 'open_at_end': True})
    return intervals, transitions


class _Rescored:
    """Stands in for the detector when re-scoring an earlier report (identity copied from it)."""
    def __init__(self, report):
        self.device, self.confidence = report['device'], report['confidence_threshold']
        self.identity = {'sha256': report.get('model_sha256')}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--run', required=True)
    p.add_argument('--checkpoint', default='checkpoints/best.pt')
    p.add_argument('--data', default=str(VISION/'data/sequences_fixed'))
    p.add_argument('--config', default=str(VISION/'configs/inference.yaml'))
    p.add_argument('--device', default=None)
    p.add_argument('--image-size', type=int, default=960)       # fixed sources run at 960 (configs/sources.yaml)
    p.add_argument('--early-s', type=float, default=.5)
    p.add_argument('--sessions', type=int, default=None, help='limit (smoke runs)')
    p.add_argument('--rescore', default=None, help='re-score the predicted intervals of an earlier report (no inference)')
    p.add_argument('--min-visible-px', type=int, default=50)
    a = p.parse_args()
    run = Path(a.run)
    data = Path(a.data)
    cfg = yaml.safe_load(open(a.config))
    previous = json.load(open(a.rescore)) if a.rescore else None
    detector = _Rescored(previous) if previous else Detector(str(run/a.checkpoint), a.device or cfg.get('device', 'auto'), a.image_size, cfg['confidence_threshold'], cfg['iou_threshold'])
    frames = [json.loads(line) for line in open(data/'metadata/frames.jsonl')]
    events = json.load(open(data/'metadata/events.json'))
    sessions = defaultdict(list)
    for f in frames:
        f['_path'] = data/f['image']
        sessions[f['session']].append(f)
    ids = sorted(sessions)[:a.sessions] if a.sessions else sorted(sessions)
    zones = load_zones(json.loads(Path(SCENE).read_text()))
    coverage_model = CoverageModel()
    projection = ProjectionConfig(max_range_m=float(cfg.get('fixed_max_range_m', 35.)), max_sigma_m=1.2)
    timings = {'inference_ms': [], 'chain_ms': []}
    per_session, all_intervals = {}, []
    if previous:
        per_session = {int(k): v for k, v in previous['per_session'].items()}
        all_intervals = [{**i, 'session': s} for s, v in per_session.items() for i in v['intervals']]
        timings = previous['timing_ms_raw'] if 'timing_ms_raw' in previous else {'inference_ms': [], 'chain_ms': []}
        ids = sorted(per_session)
    for s in ([] if previous else ids):
        fs = sorted(sessions[s], key=lambda f: (f['sim_time'], f['camera_id']))
        dt = np.median(np.diff(sorted({f['sim_time'] for f in fs}))) if len(fs) > 2 else 1/3
        intervals, transitions = run_session(fs, detector, coverage_model, zones, a.image_size, 1/max(dt, 1e-3), projection, timings)
        per_session[s] = {'frames': len(fs), 'cameras': sorted({f['camera_id'] for f in fs}), 'intervals': intervals,
                          'transitions': transitions[-200:]}
        all_intervals += [{**i, 'session': s} for i in intervals]
        print(f'session {s}: {len(fs)} frames, {len(intervals)} blocked intervals', flush=True)
    # ---------------------------------------------------------------- ground-truth static occupancy episodes
    STATIC = {'pallet', 'box', 'cone'}
    episodes = []
    for sid in ids:
        by_t = defaultdict(lambda: defaultdict(set))
        for f in sessions[sid]:
            kinds = {k: v['kind'] for k, v in f['world_objects'].items()}
            for z in f['monitored_zones']:
                by_t[f['sim_time']][z] |= {i for i in (f['zone_occupancy'] or {}).get(z, ()) if kinds.get(i) in STATIC}
        open_ep = {}
        times = sorted(by_t)
        for t in times:
            for z, objs in by_t[t].items():
                if objs and z not in open_ep:
                    open_ep[z] = [t, t, set(objs)]
                elif objs:
                    open_ep[z][1] = t
                    open_ep[z][2] |= objs
                elif z in open_ep:
                    a0, a1, o = open_ep.pop(z)
                    episodes.append({'session': sid, 'zone': z, 'start': a0, 'end': a1, 'objects': sorted(o)})
        for z, (a0, a1, o) in open_ep.items():
            episodes.append({'session': sid, 'zone': z, 'start': a0, 'end': a1, 'objects': sorted(o), 'open_at_end': True})
    min_len = OccupancyConfig().blockage_confirm_s+2.

    def overlaps(i, e, early=0.):
        return i['session'] == e['session'] and adjacent(i['zone'], e['zone']) and i['start'] <= e['end'] and i['end'] >= e['start']-early
    # ---------------------------------------------------------------- annotated events
    gt = [e for e in events if e['session'] in ids]
    results = []
    for e in gt:
        win = {'session': e['session'], 'zone': e['zone'], 'start': e['start_time'], 'end': e['end_time']}
        cands = sorted((i for i in all_intervals if overlaps(i, win, a.early_s)), key=lambda i: i['start'])
        own = [i for i in cands if i['start'] >= e['start_time']-a.early_s]
        prior = [i for i in cands if i['start'] < e['start_time']-a.early_s
                 and any(overlaps(i, ep) and set(ep['objects']) - {e['obstacle_id']} for ep in episodes)]
        hit = own[0] if own else (prior[0] if prior else None)
        seen = defaultdict(int)
        for f in sessions[e['session']]:
            if e['start_time'] <= f['sim_time'] <= e['end_time']:
                o = next((o for o in f['objects'] if o['id'] == e['obstacle_id']), None)
                if o is not None and o['pixels'] >= a.min_visible_px:
                    seen[f['camera_id']] += 1
        results.append({**{k: e[k] for k in ('event_id', 'session', 'zone', 'kind', 'start_time', 'end_time')},
                        'visible_frames': dict(seen), 'visible': max(seen.values(), default=0) >= 3,
                        'detected': hit is not None, 'masked_by_prior_blockage': bool(hit is not None and not own),
                        'predicted_zone': hit['zone'] if hit else None,
                        'latency_s': round(max(0., own[0]['start']-e['start_time']), 3) if own else None})
    # ---------------------------------------------------------------- episodes and false positives
    fp = [i for i in all_intervals if not any(overlaps(i, ep) for ep in episodes)]
    ep_eval = [{**ep, 'duration_s': round(ep['end']-ep['start'], 2), 'required': ep['end']-ep['start'] >= min_len,
                'detected': any(overlaps(i, ep) for i in all_intervals)} for ep in episodes]
    required = [ep for ep in ep_eval if ep['required']]
    tp = sum(r['detected'] for r in results)
    fn = len(results)-tp
    true_intervals = len(all_intervals)-len(fp)
    precision = true_intervals/len(all_intervals) if all_intervals else None
    recall = tp/len(results) if results else None
    strict = [r for r in results if not r['masked_by_prior_blockage']]
    recall_strict = sum(r['detected'] for r in strict)/len(strict) if strict else None
    f1 = 2*precision*recall/(precision+recall) if precision and recall else 0.
    latencies = [r['latency_s'] for r in results if r['latency_s'] is not None]
    visible = [r for r in results if r['visible']]
    recall_visible = sum(r['detected'] for r in visible)/len(visible) if visible else None
    by_kind = defaultdict(lambda: [0, 0])
    for r in results:
        by_kind[r['kind']][0] += r['detected']
        by_kind[r['kind']][1] += 1
    report = {
        'run': str(run), 'checkpoint': a.checkpoint, 'model_sha256': detector.identity.get('sha256') if hasattr(detector, 'identity') else None,
        'device': detector.device, 'data': str(data), 'sessions': len(ids), 'frames': sum(v['frames'] for v in per_session.values()),
        'clock': 'simulation time of the frames (latency in simulation seconds)',
        'definitions': {'detection_window': f'[start_time - {a.early_s} s, end_time]', 'zone_matching': 'same zone or adjacent segment of the same corridor',
                        'false_positive': 'BLOCKED interval matching no ground-truth event (= false operational alert)'},
        'occupancy_config': OccupancyConfig().model_dump(), 'image_size': a.image_size, 'confidence_threshold': detector.confidence,
        'ground_truth_events': len(results), 'true_positives': tp, 'false_negatives': fn, 'masked_events': sum(r['masked_by_prior_blockage'] for r in results),
        'predicted_intervals': len(all_intervals), 'false_positive_intervals': len(fp), 'false_operational_alerts': len(fp),
        'precision': precision, 'recall': recall, 'recall_strict': recall_strict, 'f1': f1,
        'target_recall': .9, 'target_met': recall is not None and recall >= .9,
        'diagnostic_visible_events': {'note': 'NOT the acceptance metric: events whose object covers >= min_visible_px pixels in >= 3 frames '
                                              'of at least one camera during the event (the others cannot be detected from images)',
                                      'events': len(visible), 'detected': sum(r['detected'] for r in visible), 'recall': recall_visible,
                                      'invisible_events': [r['event_id'] for r in results if not r['visible']]},
        'static_episodes': {'total': len(ep_eval), 'required': len(required), 'required_detected': sum(e['detected'] for e in required),
                            'recall': sum(e['detected'] for e in required)/len(required) if required else None,
                            'min_duration_s': min_len},
        'latency_s': {'p50': percentile(latencies, 50), 'p95': percentile(latencies, 95), 'max': max(latencies) if latencies else None},
        'recall_by_kind': {k: {'detected': v[0], 'events': v[1], 'recall': v[0]/v[1]} for k, v in by_kind.items()},
        'timing_ms': (previous['timing_ms'] if previous and not timings['inference_ms'] else
                      {k: {'p50': percentile(v, 50), 'p95': percentile(v, 95)} for k, v in timings.items()}),
        'events': results, 'false_positives': fp, 'episodes': ep_eval, 'per_session': per_session, 'timing_ms_raw': timings,
    }
    out = run/'reports'/f'blockage_events_{data.name}_{detector.device.split(":")[0]}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=1, default=str))
    print(json.dumps({k: report[k] for k in ('ground_truth_events', 'true_positives', 'false_negatives', 'masked_events', 'predicted_intervals',
                                             'false_operational_alerts', 'precision', 'recall', 'recall_strict', 'f1', 'diagnostic_visible_events', 'static_episodes',
                                             'latency_s', 'recall_by_kind', 'timing_ms')}, indent=1, default=str))
    print(f'report: {out}')


if __name__ == '__main__':
    main()
