#!/usr/bin/env python3
"""Phase 15 performance workloads on the LIVE stack (lite runtime + Gateway + perception service).

    .venv/bin/python scripts/measure_camera_workloads.py --out ../evidence/phase15/performance \
        [--workloads A,B,C,D,E,F] [--seconds 120] [--credentials ../.dev-credentials.json]

Each workload sets the inference set with RUNTIME overrides of the perception service (nothing is persisted; the
overrides are dropped at the end with ``reset``), starts the same three graph
missions (navigation load), and samples every 2 s for --seconds:

    host CPU and RAM, CPU of the perception / runtime process groups (pid files of infrastructure/atlas.sh),
    GPU utilisation and memory (nvidia-smi), per camera capture FPS, processed FPS, inference and capture→published
    latency (p50/p95 from the service), dropped stale frames, model queue depth, scheduler allocation, engine
    real-time factor, Gateway /api/v1/world round trip, mission outcomes and Nav2 recoveries.

    A  navigation without inference          D  3 onboard + CAM-06 (standard profile default)
    B  3 onboard cameras with inference      E  3 onboard + CAM-03, CAM-06, CAM-07, CAM-08
    C  fixed cameras registered, selected-camera inference (CAM-06 with a viewer), onboard off
    F  all 11 cameras with inference under the configured profile's budget

The browser is not part of these runs (twin FPS in headless Chromium is software-rendered here and not
representative); browser responsiveness is reported from the E2E runs.
"""
import argparse
import asyncio
import http.cookiejar
import json
import os
import statistics
import subprocess
import time
import urllib.request
from pathlib import Path

import psutil

ROOT = Path(__file__).resolve().parents[2]
API, PERCEPTION = 'http://127.0.0.1:8000', 'http://127.0.0.1:8100'
FIXED = [f'fixed:cam_0{i}' for i in range(1, 9)]
ONBOARD = [f'onboard:amr_0{i}' for i in range(1, 4)]
WORKLOADS = {
    'A': ('navigation without inference', []),
    'B': ('three onboard cameras with inference', ONBOARD),
    'C': ('fixed cameras registered, selected-camera inference (CAM-06 viewed)', ['fixed:cam_06']),
    'D': ('three onboard cameras and one fixed camera', ONBOARD+['fixed:cam_06']),
    'E': ('three onboard cameras and multiple fixed cameras', ONBOARD+['fixed:cam_03', 'fixed:cam_06', 'fixed:cam_07', 'fixed:cam_08']),
    'F': ('all eleven cameras under the configured profile budget', ONBOARD+FIXED),
}
MISSIONS = [[('amr_01', 'pick_south_e1'), ('amr_02', 'charger_03'), ('amr_03', 'pick_south_w2')],
            [('amr_01', 'pick_south_w1'), ('amr_02', 'pick_north_e1'), ('amr_03', 'production_w')]]


class Client:
    def __init__(self, user, password):
        self.jar = http.cookiejar.CookieJar()
        self.opener = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(self.jar))
        self.call('POST', f'{API}/api/v1/auth/login', {'username': user, 'password': password})

    def call(self, method, url, body=None, timeout=10):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(url, data=data, method=method, headers={'Content-Type': 'application/json', 'Origin': 'http://127.0.0.1:5173'})
        with self.opener.open(req, timeout=timeout) as r:
            return json.loads(r.read() or b'{}')

    def cookie_header(self):
        return '; '.join(f'{c.name}={c.value}' for c in self.jar)


def pgid_cpu(name):
    """CPU % (of one core) and RSS of a process group started by atlas.sh."""
    try:
        pgid = int((ROOT/'.runtime/atlas'/f'{name}.pid').read_text())
    except (OSError, ValueError):
        return None
    procs = [p for p in psutil.process_iter(['pid']) if _pgid(p.pid) == pgid]
    return procs


def _pgid(pid):
    try:
        return os.getpgid(pid)
    except OSError:
        return None


def gpu():
    try:
        out = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,memory.total', '--format=csv,noheader,nounits'],
                             capture_output=True, text=True, timeout=5).stdout.strip().splitlines()[0]
        util, used, total = (float(x) for x in out.split(','))
        return {'util': util, 'mem_mb': used, 'mem_total_mb': total}
    except Exception:
        return None


def pct(values, q):
    values = sorted(v for v in values if v is not None)
    if not values:
        return None
    k = (len(values)-1)*q
    lo, hi = int(k), min(int(k)+1, len(values)-1)
    return round(values[lo]+(values[hi]-values[lo])*(k-lo), 3)


async def viewer(client, source_id, seconds):
    """A browser-like viewer of the selected camera with on-demand inference (workload C)."""
    import websockets
    url = f'ws://127.0.0.1:8100/ws/v1/perception?source_id={source_id}&quality=auto&inference=on'
    n = 0
    try:
        async with websockets.connect(url, additional_headers={'Cookie': client.cookie_header(), 'Origin': 'http://127.0.0.1:5173'},
                                      max_size=2**25) as ws:
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                try:
                    await asyncio.wait_for(ws.recv(), timeout=2)
                    n += 1
                except asyncio.TimeoutError:
                    pass
    except Exception as error:
        return {'messages': n, 'error': str(error)[:200]}
    return {'messages': n}


async def run_workload(client, key, seconds, missions):
    title, inference = WORKLOADS[key]
    for sid in FIXED+ONBOARD:
        on = sid in inference
        client.call('POST', f'{PERCEPTION}/api/v1/perception/sources/{sid}/settings', {'settings': {'inference_enabled': on, 'occupancy': on}})
    await asyncio.sleep(8)                                    # let the scheduler and the sources settle
    sent = {}
    for robot, dest in missions:
        r = client.call('POST', f'{API}/api/v1/missions', {'robot_id': robot, 'destination': dest, 'strategy': 'graph'})
        sent[robot] = {'destination': dest, 'accepted': r.get('accepted'), 'reason': r.get('reason')}
    view = asyncio.create_task(viewer(client, 'fixed:cam_06', seconds)) if key == 'C' else None
    groups = {n: pgid_cpu(n) or [] for n in ('perception', 'runtime')}
    for procs in groups.values():
        for p in procs:
            try:
                p.cpu_percent(None)
            except psutil.Error:
                pass
    psutil.cpu_percent(None)
    samples = []
    t0 = time.monotonic()
    while time.monotonic()-t0 < seconds:
        await asyncio.sleep(2)
        s = {'t': round(time.monotonic()-t0, 1), 'host_cpu': psutil.cpu_percent(None), 'ram_used_gb': round(psutil.virtual_memory().used/2**30, 2), 'gpu': gpu()}
        for name, procs in groups.items():
            cpu = rss = 0.
            for p in procs:
                try:
                    cpu += p.cpu_percent(None)
                    rss += p.memory_info().rss
                except psutil.Error:
                    pass
            s[f'{name}_cpu'] = round(cpu, 1)
            s[f'{name}_rss_gb'] = round(rss/2**30, 2)
        g0 = time.monotonic()
        w = client.call('GET', f'{API}/api/v1/world')
        s['gateway_world_ms'] = round((time.monotonic()-g0)*1000, 1)
        s['rtf'] = (w.get('simulation') or {}).get('real_time_factor')
        s['missions'] = {r['id']: (r.get('mission') or {}).get('status') for r in w.get('robots', [])}
        s['recoveries'] = {r['id']: (r.get('mission') or {}).get('recoveries') for r in w.get('robots', [])}
        st = client.call('GET', f'{PERCEPTION}/api/v1/perception/status')
        s['scheduler'] = st.get('scheduler')
        src = client.call('GET', f'{PERCEPTION}/api/v1/perception/sources')
        s['sources'] = {x['id']: {'mode': x['stream']['mode'], 'capture_fps': x['capture_fps'], 'processed_fps': x['processing']['fps'],
                                  'inference': x['inference']['state'], 'scheduled_fps': x['inference']['scheduled_fps'],
                                  'latency_p50': x['processing']['latency_ms_p50'], 'latency_p95': x['processing']['latency_ms_p95'],
                                  'inference_p50': x['processing']['inference_ms_p50'], 'inference_p95': x['processing'].get('inference_ms_p95'),
                                  'dropped_stale': x['processing']['dropped_stale'], 'connection': x['connection_status']} for x in src}
        samples.append(s)
    viewed = await view if view else None
    final = client.call('GET', f'{API}/api/v1/world')
    outcome = {r['id']: {'status': (r.get('mission') or {}).get('status'), 'recoveries': (r.get('mission') or {}).get('recoveries'),
                         'destination': (r.get('mission') or {}).get('destination')} for r in final.get('robots', [])}
    return summarise(key, title, inference, samples, sent, outcome, viewed)


def summarise(key, title, inference, samples, sent, outcome, viewed):
    warm = samples[3:] or samples                              # first 6 s: transitions
    mean = lambda k: round(statistics.fmean([s[k] for s in warm if s.get(k) is not None]), 2) if any(s.get(k) is not None for s in warm) else None
    per = {}
    for sid in FIXED+ONBOARD:
        rows = [s['sources'][sid] for s in warm if sid in s['sources']]
        if not rows:
            continue
        per[sid] = {'inference': rows[-1]['inference'], 'mode': rows[-1]['mode'],
                    'capture_fps': round(statistics.fmean(r['capture_fps'] for r in rows), 2),
                    'processed_fps': round(statistics.fmean(r['processed_fps'] for r in rows), 2),
                    'scheduled_fps': rows[-1]['scheduled_fps'], 'inference_ms_p50': rows[-1]['inference_p50'], 'inference_ms_p95': rows[-1]['inference_p95'],
                    'latency_ms_p50': rows[-1]['latency_p50'], 'latency_ms_p95': rows[-1]['latency_p95'],
                    'dropped_stale': rows[-1]['dropped_stale']-rows[0]['dropped_stale']}
    queue = [s['scheduler'].get('model_queue') for s in warm if s.get('scheduler')]
    gpu_u = [s['gpu']['util'] for s in warm if s.get('gpu')]
    gpu_m = [s['gpu']['mem_mb'] for s in warm if s.get('gpu')]
    return {'workload': key, 'title': title, 'inference_sources': inference, 'samples': len(samples),
            'host_cpu_mean': mean('host_cpu'), 'host_cpu_p95': pct([s['host_cpu'] for s in warm], .95),
            'perception_cpu_mean': mean('perception_cpu'), 'runtime_cpu_mean': mean('runtime_cpu'),
            'ram_used_gb_mean': mean('ram_used_gb'), 'perception_rss_gb': mean('perception_rss_gb'), 'runtime_rss_gb': mean('runtime_rss_gb'),
            'gpu_util_mean': round(statistics.fmean(gpu_u), 1) if gpu_u else None, 'gpu_mem_mb_max': max(gpu_m) if gpu_m else None,
            'rtf_mean': mean('rtf'), 'rtf_min': min((s['rtf'] for s in warm if s.get('rtf') is not None), default=None),
            'gateway_world_ms_p50': pct([s['gateway_world_ms'] for s in warm], .5), 'gateway_world_ms_p95': pct([s['gateway_world_ms'] for s in warm], .95),
            'model_queue_max': max(queue) if queue else None, 'allocated_fps': (warm[-1].get('scheduler') or {}).get('allocated_fps'),
            'sources': per, 'missions_sent': sent, 'missions_outcome': outcome, 'viewer': viewed, 'raw_samples': samples}


async def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', required=True)
    p.add_argument('--workloads', default='A,B,C,D,E,F')
    p.add_argument('--seconds', type=float, default=120)
    p.add_argument('--credentials', default=str(ROOT/'.dev-credentials.json'))
    a = p.parse_args()
    creds = json.loads(Path(a.credentials).read_text())
    client = Client('admin', creds['admin'])
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    before = {x['id']: x['settings'] for x in client.call('GET', f'{PERCEPTION}/api/v1/perception/sources')}
    results = []
    try:
        for i, key in enumerate(a.workloads.split(',')):
            r = await run_workload(client, key, a.seconds, MISSIONS[i % 2])
            (out/f'workload_{key}.json').write_text(json.dumps(r, indent=1)+'\n')
            results.append({k: v for k, v in r.items() if k != 'raw_samples'})
            print(json.dumps({k: results[-1][k] for k in ('workload', 'host_cpu_mean', 'perception_cpu_mean', 'gpu_util_mean', 'rtf_mean',
                                                          'model_queue_max', 'missions_outcome')}), flush=True)
            # wait for the missions to end before the next workload (bounded)
            t0 = time.monotonic()
            while time.monotonic()-t0 < 240:
                w = client.call('GET', f'{API}/api/v1/world')
                if all((r.get('mission') or {}).get('status') in (None, 'succeeded', 'failed', 'canceled', 'rejected', 'blocked') for r in w['robots']):
                    break
                await asyncio.sleep(3)
    finally:
        # drop the runtime overrides of this run: back to profile defaults and persisted settings
        for sid in before:
            if sid in FIXED+ONBOARD:
                client.call('POST', f'{PERCEPTION}/api/v1/perception/sources/{sid}/settings', {'settings': {}, 'reset': True})
    (out/'summary.json').write_text(json.dumps(results, indent=1)+'\n')


if __name__ == '__main__':
    asyncio.run(main())
