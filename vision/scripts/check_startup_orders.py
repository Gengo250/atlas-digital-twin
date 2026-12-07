#!/usr/bin/env python3
"""Phase 15 §6: camera catalogue across startup orders (LIVE, controls the local stack through infrastructure/atlas.sh).

    vision/.venv/bin/python vision/scripts/check_startup_orders.py --out evidence/phase15/startup_orders.json [--orders C,A,B,D,E,F]

Orders (the lite runtime launches the engine and the Gateway together; B and D start the Gateway separately with
`ros2 run digital_twin_gateway gateway`, the same node and environment as lite_twin.launch.py):

    C  perception starts first (no Gateway, no fleet), then the runtime
    A  runtime (Gateway + simulation) → perception → frontend
    B  simulation → Gateway → perception (Gateway killed right after the launch and started 30 s later)
    D  Gateway restarts while perception stays up
    E  simulation (whole runtime) restarts while perception and the frontend stay up
    F  perception restarts while three missions are running

After each order: the perception catalogue (ids, groups, connection and inference state) when the fleet is ready,
compared with the expected 11 simulated cameras; registration must never depend on the order. Only process groups
started by this tool or by atlas.sh (pid files) are stopped.
"""
import argparse
import asyncio
import json
import struct
import threading
import os
import signal
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from measure_camera_workloads import API, PERCEPTION, Client  # noqa: E402

ATLAS = str(ROOT/'infrastructure/atlas.sh')
EXPECTED = sorted([f'fixed:cam_0{i}' for i in range(1, 9)]+[f'onboard:amr_0{i}' for i in range(1, 4)])
RUN = ROOT/'.runtime/atlas'
log = []


def note(msg, **kw):
    entry = {'t': time.strftime('%H:%M:%S'), 'msg': msg, **kw}
    log.append(entry)
    print(json.dumps(entry, ensure_ascii=False), flush=True)


def sh(*args, check=True):
    return subprocess.run([ATLAS, *args], cwd=ROOT, check=check, capture_output=True, text=True)


def get(url, timeout=3):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.status, json.loads(r.read() or b'{}')
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b'{}')
    except Exception as e:
        return None, {'error': str(e)[:120]}


def wait(predicate, timeout, period=2.):
    t0 = time.monotonic()
    while time.monotonic()-t0 < timeout:
        value = predicate()
        if value:
            return round(time.monotonic()-t0, 1)
        time.sleep(period)
    return None


def stop(name):
    pid_file = RUN/f'{name}.pid'
    if not pid_file.exists():
        return
    pgid = int(pid_file.read_text())
    for sig, grace in ((signal.SIGINT, 30), (signal.SIGTERM, 10)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        if wait(lambda: not _alive(pgid), grace, .5) is not None:
            return
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def _alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def gateway_pid():
    """PIDs of Gateway node processes (python …/lib/digital_twin_gateway/gateway), checked on their argv so that a
    shell whose command line merely mentions the path is never matched."""
    pids = []
    for pid in subprocess.run(['pgrep', '-f', 'lib/digital_twin_gateway/gateway'], capture_output=True, text=True).stdout.split():
        try:
            argv = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if len(argv) >= 2 and b'python' in Path(argv[0].decode()).name.encode() and argv[1].endswith(b'lib/digital_twin_gateway/gateway'):
            pids.append(int(pid))
    return pids


def kill_gateway():
    """Stop every Gateway node: SIGINT (uvicorn waits for open WebSockets, so this alone can take long), then SIGTERM,
    then SIGKILL; returns when port 8000 is free (a new Gateway would otherwise fail to bind)."""
    for sig, grace in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        pids = gateway_pid()
        if not pids:
            break
        for pid in pids:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        wait(lambda: not gateway_pid(), grace, .5)
    stop('gateway_standalone')
    return wait(lambda: get(f'{API}/api/v1/ready', 1)[0] is None, 15, .5) is not None


def standalone_gateway():
    """The Gateway node alone, as lite_twin.launch.py runs it (own process group, pid file for stop())."""
    # the same derived settings as infrastructure/atlas.sh load_env (ops database, object store); secrets stay in .env
    env = ('export TWIN_DATABASE_URL="${TWIN_DATABASE_URL:-postgresql+psycopg://atlas:${ATLAS_DB_PASSWORD}@127.0.0.1:${ATLAS_DB_PORT:-5433}/atlas_ops}"; '
           'export TWIN_OBJECT_STORE_ENDPOINT="${TWIN_OBJECT_STORE_ENDPOINT:-127.0.0.1:${ATLAS_S3_PORT:-9000}}"; '
           'export TWIN_OBJECT_STORE_ACCESS_KEY="${TWIN_OBJECT_STORE_ACCESS_KEY:-$ATLAS_S3_ACCESS_KEY}"; '
           'export TWIN_OBJECT_STORE_SECRET_KEY="${TWIN_OBJECT_STORE_SECRET_KEY:-$ATLAS_S3_SECRET_KEY}"; '
           'export TWIN_PERCEPTION_URL="${TWIN_PERCEPTION_URL:-http://127.0.0.1:8100}"; ')
    cmd = (f"set -a; source '{ROOT}/.env'; set +a; {env}set +u; source /opt/ros/jazzy/setup.bash; source '{ROOT}/install/setup.bash'; "
           f"source '{ROOT}/.venv/bin/activate'; set -u; export TWIN_SCENARIO_SOURCE=unspecified; exec ros2 run digital_twin_gateway gateway")
    logf = open(RUN/'gateway_standalone.log', 'a')
    p = subprocess.Popen(['bash', '-c', cmd], cwd=ROOT, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
    (RUN/'gateway_standalone.pid').write_text(str(p.pid))
    return p


def fleet_ready():
    code, body = get(f'{API}/api/v1/ready')
    return code is not None and body.get('fleet_ready') is True


def health():
    return get(f'{PERCEPTION}/api/v1/perception/health')[1]


def catalogue(client):
    rows = client.call('GET', f'{PERCEPTION}/api/v1/perception/sources')
    sim = sorted(r['id'] for r in rows if r['group'] in ('fixed', 'onboard'))
    return {'ids': sim, 'consistent': sim == EXPECTED, 'duplicates': len(rows) != len({r['id'] for r in rows}),
            'states': {r['id']: [r['connection_status'], r['inference']['state']] for r in rows if r['group'] in ('fixed', 'onboard')}}


class Watcher(threading.Thread):
    """A connected viewer (what an open console tile / 3D vision panel does): one perception WebSocket per source,
    kept open across the restart; records the wall time, connection state and inference flag of every frame."""

    def __init__(self, client, source_ids):
        super().__init__(daemon=True)
        self.client, self.source_ids, self.stop_flag = client, source_ids, threading.Event()
        self.frames = {sid: [] for sid in source_ids}
        self.closed = {}

    def run(self):
        asyncio.run(self.main())

    async def main(self):
        await asyncio.gather(*(self.watch(sid) for sid in self.source_ids))

    async def watch(self, sid):
        import websockets
        url = f'ws://127.0.0.1:8100/ws/v1/perception?source_id={sid}&quality=low&inference=on'
        try:
            async with websockets.connect(url, additional_headers={'Cookie': self.client.cookie_header(), 'Origin': 'http://127.0.0.1:5173'},
                                          max_size=2**25) as ws:
                while not self.stop_flag.is_set():
                    try:
                        msg = await asyncio.wait_for(ws.recv(), timeout=1)
                    except asyncio.TimeoutError:
                        continue
                    n = struct.unpack('<I', msg[:4])[0]
                    h = json.loads(msg[4:4+n])
                    self.frames[sid].append((time.time(), h.get('connection_status'), (h.get('inference') or {}).get('ran')))
        except Exception as error:
            self.closed[sid] = f'{error.__class__.__name__}: {error}'[:200]

    def summary(self, t_down, t_up):
        out = {}
        for sid, rows in self.frames.items():
            before = [r for r in rows if r[0] < t_down]
            during = [r for r in rows if t_down <= r[0] < t_up]
            after = [r for r in rows if r[0] >= t_up]
            out[sid] = {'frames_before': len(before), 'frames_during_outage': len(during), 'frames_after': len(after),
                        'inferred_after': sum(1 for r in after if r[2]), 'first_frame_after_restart_s': round(after[0][0]-t_up, 1) if after else None,
                        'connection_closed': self.closed.get(sid)}
        return out


def onboard_available(client):
    rows = client.call('GET', f'{PERCEPTION}/api/v1/perception/sources')
    return all(r['connection_status'] == 'online' for r in rows if r['group'] == 'onboard')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', required=True)
    p.add_argument('--orders', default='C,A,B,D,E,F')
    a = p.parse_args()
    creds = json.loads((ROOT/'.dev-credentials.json').read_text())
    results = {}
    for order in a.orders.split(','):
        r = results[order] = {}
        t0 = time.monotonic()
        if order in ('C', 'A', 'B'):
            for n in ('perception', 'gateway_standalone', 'runtime'):
                stop(n)
        if order == 'C':
            sh('perception')
            r['perception_ready_s'] = wait(lambda: health().get('sources') == 13, 60)
            h = health()
            r['before_fleet'] = {'registered': h.get('registered'), 'gateway_sync': h.get('gateway_sync'), 'sources': h.get('sources')}
            note('C: perception without Gateway', **r['before_fleet'])
            sh('start')
            r['fleet_ready_s'] = wait(fleet_ready, 300)
        elif order == 'A':
            sh('start')
            r['fleet_ready_s'] = wait(fleet_ready, 300)
            sh('perception')
        elif order == 'B':
            sh('start')
            r['gateway_seen'] = wait(lambda: bool(gateway_pid()), 60, .5) is not None
            r['gateway_killed'] = kill_gateway()
            r['gateway_processes_after_kill'] = gateway_pid()
            note('B: simulation running without Gateway for 30 s', killed=r['gateway_killed'])
            time.sleep(30)
            standalone_gateway()
            r['gateway_login'] = wait(lambda: get(f'{API}/api/v1/ready')[0] == 200, 120)
            r['fleet_ready_s'] = wait(fleet_ready, 300)
            sh('perception')
        elif order == 'D':
            r['gateway_killed'] = kill_gateway()
            r['sync_unreachable_s'] = wait(lambda: health().get('gateway_sync') == 'unreachable', 30)
            h = health()
            r['during_outage'] = {'registered': h.get('registered'), 'gateway_sync': h.get('gateway_sync'), 'sources': h.get('sources')}
            note('D: Gateway down, perception up', **r['during_outage'])
            standalone_gateway()
            r['fleet_ready_s'] = wait(fleet_ready, 300)
        elif order == 'E':
            watcher = Watcher(Client('admin', creds['admin']), ['fixed:cam_06', 'onboard:amr_01'])
            watcher.start()
            time.sleep(15)
            t_down = time.time()
            stop('gateway_standalone')
            stop('runtime')
            time.sleep(5)
            h = health()
            r['during_outage'] = {'registered': h.get('registered'), 'gateway_sync': h.get('gateway_sync'), 'sources': h.get('sources')}
            note('E: simulation and Gateway down, perception up', **r['during_outage'])
            sh('start')
            t_up = time.time()
            r['fleet_ready_s'] = wait(fleet_ready, 300)
            time.sleep(30)
            watcher.stop_flag.set()
            watcher.join(10)
            r['connected_viewers'] = watcher.summary(t_down, t_up)
            note('E: viewers kept open across the restart', **r['connected_viewers'])
        elif order == 'F':
            client = Client('admin', creds['admin'])
            sent = {}
            for robot, dest in (('amr_01', 'pick_south_e1'), ('amr_02', 'charger_03'), ('amr_03', 'pick_south_w2')):
                sent[robot] = client.call('POST', f'{API}/api/v1/missions', {'robot_id': robot, 'destination': dest, 'strategy': 'graph'}).get('accepted')
            r['missions_accepted'] = sent
            time.sleep(10)
            stop('perception')
            time.sleep(3)
            sh('perception')
        client = Client('admin', creds['admin'])
        r['perception_registered_s'] = wait(lambda: health().get('sources') == 13, 120)
        r['onboard_online_s'] = wait(lambda: onboard_available(client), 180)
        r['catalogue'] = catalogue(client)
        r['health'] = health()
        if order == 'F':
            def done():
                w = client.call('GET', f'{API}/api/v1/world')
                return all((x.get('mission') or {}).get('status') in ('succeeded', 'failed', 'canceled', 'rejected', 'blocked') for x in w['robots'])
            r['missions_done_s'] = wait(done, 600, 3)
            w = client.call('GET', f'{API}/api/v1/world')
            r['missions'] = {x['id']: (x.get('mission') or {}).get('status') for x in w['robots']}
        r['duration_s'] = round(time.monotonic()-t0, 1)
        note(f'order {order}', consistent=r['catalogue']['consistent'], duplicates=r['catalogue']['duplicates'],
             onboard_online_s=r['onboard_online_s'], missions=r.get('missions'))
        Path(a.out).write_text(json.dumps({'expected': EXPECTED, 'results': results, 'log': log}, indent=1)+'\n')


if __name__ == '__main__':
    main()
