"""Isolated scenario runner (Phase 12): one complete lite stack on its own ROS domain and Gateway port.

    python -m digital_twin_gateway.ops.scenario_runner --scenario abc_corridor_blockage --variant C \\
        --seed 7 --output evidence/scenarios/abc_C [--run-id ID] [--parameters '{"destination": "dock_05"}']

1. Launches ``amr_lite_sim lite_navigation.launch.py`` with ROS_DOMAIN_ID=<scenario domain>, TWIN_PORT=<scenario
   port>, TWIN_SESSION_KIND=scenario and TWIN_SCENARIO_RUN_ID, so nothing reaches the live domain or Gateway; the
   operational records of the run carry the run id. With perception enabled, the perception service is started
   for the scenario's sources against the scenario Gateway (port +100).
2. Waits for readiness (Gateway ready, every navigated robot's Nav2 interlock online and its Nav2 lifecycle stack active).
3. Executes the setup and the timeline (missions, obstacles, manual restrictions, faults) and records the
   world state at 4 Hz (poses, missions, contacts, restrictions, zones, alerts).
4. Evaluates the checks, writes ``results.json`` (+ ``trace.jsonl``) in the output directory and, when the
   operational database is configured, the ``simulation_runs`` row.
5. Stops every process group it started (SIGINT, then SIGTERM/SIGKILL).
Exit code 0 when the run completed (checks may still fail: see ``results.json``), 2 on infrastructure failure.
"""
import argparse
from datetime import datetime, timezone
import itertools
import json
import math
import os
import shlex
from pathlib import Path
import random
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from .scenario_defs import resolve

HERE = Path(__file__).resolve()


def workspace():
    env = os.environ.get('ATLAS_ROOT')
    if env:
        return Path(env)
    for p in HERE.parents:
        if (p/'install').is_dir() and (p/'src').is_dir():
            return p
    return Path.cwd()


class Infra(RuntimeError):
    pass


class Api:
    def __init__(self, base, token):
        self.base, self.token = base, token

    def call(self, method, path, body=None, timeout=10):
        data = json.dumps(body).encode() if body is not None else None
        headers = {'Content-Type': 'application/json'}
        if self.token:
            headers['Authorization'] = f'Bearer {self.token}'
        req = urllib.request.Request(self.base+path, data=data, method=method, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return r.status, json.loads(r.read() or b'{}')
        except urllib.error.HTTPError as e:
            try:
                return e.code, json.loads(e.read() or b'{}')
            except ValueError:
                return e.code, {}
        except (urllib.error.URLError, OSError, ValueError) as e:
            return 0, {'error': str(e)}


class Stack:
    """Process groups started by the runner (always stopped in ``close``)."""

    def __init__(self, out):
        self.out, self.procs = out, {}

    def start(self, name, command, env, cwd=None):
        log = open(self.out/f'{name}.log', 'w')
        p = subprocess.Popen(['bash', '-c', command], stdout=log, stderr=subprocess.STDOUT, env=env, cwd=cwd, start_new_session=True)
        log.close()
        self.procs[name] = p
        return p

    def stop(self, name, grace=20):
        p = self.procs.pop(name, None)
        if p is None or p.poll() is not None:
            return
        for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                return
            try:
                p.wait(wait)
                return
            except subprocess.TimeoutExpired:
                continue

    def close(self):
        for name in list(self.procs)[::-1]:
            self.stop(name)


class Recorder(threading.Thread):
    def __init__(self, api, out, hz=4.):
        super().__init__(daemon=True, name='scenario-recorder')
        self.api, self.period = api, 1/hz
        self.trace = open(out/'trace.jsonl', 'w')
        self.lock = threading.Lock()
        self.latest = None
        self.samples = 0
        self.events, self.seen = [], -1
        self.min_gap, self.contacts, self.rtf = math.inf, [], []
        self.distance, self.last_pose = {}, {}
        self.status_log = {}                 # robot → [(sim, mission id, status, reason)]
        self.zone_states = {}
        self.restrictions_seen = {}
        self.paused_intervals = []
        self.stop_flag = threading.Event()

    def run(self):
        while not self.stop_flag.wait(self.period):
            code, w = self.api.call('GET', '/api/v1/world', timeout=5)
            if code != 200:
                continue
            self.observe(w)

    def observe(self, w):
        sim = w['simulation']['sim_time']
        with self.lock:
            self.latest = w
            self.samples += 1
            if w['simulation'].get('real_time_factor') is not None:
                self.rtf.append(w['simulation']['real_time_factor'])
            amrs = {e['id']: e for e in w['entities'] if e['type'] == 'amr'}
            for a, b in itertools.combinations(sorted(amrs), 2):
                self.min_gap = min(self.min_gap, math.hypot(amrs[a]['x']-amrs[b]['x'], amrs[a]['y']-amrs[b]['y']))
            for rid, e in amrs.items():
                if rid in self.last_pose:
                    self.distance[rid] = self.distance.get(rid, 0.)+math.hypot(e['x']-self.last_pose[rid][0], e['y']-self.last_pose[rid][1])
                self.last_pose[rid] = (e['x'], e['y'])
            for ev in w.get('events', ()):
                if ev['seq'] > self.seen:
                    self.seen = ev['seq']
                    self.events.append(ev)
                    if ev['kind'] == 'contact':
                        self.contacts.append(ev)
            for r in w['robots']:
                m = r.get('mission')
                if m is None:
                    continue
                log = self.status_log.setdefault(r['id'], [])
                route = m.get('route') or {}
                key = (m['id'], m['status'], route.get('revision'), route.get('reason'))
                if not log or log[-1][1:] != key:
                    log.append((sim, *key))
            for z in (w.get('occupancy') or {}).get('zones', ()):
                if self.zone_states.get(z['id']) != z['state']:
                    self.zone_states[z['id']] = z['state']
            for r in w.get('restrictions') or ():
                self.restrictions_seen.setdefault(r['id'], {'source': r['source'], 'connection': r['connection'], 'first_sim': sim,
                                                            'reason': r['reason']})
            compact = {'sim': sim, 'wall': time.time(), 'rtf': w['simulation'].get('real_time_factor'), 'paused': w['simulation'].get('paused'),
                       'amrs': {k: [round(e['x'], 3), round(e['y'], 3), round(e['yaw'], 3), e['state']] for k, e in amrs.items()},
                       'missions': {r['id']: (r['mission'] or {}).get('status') for r in w['robots']},
                       'restrictions': [r['id'] for r in w.get('restrictions') or ()],
                       'alerts': (w.get('alerts') or {}).get('open')}
            self.trace.write(json.dumps(compact)+'\n')

    def mission(self, robot):
        with self.lock:
            if self.latest is None:
                return None
            return next((r['mission'] for r in self.latest['robots'] if r['id'] == robot), None)

    def amr(self, robot):
        with self.lock:
            return next((e for e in self.latest['entities'] if e['id'] == robot), None) if self.latest else None

    def sim(self):
        with self.lock:
            return self.latest['simulation']['sim_time'] if self.latest else None

    def close(self):
        self.stop_flag.set()
        self.join(5)
        self.trace.close()


# ------------------------------------------------------------------------------------------ placement
def camera_axes(cam):
    c, s, cp, sp = math.cos(cam['yaw']), math.sin(cam['yaw']), math.cos(cam['pitch']), math.sin(cam['pitch'])
    forward = (cp*c, cp*s, -sp)
    right = (s, -c, 0.)
    down = (-sp*c, -sp*s, -cp)
    return right, down, forward


def in_view(cam, x, y, z=.3, margin=.08, max_range=None):
    """The floor point projects inside the image (with margin) and is within range (pinhole, no occlusion)."""
    right, down, forward = camera_axes(cam)
    px, py, pz = cam['position']
    d = (x-px, y-py, z-pz)
    depth = sum(a*b for a, b in zip(d, forward))
    if depth <= cam.get('near', .5):
        return False
    if max_range and math.hypot(d[0], d[1]) > max_range:
        return False
    w, h = cam['resolution']
    fy = (h/2)/math.tan(cam['vertical_fov']/2)
    u = w/2+fy*sum(a*b for a, b in zip(d, right))/depth
    v = h/2+fy*sum(a*b for a, b in zip(d, down))/depth
    return margin*w <= u <= (1-margin)*w and margin*h <= v <= (1-margin)*h


def visible_points(scene_raw, camera_id, points):
    cam = next(c for c in scene_raw['cameras'] if c['id'] == camera_id)
    try:
        from atlas_scene.scene import Scene
        from atlas_scene.visibility import HeightMap
        heights = visible_points.cache.get('map')
        if heights is None:
            heights = visible_points.cache['map'] = HeightMap(Scene.load(workspace()/'src/atlas_scene/config/atlas_campus.scene.json'))
        sight = heights.visible(cam['position'], points)
    except Exception:              # no line-of-sight model available: frustum only (stated in the result)
        sight = [True]*len(points)
    return [bool(s) and in_view(cam, x, y, max_range=cam.get('range', 45)*.7) for (x, y), s in zip(points, sight)]


visible_points.cache = {}


def route_points_ahead(mission, amr, ahead_min=8., ahead_max=70., step=.5):
    pts = ((mission or {}).get('route') or {}).get('path') or []
    if len(pts) < 2 or amr is None:
        return []
    start = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0]-amr['x'], pts[i][1]-amr['y']))
    out, travelled, last = [], 0., (amr['x'], amr['y'])
    for a, b in zip(pts[start:], pts[start+1:]):
        n = max(1, int(math.dist(a, b)/step))
        for k in range(n):
            x, y = a[0]+(b[0]-a[0])*k/n, a[1]+(b[1]-a[1])*k/n
            travelled += math.hypot(x-last[0], y-last[1])
            last = (x, y)
            if ahead_min <= travelled <= ahead_max:
                out.append((x, y, math.atan2(b[1]-a[1], b[0]-a[0])))
    return out


def corridor_at(scene_raw, x, y):
    for c in scene_raw.get('navigation', {}).get('corridors', ()):
        (cx, cy), (sx, sy) = c['centre'], c['size']
        if abs(x-cx) <= sx/2 and abs(y-cy) <= sy/2:
            return c
    return None


def blockade(scene_raw, x, y, heading, size, count):
    """Centres (x, y, yaw) of ``count`` objects across the corridor at (x, y), long side across the lane, spread so
    the free gaps between them and the walls are equal (the engine refuses objects closer than 0.04 m). Corridors are
    axis-aligned boxes; the lane runs along ``heading``."""
    corridor = corridor_at(scene_raw, x, y)
    along_x = abs(math.cos(heading)) >= abs(math.sin(heading))
    yaw = round(math.pi/2, 4) if along_x else 0.
    length = size['length']
    if corridor is None:
        lo, width = None, None
    else:
        (cx, cy), (sx, sy) = corridor['centre'], corridor['size']
        lo, width = (cy-sy/2, sy) if along_x else (cx-sx/2, sx)
    if width is None:
        base = y if along_x else x
        across = [base+(i-(count-1)/2)*(length+.1) for i in range(count)]
    else:
        count = max(1, min(count, int((width-.1)//(length+.1))))    # as many as fit across a narrow lane
        gap = max(0., (width-count*length)/(count+1))
        across = [lo+gap+length/2+i*(length+gap) for i in range(count)]
    return [((x, a) if along_x else (a, y)) + (yaw,) for a in across]


# ------------------------------------------------------------------------------------------ the run
class Runner:
    def __init__(self, definition, seed, out, run_id, api, stack, perception_api, scene_raw, env):
        self.d, self.seed, self.out, self.run_id = definition, seed, out, run_id
        self.api, self.stack, self.papi, self.scene, self.env = api, stack, perception_api, scene_raw, env
        self.rec = Recorder(api, out)
        self.steps, self.placed, self.closed = [], [], []
        self.missions = {}                  # robot → mission id sent by the timeline
        self.rng = random.Random(seed)
        self.paused_at = None
        self.completion_while_paused = False

    def log(self, step, **info):
        entry = {'step': step, 'sim': self.rec.sim(), 'wall': round(time.time(), 3), **info}
        self.steps.append(entry)
        print(json.dumps(entry, default=str), flush=True)

    def wait(self, condition, timeout, label, sim_clock=False):
        start_wall, start_sim = time.monotonic(), self.rec.sim()
        while True:
            try:
                if condition():
                    return True
            except (KeyError, TypeError):
                pass
            elapsed = (self.rec.sim() or 0)-(start_sim or 0) if sim_clock else time.monotonic()-start_wall
            if elapsed > timeout or time.monotonic()-start_wall > timeout*4+30:
                self.log('timeout', label=label)
                return False
            time.sleep(.25)

    def execute(self, step):
        a = step['action']
        if a == 'mission':
            code, reply = self.api.call('POST', '/api/v1/missions', {'robot_id': step['robot'], 'destination': step['destination']})
            m = reply.get('mission') or {}
            self.missions[step['robot']] = m.get('id')
            self.log('mission', robot=step['robot'], destination=step['destination'], http=code, accepted=reply.get('accepted'),
                     reason=reply.get('reason'), mission_id=m.get('id'))
        elif a == 'wait_mission':
            robot, statuses = step['robot'], set(step['statuses'])
            mid = self.missions.get(robot)
            ok = self.wait(lambda: (m := self.rec.mission(robot)) is not None and m['id'] == mid and m['status'] in statuses,
                           step.get('timeout_s', 240), f'{robot} {statuses}', sim_clock=True)
            self.log('wait_mission', robot=robot, ok=ok, status=(self.rec.mission(robot) or {}).get('status'))
        elif a == 'wait_route':
            robot = step['robot']
            mid = self.missions.get(robot)
            ok = self.wait(lambda: (m := self.rec.mission(robot)) is not None and m['id'] == mid and m.get('route') is not None,
                           step.get('timeout_s', 30), f'{robot} route')
            self.log('wait_route', robot=robot, ok=ok)
        elif a == 'sleep':
            t0 = self.rec.sim()
            self.wait(lambda: (self.rec.sim() or 0)-(t0 or 0) >= step['seconds'], step['seconds'], 'sleep', sim_clock=True)
        elif a == 'obstacle':
            self.place_obstacles(step)
        elif a == 'remove_obstacles':
            code, reply = self.api.call('DELETE', '/api/v1/obstacles')
            self.log('remove_obstacles', http=code, removed=reply.get('removed'))
        elif a == 'close_connection':
            self.close_connection(step)
        elif a == 'fault':
            self.fault(step)
        else:
            raise Infra(f'unknown step action {a}')

    def place_obstacles(self, step):
        kind, count = step['kind'], int(step.get('count', 1))
        size = self.scene['obstacle_catalogue'][kind]
        if 'x' in step:
            candidates = [(step['x'], step['y'], step.get('yaw', 0.))]
        else:
            robot = step['robot']
            candidates = []
            for _ in range(40):
                pts = route_points_ahead(self.rec.mission(robot), self.rec.amr(robot))
                inside = [(x, y, h) for x, y, h in pts if corridor_at(self.scene, x, y) is not None]
                if step.get('placement') == 'route_visible' and inside:
                    seen = visible_points(self.scene, step['camera'], [(x, y) for x, y, _ in inside])
                    candidates = [p for p, s in zip(inside, seen) if s]
                else:
                    candidates = inside
                if candidates:
                    break
                time.sleep(.5)
        if not candidates:
            self.log('obstacle', placed=False, reason='no route point inside a corridor visible from the camera')
            return
        x, y, heading = candidates[len(candidates)//3]
        # ``count`` obstacles across the lane, their long side across it, spread over the lane width (F12.7: spaced
        # 0.02 m apart the second one was always refused by the engine's 0.04 m clearance).
        placed = []
        for ox, oy, yaw in blockade(self.scene, x, y, heading, size, count):
            body = {'kind': kind, 'x': round(ox, 3), 'y': round(oy, 3), 'yaw': yaw}
            code, reply = self.api.call('POST', '/api/v1/obstacles', body)
            placed.append({'request': body, 'http': code, 'accepted': reply.get('accepted'), 'reason': reply.get('reason'),
                           'id': (reply.get('obstacle') or {}).get('id')})
        self.placed += placed
        corridor = corridor_at(self.scene, x, y)
        self.log('obstacle', placed=all(p['accepted'] for p in placed), obstacles=placed, corridor=corridor and corridor['id'],
                 camera=step.get('camera'), placed_wall=time.time())

    def close_connection(self, step):
        code, conns = self.api.call('GET', '/api/v1/graph/connections')
        lanes = {c['id']: c['path'] for c in conns} if code == 200 else {}
        robot = step.get('robot')
        target = step.get('connection')
        if target is None and robot:
            pts = route_points_ahead(self.rec.mission(robot), self.rec.amr(robot), 10., 60.)
            best = None
            for cid, path in lanes.items():
                if len(path) < 2:
                    continue
                for x, y, _ in pts[::4]:
                    d = min(_seg(x, y, a, b) for a, b in zip(path, path[1:]))
                    if d < .3 and (best is None or d < best[0]):
                        best = (d, cid)
            target = best and best[1]
        if target is None:
            self.log('close_connection', ok=False, reason='no graph connection found ahead on the route')
            return
        code, reply = self.api.call('POST', '/api/v1/restrictions', {'connection': target, 'reason': step.get('reason', 'scenario')})
        self.closed.append(target)
        self.log('close_connection', connection=target, http=code, reply=reply, closed_wall=time.time())

    def fault(self, step):
        kind = step['kind']
        if kind == 'perception_stop':
            self.stack.stop('perception')
            self.log('fault', kind=kind)
        elif kind == 'perception_start':
            start_perception(self.stack, self.d, self.env)
            self.log('fault', kind=kind)
        elif kind in ('camera_disconnect', 'camera_reconnect'):
            # fail / restore: the source behaves as a disconnected camera (no frames, status offline); disabling it
            # would be an operator action, which is not a failure and raises no alert
            action = 'restore' if kind == 'camera_reconnect' else 'fail'
            code, reply = self.papi.call('POST', f'/api/v1/perception/sources/{step["source"]}/{action}')
            self.log('fault', kind=kind, source=step['source'], http=code, reply=reply)
        elif kind in ('engine_pause', 'engine_resume'):
            pause = kind == 'engine_pause'
            cmd = (f"set +u; source /opt/ros/jazzy/setup.bash; source '{workspace()}/install/setup.bash'; set -u; "
                   f"ros2 service call /lite_sim/set_paused std_srvs/srv/SetBool '{{data: {str(pause).lower()}}}'")
            r = subprocess.run(['bash', '-c', cmd], env=self.env, capture_output=True, text=True, timeout=30)
            if pause:
                self.paused_at = time.time()
                before = {k: (v or {}).get('status') for k, v in ((rid, self.rec.mission(rid)) for rid in self.missions)}
                time.sleep(step.get('duration_s', 10))
                after = {k: (v or {}).get('status') for k, v in ((rid, self.rec.mission(rid)) for rid in self.missions)}
                self.completion_while_paused = any(after[k] == 'succeeded' and before[k] != 'succeeded' for k in after)
            self.log('fault', kind=kind, ok=r.returncode == 0, output=r.stdout[-200:])
        else:
            raise Infra(f'unknown fault {kind}')

    def run(self):
        self.rec.start()
        for step in self.d.get('setup', ()):
            self.execute(step)
        self.t0_sim = self.rec.sim()
        self.log('timeline_start')
        for step in self.d['steps']:
            self.execute(step)
        robots = [r for r in self.missions]
        deadline = self.d['duration_s']
        done = self.wait(lambda: all((m := self.rec.mission(r)) is not None and m['status'] not in ('pending', 'active', 'recovering', 'waiting')
                                     for r in robots), deadline, 'missions end', sim_clock=True)
        self.log('timeline_end', all_ended=done)
        time.sleep(2)
        self.rec.close()
        return self.results()

    # -------------------------------------------------------------------------------- results
    def results(self):
        rec = self.rec
        _, timing_events = self.api.call('GET', '/api/v1/events/recent?type=replan_timing&limit=50')
        _, restriction_events = self.api.call('GET', '/api/v1/events/recent?type=restriction_created&limit=100')
        _, alert_list = self.api.call('GET', '/api/v1/alerts/active')
        _, all_alerts = self.api.call('GET', '/api/v1/events/recent?type=alert_created&limit=200')
        _, resolved = self.api.call('GET', '/api/v1/events/recent?type=alert_resolved&limit=200')
        missions = {}
        for robot, mid in self.missions.items():
            log = [e for e in rec.status_log.get(robot, []) if e[1] == mid]
            m = rec.mission(robot) or {}
            route = m.get('route') or {}
            started = next((e[0] for e in log if e[2] in ('active', 'pending')), None)
            ended = next((e[0] for e in log if e[2] in ('succeeded', 'failed', 'blocked', 'canceled', 'rejected')), None)
            missions[robot] = {'mission_id': mid, 'status': m.get('status') if m.get('id') == mid else None, 'detail': m.get('detail'),
                               'duration_s': round(ended-started, 2) if started is not None and ended is not None else None,
                               'route_revision': route.get('revision'), 'route_reason': route.get('reason'), 'replans': route.get('replans'),
                               'restriction_sources': route.get('restriction_sources'), 'distance_planned_m': route.get('distance_m'),
                               'status_log': [list(e) for e in log][:200]}
        timing = [e['payload'] for e in timing_events if isinstance(e, dict)] if isinstance(timing_events, list) else []
        restr = [e['payload'] for e in restriction_events] if isinstance(restriction_events, list) else []
        created_alerts = [e['payload'] for e in all_alerts] if isinstance(all_alerts, list) else []
        resolved_alerts = [e['payload'] for e in resolved] if isinstance(resolved, list) else []
        metrics = {
            'samples': rec.samples, 'distance_m': {k: round(v, 2) for k, v in rec.distance.items()},
            'min_robot_gap_m': None if rec.min_gap == math.inf else round(rec.min_gap, 3), 'contacts': len(rec.contacts),
            'rtf_min': min(rec.rtf) if rec.rtf else None, 'rtf_mean': round(sum(rec.rtf)/len(rec.rtf), 3) if rec.rtf else None,
            'replan_timing': timing, 'restrictions_created': restr, 'alerts_created': [(a.get('type'), a.get('severity')) for a in created_alerts],
            'alerts_resolved': [a.get('type') for a in resolved_alerts], 'alerts_open_at_end': len(alert_list) if isinstance(alert_list, list) else None,
            'zones_final': dict(sorted(rec.zone_states.items())[:200]),
        }
        checks = {name: CHECKS[name](self, missions, metrics) for name in self.d.get('checks', ())}
        return {'run_id': self.run_id, 'scenario': self.d['id'], 'variant': self.d['variant'], 'seed': self.seed,
                'definition_sha256': self.d['sha256'], 'missions': missions, 'metrics': metrics, 'checks': checks,
                'passed': all(c['passed'] for c in checks.values()), 'steps': self.steps,
                'obstacles': self.placed, 'closed_connections': self.closed}


def _seg(x, y, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0., min(1., ((x-a[0])*dx+(y-a[1])*dy)/(dx*dx+dy*dy or 1.)))
    return math.hypot(x-a[0]-t*dx, y-a[1]-t*dy)


def check(passed, **detail):
    return {'passed': bool(passed), **detail}


def _latency(timing):
    values = [t['stages'].get('restriction_to_goal_s') for t in timing if t.get('reason') == 'visual_occupancy']
    values = [v for v in values if v is not None]
    return values


CHECKS = {
    # A mission that was refused never ran: it does not count as ended (and m is empty when nothing was sent).
    'mission_ended': lambda r, m, x: check(bool(m) and all(v['status'] in ('succeeded', 'failed', 'blocked', 'canceled') for v in m.values()),
                                           statuses={k: v['status'] for k, v in m.items()}),
    'all_succeeded': lambda r, m, x: check(all(v['status'] == 'succeeded' for v in m.values()), statuses={k: v['status'] for k, v in m.items()}),
    'no_contact': lambda r, m, x: check(x['contacts'] == 0, contacts=x['contacts']),
    # A variant whose fault was never injected must not pass (F12.11).
    'obstacles_placed': lambda r, m, x: check(bool(r.placed) and all(p['accepted'] for p in r.placed),
                                              obstacles=[(p['request'], p['accepted'], p['reason']) for p in r.placed]),
    'replans_bounded': lambda r, m, x: check(all((v['replans'] or 0) <= 3 for v in m.values()), replans={k: v['replans'] for k, v in m.items()}),
    'visual_restriction_created': lambda r, m, x: check(any(p.get('source') == 'VISUAL_OCCUPANCY' for p in x['restrictions_created']),
                                                        restrictions=[(p.get('connection'), p.get('source')) for p in x['restrictions_created']][:10]),
    'replanned_visual_occupancy': lambda r, m, x: check(any(t.get('reason') == 'visual_occupancy' for t in x['replan_timing']),
                                                        reasons=[t.get('reason') for t in x['replan_timing']]),
    'replanned_manual': lambda r, m, x: check(any(t.get('reason') == 'manual' for t in x['replan_timing']),
                                              reasons=[t.get('reason') for t in x['replan_timing']]),
    'replan_latency': lambda r, m, x: check(bool(_latency(x['replan_timing'])) and max(_latency(x['replan_timing'])) <= 2.0,
                                            restriction_to_goal_s=_latency(x['replan_timing']), target_s=2.0,
                                            stages=[t['stages'] for t in x['replan_timing']][:5]),
    'camera_alert_raised': lambda r, m, x: check(any(a[0] == 'camera_disconnected' for a in x['alerts_created'])),
    'camera_alert_resolved': lambda r, m, x: check('camera_disconnected' in x['alerts_resolved']),
    'zones_stale_after_perception_stop': lambda r, m, x: check(not any(s == 'FREE' for s in x['zones_final'].values()) and bool(x['zones_final']),
                                                               states=sorted(set(x['zones_final'].values()))),
    'no_completion_while_paused': lambda r, m, x: check(not r.completion_while_paused),
}


def scenario_origins(perception_port):
    """Origins the scenario Gateway accepts: the configured ones plus the scenario perception service, whose camera
    render worker page is served from its own port (F12.12: only the live service's 127.0.0.1:8100 was allowed, the
    worker's WebSocket was refused and the perception service never became ready)."""
    from ..config import Settings
    configured = os.environ.get('TWIN_ALLOWED_ORIGINS')
    origins = list(json.loads(configured) if configured else Settings.model_fields['allowed_origins'].default)
    own = f'http://127.0.0.1:{perception_port}'
    return origins if own in origins else origins+[own]


def start_perception(stack, d, env):
    p = d['perception']
    root = workspace()
    sources = ','.join(p.get('sources', ())) or 'none'
    cmd = (f"set +u; source /opt/ros/jazzy/setup.bash; source '{root}/install/setup.bash'; set -u; cd '{root}/vision'; "
           f"export OMP_NUM_THREADS=${{ATLAS_PERCEPTION_OMP_THREADS:-2}}; "      # F13.4: OpenMP threads busy-wait
           f"exec .venv/bin/python scripts/serve_perception.py --port {env['ATLAS_PERCEPTION_PORT']} --gateway http://127.0.0.1:{env['TWIN_PORT']} "
           f"--sources {sources} --robots none")
    device = p.get('device') or os.environ.get('ATLAS_PERCEPTION_DEVICE')
    if device:
        cmd += f" --device {shlex.quote(device)}"
    return stack.start('perception', cmd, env)


def update_run(run_id, **fields):
    url = os.environ.get('TWIN_DATABASE_URL')
    if not url or not run_id:
        return
    try:
        from .db import Database
        from . import schema
        db = Database(url, pool_size=1, connect=True)
        if not db.available:
            return
        with db.transaction() as session:
            row = session.get(schema.SimulationRun, run_id)
            if row is not None:
                for k, v in fields.items():
                    setattr(row, k, v)
        db.engine.dispose()
    except Exception as error:
        print(f'could not update run record: {error}', file=sys.stderr)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--scenario', required=True)
    p.add_argument('--variant')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--run-id')
    p.add_argument('--output', required=True)
    p.add_argument('--parameters', default='{}')
    p.add_argument('--domain', type=int, default=int(os.environ.get('TWIN_OPS_SCENARIO_DOMAIN_ID', 57)))
    p.add_argument('--port', type=int, default=int(os.environ.get('TWIN_OPS_SCENARIO_GATEWAY_PORT', 8010)))
    p.add_argument('--ready-timeout', type=float, default=420)
    a = p.parse_args(argv)
    d = resolve(a.scenario, a.variant, json.loads(a.parameters))
    out = Path(a.output)
    out.mkdir(parents=True, exist_ok=True)
    run_id = a.run_id or f'{a.scenario}-{d["variant"]}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S}'
    (out/'definition.json').write_text(json.dumps(d, indent=1, ensure_ascii=False))
    root = workspace()
    token = os.environ.get('TWIN_SERVICE_TOKEN', '')
    if not token:
        print('TWIN_SERVICE_TOKEN is required (the scenario Gateway runs with authentication)', file=sys.stderr)
        return 2
    env = {**os.environ, 'ROS_DOMAIN_ID': str(a.domain), 'TWIN_PORT': str(a.port), 'TWIN_SESSION_KIND': 'scenario',
           'TWIN_SCENARIO_RUN_ID': run_id, 'TWIN_OPS_PERCEPTION_MODE': d['perception']['mode'],
           'TWIN_PERCEPTION_URL': f'http://127.0.0.1:{a.port+100}', 'ATLAS_PERCEPTION_PORT': str(a.port+100), 'PYTHONUNBUFFERED': '1',
           'TWIN_ALLOWED_ORIGINS': json.dumps(scenario_origins(a.port+100))}
    stack = Stack(out)
    api = Api(f'http://127.0.0.1:{a.port}', token)
    papi = Api(f'http://127.0.0.1:{a.port+100}', token)
    scene = json.loads((root/'src/atlas_scene/config/atlas_campus.scene.json').read_text())
    result, code = None, 0
    started = datetime.now(timezone.utc)
    update_run(run_id, status='running', started_at=started)

    def interrupted(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        if Api(f'http://127.0.0.1:{a.port}', token).call('GET', '/api/v1/health', timeout=2)[0] == 200:
            raise Infra(f'port {a.port} already serves a Gateway: refusing to share it')
        venv = f"source '{root}/.venv/bin/activate'; " if (root/'.venv/bin/activate').exists() else ''
        launch = (f"set +u; source /opt/ros/jazzy/setup.bash; source '{root}/install/setup.bash'; {venv}set -u; "
                  f"exec ros2 launch amr_lite_sim lite_navigation.launch.py real_time_factor:={d['real_time_factor']} "
                  f"robots:={d['robots']} navigation_robots:={d['navigation_robots']}")
        stack.start('stack', launch, env)
        t0 = time.monotonic()
        navigated = None
        while True:
            if stack.procs['stack'].poll() is not None:
                raise Infra('the lite stack exited during start-up (see stack.log)')
            status, body = api.call('GET', '/api/v1/ready', timeout=3)
            nav = (body.get('checks') or {}).get('navigation') or {}
            # Interlock online is not enough: Nav2 accepts goals only once its lifecycle nodes (AMCL, planner, controller,
            # BT navigator) are active, which the nav_watchdog reports per robot.
            stacks = (body.get('checks') or {}).get('navigation_stack') or {}
            wanted = [r for r in nav if d['navigation_robots'] == 'all' or r in d['navigation_robots'].split(',')]
            if status == 200 and wanted and all(nav[r] == 'online' and stacks.get(r) == 'active' for r in wanted):
                navigated = wanted
                break
            if time.monotonic()-t0 > a.ready_timeout:
                raise Infra(f'stack not ready after {a.ready_timeout:.0f} s: {body}')
            time.sleep(2)
        print(json.dumps({'ready_s': round(time.monotonic()-t0, 1), 'navigation': navigated}), flush=True)
        if d['perception']['enabled']:
            start_perception(stack, d, env)
            t1 = time.monotonic()
            while papi.call('GET', '/api/v1/perception/health', timeout=3)[0] != 200:
                if time.monotonic()-t1 > 180 or stack.procs['perception'].poll() is not None:
                    raise Infra('perception service not ready (see perception.log)')
                time.sleep(2)
            api.call('PUT', '/api/v1/perception/mode', {'mode': d['perception']['mode']})
        runner = Runner(d, a.seed, out, run_id, api, stack, papi, scene, env)
        result = runner.run()
        result['ready_s'] = round(time.monotonic()-t0, 1)
        (out/'results.json').write_text(json.dumps(result, indent=1, default=str, ensure_ascii=False))
        update_run(run_id, status='passed' if result['passed'] else 'failed_checks', ended_at=datetime.now(timezone.utc),
                   metrics=json.loads(json.dumps(result['metrics'], default=str)),
                   results=json.loads(json.dumps({k: result[k] for k in ('missions', 'checks', 'passed', 'obstacles', 'closed_connections')}, default=str)))
    except (Infra, KeyboardInterrupt) as error:
        reason = 'cancelled' if isinstance(error, KeyboardInterrupt) else str(error)
        print(f'scenario aborted: {reason}', file=sys.stderr, flush=True)
        (out/'results.json').write_text(json.dumps({'run_id': run_id, 'aborted': reason}, indent=1))
        update_run(run_id, status='cancelled' if isinstance(error, KeyboardInterrupt) else 'error', ended_at=datetime.now(timezone.utc), error=reason)
        code = 2
    finally:
        stack.close()
    return code


if __name__ == '__main__':
    sys.exit(main())
