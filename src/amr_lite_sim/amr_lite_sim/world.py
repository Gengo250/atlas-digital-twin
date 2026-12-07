"""The lite world: robots, workers, forklifts, user obstacles and sensors. No ROS here.

One ``step(dt)`` advances everything by a fixed simulation step. The ROS node owns timing,
publication and services; this module is deterministic for a given seed and command log.
"""
from dataclasses import dataclass, field
import math
import numpy as np
from .agents import Forklift, Traffic, VehicleView, Worker
from .battery import Battery, BatteryConfig, charging_stations, station_at
from .drive import DiffDrive, DriveState
from .geometry import StaticIndex, box_of, disc, oriented_box, overlap, polygon_segments, circle_overlaps_polygon
from .lidar import SegmentSet, scan

HUMAN_BAND = (0.05, 1.8)
# Safety field of the AMR (simulated safety scanner). Reported for every object; enforced for
# people only: safe stop in the protective field, reduced speed in the warning field.
AMR_FIELD_BRAKING = 0.5      # m/s², the drive's deceleration limit
AMR_FIELD_GAP = 0.3
AMR_WARNING_EXTRA = 1.0
AMR_SAFETY_BRAKING = 1.5     # m/s², safe stop, above the 0.5 m/s² motion profile
AMR_WARNING_SPEED = 0.3      # m/s with a person in the warning field
ROTATION_SAFETY_MARGIN = 0.15  # m beyond the circumscribed radius
FORKLIFT_WAIT_REPORT = 30.     # s of simulation: a forklift held this long reports a persistent conflict
# Room an AMR asks of a person (Phase 8.1): the person's disc must stay this far outside the robot's
# rotation disc (circumscribed radius + ROTATION_SAFETY_MARGIN) and outside its path lane.
YIELD_MARGIN = 0.2
YIELD_LANE = 3.0               # m of path lane ahead of the robot's front (more inside a narrow aisle)
YIELD_LANE_SIDE = 0.3          # m on each side of the robot's width
YIELD_NEAR_MOVING = 2.0        # m: a moving robot this close to the person still needs the room
ROBOT_IDLE_RELEASE = 8.0       # s stationary with a zero command: the robot no longer needs any room
ANTICIPATE_RANGE = 8.0         # m: a person in a narrow aisle yields to an AMR approaching this close
ANTICIPATE_SPEED = 0.25        # m/s: the AMR counts as approaching above this speed
ROOM_REQUEST_TTL = 3.0         # s of simulation a fleet coordinator's room request stays valid
ROOM_REQUEST_GRACE = 10.0      # s after the last fleet request the robot still needs the room (Nav2 restart)


@dataclass
class Obstacle:
    id: str
    kind: str
    x: float
    y: float
    yaw: float
    length: float
    width: float
    height: float
    origin: str = 'user'
    polygon: np.ndarray = None
    radius: float = 0.

    def __post_init__(self):
        if self.kind == 'cone':
            self.polygon = disc(self.x, self.y, .15, 10)
        else:
            self.polygon = oriented_box(self.x, self.y, self.yaw, self.length, self.width)
        self.radius = math.hypot(self.length, self.width)/2


@dataclass
class Robot:
    id: str
    drive: DriveState
    spawn: tuple
    state: str = 'stopped'
    reason: str = ''
    field_state: int = 0
    field_length: float = 0.
    contact_with: str = ''
    safety_stop: str = ''
    odom: list = field(default_factory=lambda: [0., 0., 0.])
    idle_t: float = 0.            # s stationary with a zero (or stale) command
    battery: object = None        # battery.Battery (simulation time)

    def view(self, model):
        d = self.drive
        body = footprint(model, d.x, d.y, d.yaw)
        if abs(d.v) < .05 and abs(d.w) > .05:
            # Turning in place: the robot occupies the disc its body sweeps (circumscribed radius),
            # the same area the rotation stop protects; no motion is predicted beyond that.
            body = disc(d.x, d.y, rotation_radius(model), 16)
        return VehicleView(self.id, d.x, d.y, d.yaw, d.v, body, predicted_samples(model, d), False, None)


def rotation_radius(model):
    return math.hypot(model.length/2+abs(model.footprint_offset), model.width/2)


def footprint(model, x, y, yaw, inflate=0.):
    return oriented_box(x, y, yaw, model.length+2*inflate, model.width+2*inflate, model.footprint_offset)


def predicted_samples(model, d, horizon=3., step=.35):
    """Constant-twist look-ahead of an AMR, so forklifts can negotiate crossings with it. A robot
    standing still keeps one sample, its current footprint: it stays an occupied body for every
    check (forklift hazards use its view's body), and no motion is invented for it."""
    out, s, x, y, yaw = [], 0., d.x, d.y, d.yaw
    speed = abs(d.v)
    if speed < .05:
        poly = footprint(model, x, y, yaw)
        return [(0., (x, y, yaw), poly, box_of(poly))]
    dt = step/speed
    t = 0.
    while t <= horizon:
        poly = footprint(model, x, y, yaw)
        out.append((s, (x, y, yaw), poly, box_of(poly)))
        x, y, yaw = DiffDrive.advance(x, y, yaw, d.v, d.w, dt)
        s += step
        t += dt
    return out


class World:
    def __init__(self, scene, model, profile='operations', seed=7, robots=None, battery=None, battery_initial=None):
        """``robots``: ids of the active spawns to instantiate (None: every active spawn).
        ``battery``: BatteryConfig (None: defaults); ``battery_initial``: {robot_id: percent} overrides."""
        self.scene, self.model, self.profile = scene, model, profile
        self.rng = np.random.default_rng(seed)
        self.time = 0.
        self.elapsed_ns = 0  # exact simulation time; ``time`` is derived, never accumulated
        self.drive = DiffDrive(model)
        interior = scene.section('building')['interior']
        self.interior = (interior['x_min'], interior['x_max'], interior['y_min'], interior['y_max'])
        self.body_static = StaticIndex(scene.band_polygons(model.ground_clearance, model.height))
        self.human_static = StaticIndex(scene.band_polygons(*HUMAN_BAND))
        self.scan_static = {spec.frame_id: SegmentSet(*polygon_segments(scene.slice_polygons(spec.mount_z)))
                            for spec in (model.front, model.top)}
        self.robots = {}
        active = [s for s in scene.section('spawns') if s['active']]
        if robots is not None:
            unknown = set(robots)-{s['robot_id'] for s in active}
            if unknown:
                raise ValueError(f'no active spawn for robot(s) {sorted(unknown)}')
            active = [s for s in active if s['robot_id'] in set(robots)]
        for spawn in active:
            x, y, _, _, _, yaw = map(float, spawn['pose'])
            if spawn['robot_id'] in self.robots:
                raise ValueError(f'duplicate robot id {spawn["robot_id"]}')
            self.robots[spawn['robot_id']] = Robot(spawn['robot_id'], DriveState(x, y, yaw), (x, y, yaw))
        self.battery_config = battery or BatteryConfig()
        self.chargers = charging_stations(scene)
        for rid, r in self.robots.items():
            r.battery = Battery.create(self.battery_config, (battery_initial or {}).get(rid))
        if not self.robots:
            raise ValueError('the scene has no active robot spawn')
        agents = scene.section('agents')
        self.workers = []
        self.forklifts = []
        if profile == 'operations':
            self.workers = [Worker(w, agents['acts'], self.rng) for w in agents['workers']]
            lanes = scene.section('lanes')
            fleet_rank = {'EMP-1': 8, 'EMP-2': 9, 'EMP-3': 10}  # ranks in the original fleet table
            self.forklifts = [Forklift(f, lanes[f['loop']]['points'], fleet_rank.get(f['id'], 8), self.rng)
                              for f in agents['forklifts']]
        elif profile not in ('mapping', 'empty'):
            raise ValueError('profile must be operations, mapping or empty')
        narrow = [(c['id'], oriented_box(c['centre'][0], c['centre'][1], 0., c['size'][0], c['size'][1]))
                  for c in scene.section('navigation').get('corridors', []) if int(c.get('capacity', 1)) == 1]
        self.traffic = Traffic(self.forklifts, StaticIndex(scene.band_polygons(0.05, 2.0)), narrow)
        self.narrow_boxes = [tuple(map(float, (c['centre'][0]-c['size'][0]/2, c['centre'][0]+c['size'][0]/2,
                                               c['centre'][1]-c['size'][1]/2, c['centre'][1]+c['size'][1]/2)))
                             for c in scene.section('navigation').get('corridors', []) if int(c.get('capacity', 1)) == 1]
        self.obstacles = {}
        self.obstacle_seq = 0
        self.catalogue = scene.section('obstacle_catalogue')
        self.events = []
        self.event_seq = 0
        self.agent_accumulator = 0.
        self.agent_period = 0.02
        self.room_requests = {}       # person id → {robot id: expiry time} (fleet coordinator requests)
        self.room_last = {}           # (person id, robot id) → time of the last fleet request

    # ------------------------------------------------------------------ events
    def emit(self, kind, entity='', other='', detail='', x=0., y=0.):
        self.event_seq += 1
        self.events.append({'seq': self.event_seq, 'time': self.time, 'kind': kind, 'entity': entity,
                            'other': other, 'detail': detail, 'x': x, 'y': y})

    def drain_events(self):
        events, self.events = self.events, []
        return events

    # ------------------------------------------------------------------ commands
    def command(self, robot_id, v, w):
        d = self.robots[robot_id].drive
        d.command, d.command_time = (v, w), self.time

    def add_obstacle(self, kind, x, y, yaw=0.):
        spec = self.catalogue.get(kind)
        if spec is None:
            return None, f'unknown obstacle kind {kind!r}'
        x0, x1, y0, y1 = self.interior
        if not (x0+.3 < x < x1-.3 and y0+.3 < y < y1-.3):
            return None, 'outside the building'
        candidate = Obstacle('', kind, x, y, yaw, spec['length'], spec['width'], spec['height'])
        if self.body_static.collides(candidate.polygon, .04):
            return None, 'occupied by a permanent structure'
        if any(overlap(candidate.polygon, o.polygon, .04) for o in self.obstacles.values()):
            return None, 'another object is already there'
        for r in self.robots.values():
            if overlap(candidate.polygon, footprint(self.model, r.drive.x, r.drive.y, r.drive.yaw), .25):
                return None, f'robot {r.id} is there'
        if any(overlap(candidate.polygon, f.obb, .25) for f in self.forklifts):
            return None, 'a vehicle is there'
        if any(w.on_floor and circle_overlaps_polygon(w.x, w.y, .45, candidate.polygon) for w in self.workers):
            return None, 'a person is there'
        self.obstacle_seq += 1
        candidate.id = f'obstacle_{self.obstacle_seq:04d}'
        self.obstacles[candidate.id] = candidate
        self.emit('obstacle_added', candidate.id, '', kind, x, y)
        return candidate, ''

    def request_room(self, robot_id, person_id):
        """The fleet coordinator asks ``person_id`` for room for ``robot_id`` (its mission is held because
        of that person). Treated like the robot's own path request for ROOM_REQUEST_TTL seconds; ''
        when accepted, else the reason."""
        if robot_id not in self.robots:
            return f'unknown robot {robot_id!r}'
        person = next((k for k in self.workers if k.id == person_id), None)
        if person is None or not person.on_floor:
            return f'no floor person {person_id!r}'
        self.room_requests.setdefault(person_id, {})[robot_id] = self.time+ROOM_REQUEST_TTL
        self.room_last[(person_id, robot_id)] = self.time
        return ''

    def remove_obstacle(self, identifier=''):
        ids = [identifier] if identifier else list(self.obstacles)
        removed = 0
        for i in ids:
            o = self.obstacles.pop(i, None)
            if o:
                removed += 1
                self.emit('obstacle_removed', o.id, '', o.kind, o.x, o.y)
        return removed

    # ------------------------------------------------------------------ simulation
    def vehicle_views(self):
        views = [r.view(self.model) for r in self.robots.values()]
        views += [f.view() for f in self.forklifts]
        return views

    def _robot_contact(self, robot, poly):
        if self.body_static.collides(poly):
            return 'structure'
        for o in self.obstacles.values():
            if overlap(poly, o.polygon):
                return o.id
        for w in self.workers:
            if w.on_floor and circle_overlaps_polygon(w.x, w.y, Worker.RADIUS, poly):
                return w.id
        for f in self.forklifts:
            if overlap(poly, f.obb):
                return f.id
        for other in self.robots.values():
            if other is not robot and overlap(poly, footprint(self.model, other.drive.x, other.drive.y, other.drive.yaw)):
                return other.id
        return ''

    def _rotation_unsafe(self, r, w):
        """Simulated safety-scanner rotation stop: no in-place turn with a person inside the swept disc."""
        d = r.drive
        reach = math.hypot(self.model.length/2+abs(self.model.footprint_offset), self.model.width/2)+ROTATION_SAFETY_MARGIN
        return next((k.id for k in self.workers if k.on_floor and math.hypot(k.x-d.x, k.y-d.y) < reach+Worker.RADIUS), '')

    def _step_robot(self, r, dt):
        d = r.drive
        v, w = self.drive.velocities(d, self.time, dt)
        v, w = self._personnel_safety(r, v, w, dt)
        person = self._rotation_unsafe(r, w) if abs(v) < .05 and abs(w) > 1e-3 else ''
        if person:
            r.idle_t = 0.
            if r.reason != f'rotation_stop:{person}':
                self.emit('protective_stop', r.id, person, 'in-place rotation refused: person inside the swept area', d.x, d.y)
            d.v = d.w = 0.
            r.state, r.reason = 'stopped', f'rotation_stop:{person}'
            self._evaluate_field(r)
            return
        x, y, yaw = DiffDrive.advance(d.x, d.y, d.yaw, v, w, dt)
        contact = ''
        if abs(v) > 1e-6 or abs(w) > 1e-6:
            contact = self._robot_contact(r, footprint(self.model, x, y, yaw))
        previous_v = d.v
        if contact:
            # Simplified collision: advance to the last collision-free fraction of the step
            # (the robot ends touching), then stop. Only motion away from the body releases it.
            low, high = 0., 1.
            for _ in range(10):
                mid = (low+high)/2
                px, py, pyaw = DiffDrive.advance(d.x, d.y, d.yaw, v, w, dt*mid)
                if self._robot_contact(r, footprint(self.model, px, py, pyaw)):
                    high = mid
                else:
                    low = mid
            if low > 0:
                d.x, d.y, d.yaw = DiffDrive.advance(d.x, d.y, d.yaw, v, w, dt*low)
            if r.contact_with != contact:
                self.emit('contact', r.id, contact, 'motion blocked by contact', d.x, d.y)
            r.contact_with = contact
            d.v = d.w = 0.
            r.state, r.reason = 'blocked', f'contact:{contact}'
        else:
            if r.contact_with:
                self.emit('released', r.id, r.contact_with, 'contact cleared', d.x, d.y)
            r.contact_with = ''
            left, right = self.drive.wheel_rates(v, w)
            d.left_angle += left*dt
            d.right_angle += right*dt
            d.x, d.y, d.yaw, d.v, d.w = x, y, yaw, v, w
            moving = abs(v) > .01 or abs(w) > .02
            r.state, r.reason = ('moving', '') if moving else ('stopped', '')
            if r.safety_stop:
                r.reason = f'protective_stop:{r.safety_stop}'
        d.accel = (d.v-previous_v)/dt
        cv, cw = self.drive.target(d, self.time)
        r.idle_t = r.idle_t+dt if abs(d.v) < .01 and abs(d.w) < .02 and abs(cv) < 1e-3 and abs(cw) < 1e-3 else 0.
        self._evaluate_field(r)

    def _step_battery(self, r, dt):
        d = r.drive
        still = abs(d.v) < .01 and abs(d.w) < .02
        station = station_at(self.chargers, d.x, d.y, self.battery_config.dock_radius_m) if still else ''
        r.battery.step(dt, d.v, d.w, station)
        for kind, sid in r.battery.take_events():
            self.emit(kind, r.id, sid, f'battery {r.battery.pct:.1f} %', d.x, d.y)

    def _field_zone(self, r, length):
        d = r.drive
        front = self.model.footprint_offset+self.model.length/2
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        return oriented_box(d.x+c*(front+length/2), d.y+s*(front+length/2), d.yaw, length, self.model.width+.2)

    def _person_in(self, r, length):
        poly = self._field_zone(r, length)
        box = box_of(poly)
        reach = self.model.length+length+Worker.RADIUS
        return next((k.id for k in self.workers if k.on_floor and abs(k.x-r.drive.x) < reach and abs(k.y-r.drive.y) < reach
                     and circle_overlaps_polygon(k.x, k.y, Worker.RADIUS, poly, box)), '')

    def _personnel_safety(self, r, v, w, dt):
        """Simulated safety scanner for people, independent of navigation: a person in the
        protective field (sized for the current speed) triggers a safe stop; it resets once the
        standstill warning field is clear, so the restart cannot oscillate. A person in the warning
        field limits the speed. Only forward motion is limited; turning has its own stop."""
        d = r.drive
        if r.safety_stop and not self._person_in(r, AMR_FIELD_GAP+AMR_WARNING_EXTRA):
            r.safety_stop = ''
        if v <= 0.:
            return v, w
        speed = max(d.v, v)
        protective = speed*speed/(2*AMR_FIELD_BRAKING)+AMR_FIELD_GAP
        if not r.safety_stop:
            person = self._person_in(r, protective)
            if person:
                r.safety_stop = person
                self.emit('protective_stop', r.id, person, 'person inside the protective field: safe stop', d.x, d.y)
        if r.safety_stop:
            limit = max(0., d.v-AMR_SAFETY_BRAKING*dt)
        elif self._person_in(r, protective+AMR_WARNING_EXTRA):
            limit = max(AMR_WARNING_SPEED, d.v-AMR_FIELD_BRAKING*dt)
        else:
            return v, w
        if v > limit:
            v, w = limit, w*limit/v                 # keep the commanded curvature
        return v, w

    def _evaluate_field(self, r):
        d = r.drive
        speed = max(d.v, 0.)
        protective = speed*speed/(2*AMR_FIELD_BRAKING)+AMR_FIELD_GAP
        warning = protective+AMR_WARNING_EXTRA

        def occupied(poly):
            if self.body_static.collides(poly):
                return True
            if any(overlap(poly, o.polygon) for o in self.obstacles.values()):
                return True
            box = box_of(poly)
            if any(w.on_floor and circle_overlaps_polygon(w.x, w.y, Worker.RADIUS, poly, box+[-.3, -.3, .3, .3])
                   for w in self.workers):
                return True
            return any(overlap(poly, f.obb) for f in self.forklifts)
        state = 2 if occupied(self._field_zone(r, protective)) else 1 if occupied(self._field_zone(r, warning)) else 0
        if state == 2 and r.field_state != 2 and speed > .05:
            self.emit('protective_field', r.id, '', 'object inside the protective field', d.x, d.y)
        r.field_state, r.field_length = state, protective

    def step(self, dt):
        for r in self.robots.values():
            self._step_robot(r, dt)
            self._step_battery(r, dt)
        self.agent_accumulator += dt
        if self.agent_accumulator >= self.agent_period-1e-9:
            h, self.agent_accumulator = self.agent_accumulator, 0.
            views = self.vehicle_views()
            obstacles = list(self.obstacles.values())
            dynamic = [(o.polygon, box_of(o.polygon)) for o in obstacles]
            dynamic += [(v.obb, box_of(v.obb)) for v in views]
            blocked = self._worker_blocked(dynamic)
            context = YieldContext(self, self._yield_requests(), dynamic, blocked)
            for w in self.workers:
                w.update(h, views, self.workers, obstacles, lambda x, y, w=w: blocked(x, y, w.x, w.y), context)
                if w.turned_back:
                    w.turned_back = False
                    self.emit('turned_back', w.id, '', 'waited for a vehicle and turned back', w.x, w.y)
            self.traffic.step(h, views, self.workers, obstacles)
            self._report_waits()
        self.elapsed_ns += int(round(dt*1e9))
        self.time = self.elapsed_ns/1e9

    def _report_waits(self):
        """A forklift held for a vehicle longer than FORKLIFT_WAIT_REPORT is a persistent conflict:
        reported once per hold (event ``vehicle_wait``), and once more when it resumes."""
        for f in self.forklifts:
            if f.hold is not None and f.wait_t > FORKLIFT_WAIT_REPORT and not f.wait_reported:
                other = getattr(f.hold['ref'], 'id', '')
                f.wait_reported = True
                self.emit('vehicle_wait', f.id, other, f'waiting {FORKLIFT_WAIT_REPORT:.0f} s for {other or "a vehicle"} '
                          f'({f.hold["why"]}): no safe way past', f.pose[0], f.pose[1])
            elif f.hold is None and f.wait_reported:
                f.wait_reported = False
                self.emit('vehicle_resumed', f.id, '', 'way clear: resumed', f.pose[0], f.pose[1])

    def _yield_requests(self):
        """Who is asked for room by which robot: worker id → {robot id: 'rotation' | 'path'}.

        The simulated safety scanner asks for the people that actually stop the robot: every person
        inside its swept disc while an in-place turn is refused ('rotation'), every person in its
        standstill warning field while a protective stop holds it ('path'). The fleet coordinator asks
        (request_room, 'path') for a person its mission is held for, e.g. when Nav2 refuses to move
        with that person against the robot's body (no motion is commanded, so the scanner never asks)."""
        requests = {}
        reach = rotation_radius(self.model)+ROTATION_SAFETY_MARGIN+Worker.RADIUS
        for rid in sorted(self.robots):
            r = self.robots[rid]
            d = r.drive
            if r.reason.startswith('rotation_stop:'):
                for k in self.workers:
                    if k.on_floor and math.hypot(k.x-d.x, k.y-d.y) < reach:
                        requests.setdefault(k.id, {})[rid] = 'rotation'
            if r.safety_stop:
                zone = self._field_zone(r, AMR_FIELD_GAP+AMR_WARNING_EXTRA)
                box = box_of(zone)
                for k in self.workers:
                    if k.on_floor and (k.id == r.safety_stop or circle_overlaps_polygon(k.x, k.y, Worker.RADIUS, zone, box)):
                        requests.setdefault(k.id, {})[rid] = 'path'
        for pid in sorted(self.room_requests):
            live = {rid: t for rid, t in self.room_requests[pid].items() if t > self.time}
            if live:
                self.room_requests[pid] = live
                for rid in sorted(live):
                    requests.setdefault(pid, {})[rid] = 'path'
            else:
                del self.room_requests[pid]
        return requests

    def _worker_blocked(self, dynamic):
        """Disc test against structure and the dynamic bodies prepared for this agent step."""
        radius = Worker.RADIUS+.05

        def blocked(x, y, px, py):
            if self.human_static.circle_collides(x, y, Worker.RADIUS):
                return True
            for poly, box in dynamic:
                if circle_overlaps_polygon(x, y, radius, poly, box):
                    # Already inside the margin (a vehicle stopped against the person): only steps
                    # away from the body are allowed, so nobody stays pinned.
                    if not circle_overlaps_polygon(px, py, radius, poly, box):
                        return True
                    cx, cy = poly.mean(0)
                    if math.hypot(x-cx, y-cy) <= math.hypot(px-cx, py-cy):
                        return True
            return False
        return blocked

    # ------------------------------------------------------------------ state
    def entity_states(self):
        """Pose, motion and state of every robot, worker and forklift (the EntityState fields
        the node publishes in /lite_sim/world_state; field_state as 0 free, 1 warning, 2 protective)."""
        for r in self.robots.values():
            d = r.drive
            yield dict(id=r.id, type='amr', x=d.x, y=d.y, z=0., yaw=d.yaw, vx=d.v*math.cos(d.yaw),
                       vy=d.v*math.sin(d.yaw), wz=d.w, speed=d.v, state=r.state, field_state=r.field_state,
                       field_length=r.field_length, reason=r.reason, **r.battery.state())
        for k in self.workers:
            activity, progress = k.activity()
            yield dict(id=k.id, type='human', x=k.x, y=k.y, z=k.level_z, yaw=k.yaw, vx=k.v*math.cos(k.yaw),
                       vy=k.v*math.sin(k.yaw), wz=getattr(k, 'yaw_rate', 0.), speed=k.v, state=k.state(),
                       activity=activity, activity_progress=float(progress), carrying=k.carry,
                       look=float(k.look), reason=k.shown_reason)
        for f in self.forklifts:
            state, reason = Traffic.state(f)
            yaw = f.pose[2]
            yield dict(id=f.id, type='forklift', x=f.pose[0], y=f.pose[1], z=0., yaw=yaw,
                       vx=f.v*math.cos(yaw), vy=f.v*math.sin(yaw), speed=f.v, state=state,
                       field_state=f.field, field_length=float(f.prot), reason=reason)

    # ------------------------------------------------------------------ sensing
    def sensor_pose(self, robot, spec):
        d = robot.drive
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        return d.x+c*spec.mount_x-s*spec.mount_y, d.y+s*spec.mount_x+c*spec.mount_y, d.yaw+spec.mount_yaw

    def dynamic_segments(self, robot, spec):
        polys = []
        for w in self.workers:
            if w.on_floor:
                polys.append(disc(w.x, w.y, Worker.RADIUS, 10))
        polys += [f.obb for f in self.forklifts]
        for o in self.obstacles.values():
            if o.height >= spec.mount_z:
                polys.append(o.polygon if o.kind != 'cone' or spec.mount_z < .3 else disc(o.x, o.y, .1, 10))
        for other in self.robots.values():
            if other is not robot and spec.mount_z < self.model.height-.05:
                polys.append(footprint(self.model, other.drive.x, other.drive.y, other.drive.yaw))
        return polygon_segments(polys)

    def scan(self, robot_id, spec):
        robot = self.robots[robot_id]
        x, y, yaw = self.sensor_pose(robot, spec)
        a, b = self.dynamic_segments(robot, spec)
        return scan(spec, x, y, yaw, self.scan_static[spec.frame_id], a, b, self.rng)

    def odometry(self, robot_id):
        """Pose of base_link in odom (odom = spawn pose, as diff_drive_controller starts)."""
        r = self.robots[robot_id]
        sx, sy, syaw = r.spawn
        dx, dy = r.drive.x-sx, r.drive.y-sy
        c, s = math.cos(-syaw), math.sin(-syaw)
        return c*dx-s*dy, s*dx+c*dy, math.atan2(math.sin(r.drive.yaw-syaw), math.cos(r.drive.yaw-syaw))


class YieldContext:
    """Geometry a person uses to give an AMR room (one agent step; Phase 8.1).

    Need zone of a robot: its rotation disc (circumscribed radius + rotation safety margin +
    YIELD_MARGIN) and, once it asked for its path, the lane ahead of it (YIELD_LANE, or up to the far
    end of the capacity-1 corridor it is driving along). A spot is valid when the person's disc is
    outside every asking robot's need zone, free of structure (human band) and away from vehicle
    bodies, and reachable without touching anything; the nearest valid spot wins (ties by position).
    Candidates: rings around the person (0.3–6 m), the person's own walking line, and the exits of the
    narrow corridor the person is in (reached along its axis first)."""

    def __init__(self, world, requests, dynamic, probe):
        self.world, self.requests, self.dynamic, self.probe = world, requests, dynamic, probe
        self.time = world.time
        self.narrow = world.narrow_boxes

    def emit(self, *args):
        self.world.emit(*args)

    def anticipate(self, person, vehicles):
        """Head-on in a narrow aisle: a person inside a capacity-1 corridor who has an AMR driving
        towards them, with them inside its path lane, makes room before the robot's protective field
        has to stop it (the same request the safety scanner would make, a few seconds earlier)."""
        if person.yielding is not None or not any(x0 <= person.x <= x1 and y0 <= person.y <= y1
                                                   for x0, x1, y0, y1 in self.narrow):
            return
        for vh in vehicles:
            if vh.is_forklift or vh.v < ANTICIPATE_SPEED:
                continue
            dx, dy = person.x-vh.x, person.y-vh.y
            dist = math.hypot(dx, dy)
            if dist > ANTICIPATE_RANGE or dx*math.cos(vh.yaw)+dy*math.sin(vh.yaw) <= 0:
                continue
            if self.in_zone(vh.id, 'path', person.x, person.y):
                self.requests.setdefault(person.id, {}).setdefault(vh.id, 'path')

    def _robot(self, rid):
        return self.world.robots.get(rid)

    def nearest(self, robots, person):
        best = None
        for rid in robots:
            r = self._robot(rid)
            if r is not None:
                d = math.hypot(r.drive.x-person.x, r.drive.y-person.y)
                if best is None or d < best[0]:
                    best = (d, r.drive.x, r.drive.y)
        return None if best is None else best[1:]

    def lane(self, r):
        m, d = self.world.model, r.drive
        length = YIELD_LANE
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        for x0, x1, y0, y1 in self.narrow:
            if x0 <= d.x <= x1 and y0 <= d.y <= y1:
                # Driving along the aisle: the robot will need the rest of it ahead.
                if abs(c) > .7:
                    length = max(length, (x1-d.x if c > 0 else d.x-x0)+.5)
                elif abs(s) > .7:
                    length = max(length, (y1-d.y if s > 0 else d.y-y0)+.5)
        front = m.footprint_offset+m.length/2
        return oriented_box(d.x+c*(front+length/2), d.y+s*(front+length/2), d.yaw, length, m.width+2*YIELD_LANE_SIDE)

    def aisles_ahead(self, r):
        """Capacity-1 aisles the robot drives along: it is inside one, or its front plus YIELD_LANE is, heading along
        the aisle's axis. Yields (box, along_x, sign of the heading along the axis)."""
        m, d = self.world.model, r.drive
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        reach = m.footprint_offset+m.length/2+YIELD_LANE
        for x0, x1, y0, y1 in self.narrow:
            along_x = x1-x0 > y1-y0
            axis = c if along_x else s
            if abs(axis) <= .7:
                continue
            if any(x0 <= px <= x1 and y0 <= py <= y1 for px, py in ((d.x, d.y), (d.x+c*reach, d.y+s*reach))):
                yield (x0, x1, y0, y1), along_x, (1. if axis > 0 else -1.)

    def in_zone(self, rid, kind, x, y, radius=Worker.RADIUS):
        r = self._robot(rid)
        if r is None:
            return False
        d = r.drive
        if math.hypot(x-d.x, y-d.y) < rotation_radius(self.world.model)+ROTATION_SAFETY_MARGIN+YIELD_MARGIN+radius:
            return True
        if kind != 'path':
            return False
        # A robot driving along (or entering) a narrow aisle needs all of it ahead, wall to wall: a 2.26 m rack aisle
        # leaves no room to pass a person who only stepped out of the lane (acceptance A 2026-12-07: side-step
        # inside aisle_n_w55, rack touched). The person leaves the aisle instead.
        for (x0, x1, y0, y1), along_x, sign in self.aisles_ahead(r):
            if x0-radius <= x <= x1+radius and y0-radius <= y <= y1+radius and ((x-d.x) if along_x else (y-d.y))*sign > 0:
                return True
        return circle_overlaps_polygon(x, y, radius+YIELD_MARGIN, self.lane(r))

    def needs(self, rid, kind, person):
        """Does the robot still need the room the person gave? (asked again, person in its zone, or
        moving close by; a robot stationary with a zero command for ROBOT_IDLE_RELEASE needs nothing)."""
        r = self._robot(rid)
        if r is None:
            return False
        # Held by its fleet coordinator for this person: stationary meanwhile, but about to drive again.
        if self.time-self.world.room_last.get((person.id, rid), -math.inf) < ROOM_REQUEST_GRACE:
            return True
        if r.idle_t >= ROBOT_IDLE_RELEASE:
            return False
        if self.in_zone(rid, kind, person.x, person.y):
            return True
        d = r.drive
        moving = abs(d.v) > .03 or abs(d.w) > .05
        if not moving:
            return False
        body = footprint(self.world.model, d.x, d.y, d.yaw)
        return circle_overlaps_polygon(person.x, person.y, Worker.RADIUS+YIELD_NEAR_MOVING, body)

    def _free(self, x, y):
        w = self.world
        if w.human_static.circle_collides(x, y, Worker.RADIUS+.05):
            return False
        return not any(circle_overlaps_polygon(x, y, Worker.RADIUS+.35, poly, box) for poly, box in self.dynamic)

    def _reachable(self, x0, y0, x1, y1):
        n = max(1, int(math.ceil(math.hypot(x1-x0, y1-y0)/.1)))
        px, py = x0, y0
        for i in range(1, n+1):
            x, y = x0+(x1-x0)*i/n, y0+(y1-y0)*i/n
            if self.probe(x, y, px, py):
                return False
            px, py = x, y
        return True

    def candidates(self, person):
        x, y = person.x, person.y
        out = []
        for k in range(1, 21):
            radius = .3*k
            for j in range(24):
                a = (j+.5*(k % 2))*math.pi/12
                out.append((radius, round(x+radius*math.cos(a), 3), round(y+radius*math.sin(a), 3), None))
        path = person.path
        for a, b in zip(path, path[1:]):
            length = math.hypot(b[0]-a[0], b[1]-a[1])
            for i in range(int(length/.5)+1):
                px, py = a[0]+(b[0]-a[0])*i*.5/max(length, 1e-6), a[1]+(b[1]-a[1])*i*.5/max(length, 1e-6)
                out.append((math.hypot(px-x, py-y), round(px, 3), round(py, 3), None))
        for x0, x1, y0, y1 in self.narrow:
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                continue
            along_x = x1-x0 > y1-y0
            for end in ((x0-1., y), (x1+1., y)) if along_x else ((x, y0-1.), (x, y1+1.)):
                for off in (0., -1.2, 1.2, -2., 2.):
                    sx, sy = (end[0], end[1]+off) if along_x else (end[0]+off, end[1])
                    out.append((math.hypot(end[0]-x, end[1]-y)+abs(off), round(sx, 3), round(sy, 3), end if off else None))
        out.sort(key=lambda c: (round(c[0], 3), c[1], c[2]))
        return out

    def find_spot(self, person, robots):
        """Nearest valid spot (x, y, via) for ``person`` outside the zones of ``robots``, or None."""
        for dist, x, y, via in self.candidates(person):
            if dist > 40.:                              # the longest rack aisle is 33.4 m
                break
            if any(self.in_zone(rid, kind, x, y) for rid, kind in robots.items()):
                continue
            if not self._free(x, y):
                continue
            if via is not None:
                if not (self._reachable(person.x, person.y, *via) and self._reachable(*via, x, y)):
                    continue
            elif not self._reachable(person.x, person.y, x, y):
                continue
            return x, y, via
        return None

    def lateral_room(self, ax, ay, bx, by, px, py, x, y, want):
        """Largest side-step (≤ want) from the person's projection on the walked line that keeps the
        person's disc free of structure."""
        sx, sy = bx-ax, by-ay
        l2 = sx*sx+sy*sy or 1e-9
        t = max(0., min(1., ((x-ax)*sx+(y-ay)*sy)/l2))
        cx, cy = ax+sx*t, ay+sy*t
        o, best = 0., 0.
        while o <= want+1e-9:
            if self.world.human_static.circle_collides(cx+px*o, cy+py*o, Worker.RADIUS+.05):
                break
            best = o
            o += .1
        return min(want, best)
