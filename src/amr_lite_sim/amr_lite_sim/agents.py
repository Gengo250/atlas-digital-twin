"""Workers and forklifts of the ATLAS campus, simulated in the backend (world frame).

Ported from the ATLAS prototype (updateWorker, arriveEnd, the vehicle traffic step) with
its constants. ATLAS works in WebGL x/z with z south; here every vector is in the ROS
world frame, where the same yaw values point the same way. LIVE differences: workers never
step into structure, obstacles or vehicles, and drop no automatic parcels (temporary
objects are user-placed only).
"""
from dataclasses import dataclass, field
import math
import numpy as np
from .geometry import box_of, circle_overlaps_polygon, first_overlap, oriented_box, overlap, wrap

TAU = 2*math.pi
# Forklift traffic constants for interactions with other vehicles (Nav2 AMRs and forklifts).
SAMPLE_STEP = .35       # m, spacing of the look-ahead footprints (Forklift.plan_samples)
VEHICLE_MARGIN = .3     # m, clearance kept to another vehicle's body (_scan_hazards)
STOP_SPEED = .06        # m/s, below this a forklift counts as stopped (Traffic.state)
# A forklift held for a vehicle resumes only after the way has been clear for one Nav2 replanning
# period (expected_planner_frequency 1 Hz): an AMR's intent (plan, twist) changes on that time
# scale, so a single-cycle flicker of its predicted path cannot restart the forklift.
RESUME_DWELL = 1.
VEHICLE_REASONS = ('veh', 'yield', 'follow')
# The keep-clear check sweeps the body finely: in a tight turn the clearance to a body beside the
# lane changes by tens of centimetres within one look-ahead sample.
ZONE_STEP = .1
# People yielding to AMRs (Phase 8.1). An AMR whose simulated safety scanner stops it because of a
# person (protective field, or the in-place rotation stop) asks that person for room; the person walks
# to the nearest reachable free spot outside the robot's need zone and stays there until the robot no
# longer needs the space (YieldContext in world.py holds the geometry).
YIELD_SPEED = .9          # m/s, a brisk step aside (every worker's top speed is 1.0–1.37 m/s)
YIELD_RELEASE_DWELL = 2.  # s the space must stay unneeded before the person resumes (hysteresis)
YIELD_RETRY = 3.          # s between spot searches while no free spot exists
YIELD_BLOCKED = 1.        # s blocked on the way to the spot before searching again
YIELD_MAX_SEARCHES = 6    # searches per episode before only retrying every YIELD_RETRY
YIELD_RETURN_GIVE_UP = .5  # s blocked on the way back (by a body: the legs are structure-free) before walking on from here
WAIT_DWELL = .6           # s a person blocked on the way stands before trying again (no flicker)
THREAT_DWELL = .5         # s a passing-vehicle wait persists after the vehicle no longer qualifies
STATE_DWELL = .3          # s a reported state must persist before it is published


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def smooth(e0, e1, x):
    k = clamp((x-e0)/(e1-e0), 0., 1.)
    return k*k*(3-2*k)


@dataclass
class VehicleView:
    """What workers and forklifts know about any vehicle (Nav2 AMR or forklift)."""
    id: str
    x: float
    y: float
    yaw: float
    v: float
    obb: np.ndarray
    samples: list
    is_forklift: bool
    agent: object = None


class Worker:
    RADIUS = 0.25
    STUCK_LIMIT = 10.

    def __init__(self, spec, acts, rng):
        self.id, self.role = spec['id'], spec['role']
        self.level_z = float(spec['level_z'])
        self.path = [(float(p[0]), float(p[1])) for p in spec['path']]
        self.acts_at_end, self.face = spec['acts'], spec['face']
        self.act_specs = acts
        init = spec['initial']
        self.x, self.y, self.yaw = float(init['x']), float(init['y']), float(init['yaw'])
        self.wp, self.dir = init['waypoint'], init['direction']
        self.vmax, self.carry = float(spec['max_speed']), bool(spec['carry'])
        self.side_sign = spec['appearance']['side_sign']
        self.rng = rng
        self.v = self.side = self.wait_t = self.ignore = self.look = self.stuck_t = 0.
        self.waiting = False
        self.turned_back = False
        self.act = None
        self.queue = []
        self.act_face = self.yaw
        self.act_goal = (self.x, self.y)
        self.reason = ''
        self.yielding = None     # yield episode: robots, phase, target, saved activity (Phase 8.1)
        self.hold_t = 0.         # standing after a blocked step (WAIT_DWELL)
        self.threat_t = 0.       # passing-vehicle wait hysteresis (THREAT_DWELL)
        self.threat = None
        self.shown = (self._raw_state(), '')
        self.pending, self.pending_t = self.shown[0], 0.

    @property
    def on_floor(self):
        return self.level_z < 1

    def _raw_state(self):
        if self.yielding is not None:
            moving = self.yielding['phase'] in ('moving', 'returning') and not self.waiting
            return 'walking' if moving else 'waiting'
        if self.act:
            return 'working' if self.act['ready'] else 'walking'
        if self.waiting:
            return 'waiting'
        return 'walking' if self.v > .1 else 'idle'

    def state(self):
        """Published state: a change must persist STATE_DWELL (no frame-to-frame flicker)."""
        return self.shown[0]

    @property
    def shown_reason(self):
        return self.shown[1]

    def _publish_state(self, dt):
        raw = self._raw_state()
        if raw != self.pending:
            self.pending, self.pending_t = raw, 0.
        else:
            self.pending_t += dt
        if raw == self.shown[0] or self.pending_t >= STATE_DWELL or raw == 'working' or self.shown[0] == 'working':
            self.shown = (raw, self.reason)

    # ------------------------------------------------------------------ yielding to AMRs
    def _return_step(self, dt, ctx, y):
        """One step back along the yield trail; True once back (or after YIELD_RETURN_GIVE_UP blocked)."""
        self.waiting, self.reason = False, 'yield'
        gx, gy = y['back'][0]
        dx, dy = gx-self.x, gy-self.y
        d = math.hypot(dx, dy)
        if d < .05:
            y['back'].pop(0)
            return not y['back']
        self._turn_toward(math.atan2(dy, dx), dt, 4.)
        self.v = min(self.vmax, self.v+1.5*dt, d*3, YIELD_SPEED)
        step = min(self.v*dt, d)
        nx, ny = self.x+dx/d*step, self.y+dy/d*step
        if step <= 0 or ctx.probe(nx, ny, self.x, self.y):
            self.v = 0.
            self.waiting, self.reason = True, 'blocked'
            y['blocked'] += dt
            return y['blocked'] > YIELD_RETURN_GIVE_UP
        self.x, self.y = nx, ny
        y['blocked'] = 0.
        return False

    def _yield_step(self, dt, ctx):
        """Handle one step of a yield episode; True when the person yielded this step."""
        asked = ctx.requests.get(self.id, {})
        y = self.yielding
        if asked:
            if y is None:
                y = self.yielding = {'robots': {}, 'phase': 'search', 'target': None, 'via': None, 'clear': 0.,
                                     'blocked': 0., 'retry': 0., 'searches': 0, 'act': self.act, 'since': ctx.time,
                                     'trail': [(self.x, self.y)]}
                self.act = None
                ctx.emit('yield_start', self.id, ','.join(sorted(asked)), 'asked for room by an AMR', self.x, self.y)
            new = False
            for robot, kind in asked.items():
                before = y['robots'].get(robot)
                y['robots'][robot] = 'path' if 'path' in (kind, before) else kind
                new |= before != y['robots'][robot]
            # Asked again while standing at the spot (the robot moved or turned, the spot is no longer
            # clear) or while walking back: search again from here.
            if new or y['phase'] in ('holding', 'returning'):
                y['phase'] = 'search'
            y['clear'] = 0.
        if y is None:
            return False
        if not asked:
            needed = any(ctx.needs(robot, kind, self) for robot, kind in y['robots'].items())
            y['clear'] = 0. if needed else y['clear']+dt
            if y['clear'] >= YIELD_RELEASE_DWELL and y['phase'] != 'returning':
                # Walk back the way the person came (each leg was checked reachable), so a spot beyond
                # an aisle end does not leave them off their walking line behind a rack corner.
                back = [p for p in reversed(y['trail']) if math.hypot(p[0]-self.x, p[1]-self.y) > .05]
                if back:
                    y['phase'], y['back'], y['blocked'] = 'returning', back, 0.
            if y['phase'] == 'returning':
                if needed:                                # the robot came back near: stand aside again
                    self.v, self.waiting, self.reason = 0., True, 'yield'
                    return True
                done = self._return_step(dt, ctx, y)
            else:
                done = y['clear'] >= YIELD_RELEASE_DWELL
            if done:
                self.yielding = None
                self.act = y['act']
                if self.act is not None:
                    self.act['ready'] = False           # walk back to the task spot, then continue it
                ctx.emit('yield_end', self.id, ','.join(sorted(y['robots'])), 'room no longer needed: resumed', self.x, self.y)
                return False
            if y['phase'] == 'returning':
                return True
        self.waiting = True
        if y['phase'] == 'search':
            if y['searches'] >= YIELD_MAX_SEARCHES and y['retry'] > 0:
                y['phase'] = 'no_space'
            else:
                y['searches'] += 1
                spot = ctx.find_spot(self, y['robots'])
                if spot is None:
                    if not y.get('reported'):
                        y['reported'] = True
                        ctx.emit('yield_no_space', self.id, ','.join(sorted(y['robots'])), 'no free spot to step aside', self.x, self.y)
                    y['phase'], y['retry'], y['target'] = 'no_space', YIELD_RETRY, None
                else:
                    y['phase'], y['target'], y['via'], y['blocked'] = 'moving', spot[:2], spot[2], 0.
        if y['phase'] == 'no_space':
            self.v = max(0., self.v-3.6*dt)
            self.reason = 'no_space'
            y['retry'] -= dt
            if y['retry'] <= 0:
                y['phase'] = 'search'
            return True
        if y['phase'] == 'moving':
            self.reason = 'yield'
            gx, gy = y['via'] if y['via'] is not None else y['target']
            dx, dy = gx-self.x, gy-self.y
            d = math.hypot(dx, dy)
            if d < .05:
                y['trail'].append((self.x, self.y))
                if y['via'] is not None:
                    y['via'] = None
                else:
                    y['phase'] = 'holding'
                return True
            self._turn_toward(math.atan2(dy, dx), dt, 4.)
            self.v = min(YIELD_SPEED, self.vmax, self.v+1.5*dt, d*3)     # never above the person's top speed
            step = min(self.v*dt, d)
            nx, ny = self.x+dx/d*step, self.y+dy/d*step
            if step <= 0 or ctx.probe(nx, ny, self.x, self.y):
                self.v = 0.
                y['blocked'] += dt
                if y['blocked'] > YIELD_BLOCKED:
                    y['phase'] = 'search'
            else:
                self.x, self.y = nx, ny
                y['blocked'] = 0.
            return True
        # holding: stand at the spot, facing the robot nearest to the person
        self.v = max(0., self.v-3.6*dt)
        self.reason = 'yield'
        robot = ctx.nearest(y['robots'], self)
        if robot is not None:
            self._turn_toward(math.atan2(robot[1]-self.y, robot[0]-self.x), dt, 2.)
        return True

    def activity(self):
        if not self.act:
            return '', 0.
        return self.act['type'], clamp(self.act['t']/self.act['dur'], 0., 1.) if self.act['ready'] else 0.

    def _turn_toward(self, target, dt, rate):
        err = wrap(target-self.yaw)
        self.yaw = wrap(self.yaw+clamp(err*min(1., dt*7), -rate*dt, rate*dt))
        return err

    def _start_act(self):
        kind = self.queue.pop(0)
        self.act = {'type': kind, 't': 0., 'dur': self.act_specs[kind]['dur']*self.rng.uniform(.85, 1.2),
                    'ready': False, 'done': False}

    def _arrive_end(self):
        end = 0 if self.wp == 0 else 1
        queue = [t for t in self.acts_at_end[end] if not (t == 'pick' and self.carry) and not (t == 'drop' and not self.carry)]
        face = self.face[end]
        self.act_face, self.act_goal = self.yaw, (self.x, self.y)
        if face == 'side':
            self.act_face = round((self.yaw+self.side_sign*math.pi/2)/(math.pi/2))*(math.pi/2)
            self.side_sign *= -1
            self.act_goal = (self.x+math.cos(self.act_face)*.72, self.y+math.sin(self.act_face)*.72)
        elif face is not None:
            self.act_face = face
        self.queue = queue or ['idle']
        self._start_act()

    def update(self, dt, vehicles, workers, obstacles, blocked, context=None):
        """``blocked(x, y)`` tells whether a disc at (x, y) would touch structure or a vehicle;
        ``context`` (YieldContext) carries the AMRs' requests for room (None: no yielding)."""
        if dt <= 0:
            return
        prev_yaw = self.yaw
        self.waiting = False
        self.reason = ''
        look_target = 0.
        if context is not None and self.on_floor:
            context.anticipate(self, vehicles)
        if context is not None and self.on_floor and self._yield_step(dt, context):
            self.stuck_t = self.wait_t = 0.
            self.side = 0.
            self.ignore -= dt
            self.yaw_rate = wrap(self.yaw-prev_yaw)/dt
            self.look += (0.-self.look)*(1-math.exp(-dt*4))
            self._publish_state(dt)
            return
        if self.act:
            act = self.act
            if not act['ready']:
                dx, dy = self.act_goal[0]-self.x, self.act_goal[1]-self.y
                d = math.hypot(dx, dy)
                if d > .04:
                    sp = min(.75, d*2.6)
                    nx, ny = self.x+dx/d*min(sp*dt, d), self.y+dy/d*min(sp*dt, d)
                    if self.on_floor and blocked(nx, ny):
                        # The task spot is occupied (e.g. by an AMR): work from here.
                        self.act_goal = (self.x, self.y)
                        self.v = 0.
                    else:
                        self.x, self.y, self.v = nx, ny, sp
                else:
                    self.v = max(0., self.v-3*dt)
                err = self._turn_toward(self.act_face, dt, 3.4)
                if d < .06 and abs(err) < .1:
                    act['ready'] = True
            else:
                act['t'] += dt
                self.v = max(0., self.v-3*dt)
                self._turn_toward(self.act_face, dt, 1.5)
                if not act['done'] and act['t'] > act['dur']*.5:
                    act['done'] = True
                    if act['type'] == 'pick':
                        self.carry = True
                    elif act['type'] == 'drop':
                        self.carry = False
                if act['t'] >= act['dur']:
                    if self.queue:
                        self._start_act()
                    else:
                        self.act = None
                        if self.wp == len(self.path)-1:
                            self.dir, self.wp = -1, self.wp-1
                        else:
                            self.dir, self.wp = 1, self.wp+1
        else:
            end = self.wp == 0 or self.wp == len(self.path)-1
            tx0, ty0 = self.path[self.wp]
            px0, py0 = self.path[self.wp-self.dir]
            sl = math.hypot(tx0-px0, ty0-py0) or 1.
            # Right-hand perpendicular of the walked segment (ATLAS lateral offset).
            perp_x, perp_y = (ty0-py0)/sl, -(tx0-px0)/sl
            tx, ty = tx0+perp_x*self.side, ty0+perp_y*self.side
            dx, dy = tx-self.x, ty-self.y
            dist = math.hypot(dx, dy)
            err = self._turn_toward(math.atan2(dy, dx), dt, 3.4)
            fx, fy = math.cos(self.yaw), math.sin(self.yaw)
            vt = self.vmax*(.85 if self.carry else 1.)*clamp(math.cos(err)*1.25, .08, 1.)
            vt = min(vt, .2+dist*.8) if end else min(vt, self.vmax*.62+dist*.35)
            side_t, threat = 0., None
            if self.hold_t > 0:
                # Blocked on the way a moment ago: stand for WAIT_DWELL before trying again, so a
                # person squeezed by a body does not toggle waiting/walking every step.
                self.hold_t -= dt
                self.v = 0.
                self.waiting, self.reason = True, 'blocked'
                self.stuck_t += dt
                if self.stuck_t > self.STUCK_LIMIT and len(self.path) > 1:
                    self.wp, self.dir = self.wp-self.dir, -self.dir
                    self.stuck_t = self.side = self.wait_t = self.hold_t = 0.
                    self.turned_back, self.reason = True, 'turned back'
                self.ignore -= dt
                self.yaw_rate = wrap(self.yaw-prev_yaw)/dt
                self.look += (clamp(err*.75, -.9, .9)-self.look)*(1-math.exp(-dt*4))
                self._publish_state(dt)
                return
            if self.on_floor:
                for vh in vehicles:
                    # The ATLAS escape hatch (ignore vehicles for 3 s after waiting 6 s) is kept for
                    # forklifts only: walking into a moving AMR's path is never an option, and a
                    # person-AMR standoff is resolved by yielding (Phase 8.1).
                    if self.ignore > 0 and vh.is_forklift:
                        continue
                    rx, ry = vh.x-self.x, vh.y-self.y
                    d = math.hypot(rx, ry)
                    if d > 8:
                        continue
                    length = 1.9 if vh.is_forklift else 1.1
                    al, lat = rx*fx+ry*fy, abs(-rx*fy+ry*fx)
                    if vh.v > .25:
                        if -.3 < al < 4.2+length and lat < 1.3+length*.4:
                            self.waiting, threat = True, vh
                        vfx, vfy = math.cos(vh.yaw), math.sin(vh.yaw)
                        to_me = (-rx*vfx-ry*vfy)/(d or 1.)
                        if d < 5+length and to_me > .72 and abs(rx*vfy-ry*vfx) < 1.5:
                            self.waiting, threat = True, vh
                    elif 0 < al < 1.7+length and lat < 1.1+length*.3:
                        side_t = 1.5
            for other in workers:
                if other is self or abs(other.level_z-self.level_z) > 1:
                    continue
                rx, ry = other.x-self.x, other.y-self.y
                if abs(rx) > 2.2 or abs(ry) > 2.2:
                    continue
                al, lat = rx*fx+ry*fy, abs(-rx*fy+ry*fx)
                if 0 < al < 1.6 and lat < .75:
                    side_t = max(side_t, .8)
                    vt *= .7
            if self.on_floor:
                for ob in obstacles:
                    rx, ry = ob.x-self.x, ob.y-self.y
                    if abs(rx) > 3 or abs(ry) > 3:
                        continue
                    al, lat = rx*fx+ry*fy, abs(-rx*fy+ry*fx)
                    if -.2 < al < 1.8 and lat < ob.radius+.45:
                        side_t = max(side_t, ob.radius+.8)
            # Passing-vehicle wait with hysteresis: it lasts THREAT_DWELL after the vehicle stops qualifying.
            if self.waiting:
                self.threat_t, self.threat = THREAT_DWELL, threat
            elif self.threat_t > 0 and (self.ignore <= 0 or not self.threat.is_forklift):
                self.threat_t -= dt
                self.waiting, threat = True, self.threat
            else:
                self.threat_t, self.threat = 0., None
            # Step aside only as far as the structure allows (a narrow aisle has no 1.5 m of room): a
            # side target inside a rack made the person steer into it and stand there.
            if side_t > 0 and context is not None and self.on_floor:
                side_t = context.lateral_room(px0, py0, tx0, ty0, perp_x, perp_y, self.x, self.y, side_t)
            if self.waiting:
                vt = 0.
                self.wait_t += dt
                self.reason = 'vehicle'
                if self.wait_t > 6:
                    self.ignore, self.wait_t = 3., 0.
            else:
                self.wait_t = max(0., self.wait_t-dt*2)
            self.side += (side_t-self.side)*(1-math.exp(-dt*(2.6 if side_t > self.side else .7)))
            self.v += clamp(vt-self.v, -3.6*dt, 1.5*dt)
            nx, ny = self.x+fx*self.v*dt, self.y+fy*self.v*dt
            hit = self.on_floor and self.v > 0 and blocked(nx, ny)
            if hit and side_t > 0:
                # LIVE: stepping aside for a stopped vehicle or an object. Blocked on the way
                # (often by the vehicle itself), step straight sideways up to the side-step or
                # the structure, then wait there so the vehicle can pass.
                self.v = 0.
                self.waiting, self.reason = True, 'blocked'
                offset = (self.x-px0)*perp_x+(self.y-py0)*perp_y
                mx, my = self.x+perp_x*.5*dt, self.y+perp_y*.5*dt
                if offset < side_t-.05 and not blocked(mx, my):
                    self.x, self.y = mx, my
            elif hit:
                # LIVE: never walk through. A task beside a rack can leave the person off
                # the walked line, facing the rack end; slide toward a point 0.5 m ahead on
                # the line, and stop (shrinking the side-step) only if that is blocked too.
                sx, sy = tx0-px0, ty0-py0
                u = clamp(((self.x-px0)*sx+(self.y-py0)*sy)/(sl*sl), 0., 1.)
                ax, ay = px0+sx*u+sx/sl*.5-self.x, py0+sy*u+sy/sl*.5-self.y
                ad = math.hypot(ax, ay) or 1.
                mx, my = self.x+ax/ad*self.v*dt, self.y+ay/ad*self.v*dt
                if blocked(mx, my):
                    self.v, self.side = 0., self.side*.5
                    self.waiting, self.reason = True, 'blocked'
                    self.hold_t = WAIT_DWELL
                else:
                    self.x, self.y = mx, my
            else:
                self.x, self.y = nx, ny
            # Bounded wait (as HumanSystem in the Gazebo worlds): a person held up by a
            # vehicle for STUCK_LIMIT turns back along the walked route, so a head-on meeting
            # in a narrow aisle cannot deadlock.
            self.stuck_t = self.stuck_t+dt if self.waiting else max(0., self.stuck_t-dt)
            if self.stuck_t > self.STUCK_LIMIT and len(self.path) > 1:
                self.wp, self.dir = self.wp-self.dir, -self.dir
                self.stuck_t = self.side = self.wait_t = 0.
                self.turned_back, self.reason = True, 'turned back'
            if dist < (.25 if end else .8):
                if end:
                    self._arrive_end()
                else:
                    self.wp += self.dir
            if threat:
                look_target = clamp(wrap(math.atan2(threat.y-self.y, threat.x-self.x)-self.yaw), -1.3, 1.3)
            else:
                look_target = clamp(err*.75, -.9, .9)
        self.ignore -= dt
        self.yaw_rate = wrap(self.yaw-prev_yaw)/dt
        self.look += (look_target-self.look)*(1-math.exp(-dt*4))
        self._publish_state(dt)


@dataclass
class Lane:
    points: list
    lengths: list = field(default_factory=list)

    def __init__(self, points):
        self.points = [(float(x), float(y)) for x, y in points]
        self.lengths = []
        self.__post_init__()
    total: float = 0.

    def __post_init__(self):
        for j, a in enumerate(self.points):
            b = self.points[(j+1) % len(self.points)]
            self.lengths.append(math.hypot(b[0]-a[0], b[1]-a[1]))
        self.total = sum(self.lengths)

    def at(self, distance):
        d = distance % self.total
        for j, length in enumerate(self.lengths):
            if d <= length:
                a, b = self.points[j], self.points[(j+1) % len(self.points)]
                u = min(1., d/max(length, 1e-3))
                return a[0]+(b[0]-a[0])*u, a[1]+(b[1]-a[1])*u
            d -= length
        return self.points[0]


class Forklift:
    """ATLAS vehicle on a one-way lane: protective field, yielding, following, back-off, detours."""

    def __init__(self, spec, lane, rank, rng):
        self.id, self.lane, self.rank, self.rng = spec['id'], Lane(lane), rank, rng
        self.length, self.width, self.cx = spec['length'], spec['width'], spec['centre_offset']
        self.accel, self.brake, self.emerg = spec['acceleration'], spec['braking'], spec['emergency_braking']
        self.a_lat, self.gap, self.k = spec['lateral_acceleration'], spec['gap'], spec['curvature_window']
        self.speed = spec['speed']
        self.d = spec['start_distance']
        self.v = 0.
        self.detour = None
        self.backoff = None
        self.samples = []
        self.prot, self.look, self.field = .5, 3., 0
        self.why, self.ref, self.yield_to = None, None, None
        self.wait_t = self.emerg_t = self.boost_t = self.next_plan = 0.
        self.replans = 0
        self.detour_fail = False
        self.curve = False
        # Vehicle hold (hysteresis): set when the forklift has stopped for a vehicle; released only
        # after the way stayed clear for RESUME_DWELL with at least ``resume_room`` of free lane:
        # the braking distance from cruise speed plus one look-ahead sample.
        self.hold = None
        self.resume_room = self.speed*self.speed/(2*self.brake)+SAMPLE_STEP
        self.zones = []          # lane intervals (d_in, d_out) where its body covers a narrow corridor
        self.wait_reported = False
        self.pose = self.pose_at(self.d)
        self.obb = self.footprint(self.pose)

    @property
    def is_forklift(self):
        return True

    def offset_at(self, distance):
        t = self.detour
        if not t:
            return 0.
        return t['o']*min(smooth(t['d0'], t['d0']+t['ramp'], distance), 1-smooth(t['d1'], t['d1']+t['ramp'], distance))

    def pose_at(self, distance):
        ax, ay = self.lane.at(distance-self.k)
        bx, by = self.lane.at(distance+self.k)
        yaw = math.atan2(by-ay, bx-ax)
        c, s = math.cos(yaw), math.sin(yaw)
        o = self.offset_at(distance)
        if self.detour:
            d_o = (self.offset_at(distance+.3)-self.offset_at(distance-.3))/.6
            yaw = math.atan2(s-c*d_o, c+s*d_o)
        # Positive offset is to the right of the travel direction.
        return ((ax+bx)/2+s*o, (ay+by)/2-c*o, yaw)

    def footprint(self, pose):
        return oriented_box(pose[0], pose[1], pose[2], self.length, self.width, self.cx)

    def plan_samples(self):
        self.prot = self.v*self.v/(2*self.brake)+self.gap
        self.look = max(self.prot+2.4, 3.4)
        out, s = [], 0.
        while s <= self.look+1e-6:
            p = self.pose_at(self.d+s)
            poly = self.footprint(p)
            out.append((s, p, poly, box_of(poly)))
            s += .35
        self.samples = out

    def view(self):
        return VehicleView(self.id, self.pose[0], self.pose[1], self.pose[2], self.v, self.obb,
                           self.samples, True, self)

    def priority(self):
        return (100 if self.boost_t > 0 else 0)+2+self.rank*.001


def obb_hit(a, b, margin=0.):
    return first_overlap([a], [box_of(a)], [b], [box_of(b)], margin) is not None


def circle_hits_box(box, x, y, radius):
    return circle_overlaps_polygon(x, y, radius, box)


class Traffic:
    """Forklift traffic step; the Nav2 AMR takes part only as an observed vehicle.

    Rules with other vehicles (both deterministic):
      * right of way: a forklift yields to an AMR whose predicted path it would cross (Nav2 robots do
        not negotiate); between forklifts whoever arrives later yields, ties and long waits by priority;
      * keep clear: a forklift never stops for a vehicle with its body across the mouth of a
        capacity-1 corridor (it would close the only way out of e.g. the charger aisle): before such a
        lane interval it checks the whole interval and waits at its entry until it is clear.
    """

    def __init__(self, forklifts, static_index, corridors=()):
        """``corridors``: (id, polygon) of the narrow (capacity-1) navigation corridors."""
        self.forklifts = forklifts
        self.static = static_index
        for r in forklifts:
            r.zones = self._zones(r, corridors)

    @staticmethod
    def _zones(r, corridors, step=.2):
        """Keep-clear lane intervals of one lap where the footprint overlaps a narrow corridor, with
        their body sweep precomputed (the lane is fixed): dicts d_in, d_out, sweep, boxes, lo, hi."""
        if not corridors:
            return []
        polys = [p for _, p in corridors]
        boxes = [box_of(p) for p in polys]
        inside = []
        n = int(math.ceil(r.lane.total/step))
        for i in range(n):
            f = r.footprint(r.pose_at(i*step))
            b = box_of(f)
            inside.append(any(b[0] <= bb[2] and bb[0] <= b[2] and b[1] <= bb[3] and bb[1] <= b[3] and overlap(f, p)
                              for p, bb in zip(polys, boxes)))
        zones, start = [], None
        for i, flag in enumerate(inside+[False]):
            if flag and start is None:
                start = i
            elif not flag and start is not None:
                d_in, d_out = (start-1)*step, i*step      # widened by one step at the entry
                sweep = [r.footprint(r.pose_at(d)) for d in np.arange(d_in, d_out+1e-6, ZONE_STEP)]
                sb = np.array([box_of(f) for f in sweep])
                zones.append({'d_in': d_in, 'd_out': d_out, 'sweep': sweep, 'boxes': sb,
                              'lo': sb[:, :2].min(0)-VEHICLE_MARGIN, 'hi': sb[:, 2:].max(0)+VEHICLE_MARGIN})
                start = None
        return zones

    def _zone_ahead(self, r):
        """Next keep-clear interval within the look-ahead: (distance to its entry, zone), or None."""
        if r.detour or r.backoff:
            return None
        lap = r.lane.total
        for z in r.zones:
            if (r.d-z['d_in']) % lap < z['d_out']-z['d_in']:
                return None                      # already inside: drive through
            ahead = (z['d_in']-r.d) % lap
            if ahead <= r.look:
                return ahead, z
        return None

    def _zone_blocker(self, r, zone, vehicles):
        """A vehicle whose body or predicted samples come within VEHICLE_MARGIN of the swept body."""
        lo, hi = zone['lo'], zone['hi']
        for q in vehicles:
            if q.agent is r:
                continue
            for body in [q.obb]+[qs[2] for qs in q.samples[1:]]:
                bl, bh = body.min(0), body.max(0)
                if (bl > hi).any() or (bh < lo).any():
                    continue
                near = np.nonzero((zone['boxes'][:, 0] <= bh[0]+VEHICLE_MARGIN) & (zone['boxes'][:, 2] >= bl[0]-VEHICLE_MARGIN)
                                  & (zone['boxes'][:, 1] <= bh[1]+VEHICLE_MARGIN) & (zone['boxes'][:, 3] >= bl[1]-VEHICLE_MARGIN))[0]
                if any(obb_hit(zone['sweep'][i], body, VEHICLE_MARGIN) for i in near):
                    return q
        return None

    def _scan_hazards(self, r, vehicles, workers, obstacles):
        """Nearest hazard (sample index, kind, ref) and, separately, the nearest vehicle hazard."""
        smp = r.samples
        polys = [x[2] for x in smp]
        boxes = np.array([x[3] for x in smp])
        lo, hi = boxes[:, :2].min(0), boxes[:, 2:].max(0)
        best = None
        self._vehicle_hit = None

        def consider(hit, kind, refs):
            nonlocal best
            if hit is not None and kind == 'veh':
                self._vehicle_hit = (hit[0], kind, refs[hit[1]])
            if hit is not None and (best is None or hit[0] < best[0]):
                best = (hit[0], kind, refs[hit[1]])
        ids = self.static.query_ids(lo-.1, hi+.1)
        if len(ids):
            statics = [self.static.polygons[i] for i in ids]
            consider(first_overlap(polys, boxes, statics, np.hstack([self.static.lo[ids], self.static.hi[ids]]), .08),
                     'static', statics)
        if obstacles:
            consider(first_overlap(polys, boxes, [o.polygon for o in obstacles], [box_of(o.polygon) for o in obstacles], .25),
                     'obj', obstacles)
        others = [q for q in vehicles if q.agent is not r]
        if others:
            consider(first_overlap(polys, boxes, [q.obb for q in others], [box_of(q.obb) for q in others], VEHICLE_MARGIN),
                     'veh', others)
            if self._vehicle_hit is not None and self._vehicle_hit[0] > 0 and r.hold is not None and r.v < STOP_SPEED:
                # Held at a standstill: the speed profile is not used; the last free sample is a
                # conservative stopping point for the release check (no extra footprints per step).
                i = self._vehicle_hit[0]
                self._vehicle_hit = (i, 'veh', self._vehicle_hit[2], smp[i-1][0])
            elif self._vehicle_hit is not None and self._vehicle_hit[0] > 0:
                # Continuous stopping point: the first touching distance between the last free sample
                # and the first hit one (bisection). Without it the stopping point jumps by a whole
                # sample whenever the body ahead crosses one, which makes the speed profile jerk.
                i, q = self._vehicle_hit[0], self._vehicle_hit[2]
                a, b = smp[i-1][0], smp[i][0]
                for _ in range(7):                     # 0.35/2**7: under 3 mm
                    m = (a+b)/2
                    if obb_hit(r.footprint(r.pose_at(r.d+m)), q.obb, VEHICLE_MARGIN):
                        b = m
                    else:
                        a = m
                self._vehicle_hit = (i, 'veh', q, a)
        for w in workers:
            if not w.on_floor or w.x < lo[0]-1.5 or w.x > hi[0]+1.5 or w.y < lo[1]-1.5 or w.y > hi[1]+1.5:
                continue
            ax, ay = w.x+math.cos(w.yaw)*w.v*.8, w.y+math.sin(w.yaw)*w.v*.8
            for i, poly in enumerate(polys):
                if best is not None and i >= best[0]:
                    break
                if circle_hits_box(poly, w.x, w.y, .75) or (w.v > .1 and circle_hits_box(poly, ax, ay, .6)):
                    best = (i, 'person', w)
                    break
        return best

    @staticmethod
    def _future_conflict(r, q):
        if len(r.samples) < 2 or len(q.samples) < 2:
            return None
        a, b = r.samples[1:], q.samples[1:]
        hit = first_overlap([x[2] for x in a], [x[3] for x in a], [x[2] for x in b], [x[3] for x in b], .15)
        return None if hit is None else (hit[0]+1, hit[1]+1)

    def _rear_clear(self, r, dist, vehicles, workers, obstacles):
        s = -.35
        while s >= -dist-1e-6:
            f = r.footprint(r.pose_at(r.d+s))
            if self.static.collides(f, .05):
                return False
            if any(obb_hit(f, o.polygon, .15) for o in obstacles):
                return False
            if any(q.agent is not r and obb_hit(f, q.obb, .15) for q in vehicles):
                return False
            if any(w.on_floor and circle_hits_box(f, w.x, w.y, .6) for w in workers):
                return False
            s -= .35
        return True

    def _backoff_step(self, r, dt, vehicles, workers, obstacles):
        b = r.backoff
        r.why, r.ref, r.field, r.yield_to = 'backoff', b['from'], 1, b['from']
        if b['left'] > 0 and self._rear_clear(r, .7, vehicles, workers, obstacles):
            r.v = max(r.v-1.5*dt, -.4)
            b['left'] += r.v*dt
        else:
            r.v = min(0., r.v+2*dt)
            b['left'] = min(b['left'], 0.)
            b['hold'] -= dt
        if b['hold'] <= 0:
            r.backoff = None

    def _plan_detour(self, r, hit_s, ob_poly, vehicles, obstacles):
        base = r.d
        radius = np.abs(ob_poly-ob_poly.mean(0)).max()*1.42
        ramp = clamp(hit_s-.2, 2.6, 4.5)
        d1 = base+hit_s+2*radius+r.length+.6
        keep = r.detour
        for o in (1.6, -1.6, 2.05, -2.05, 2.7, -2.7):
            r.detour = {'d0': base, 'd1': d1, 'o': o, 'ramp': ramp}
            ok, s = True, 0.
            while s <= d1+ramp-base and ok:
                f = r.footprint(r.pose_at(base+s))
                if self.static.collides(f, .15) or any(obb_hit(f, ob.polygon, .32) for ob in obstacles):
                    ok = False
                elif s < 10:
                    for q in vehicles:
                        if q.agent is r:
                            continue
                        if obb_hit(f, q.obb, .25) or any(obb_hit(f, qs[2], .2) for qs in q.samples):
                            ok = False
                            break
                s += .18
            if ok:
                return True
        r.detour = keep
        return False

    def _decide(self, r, vehicles, workers, obstacles, dt):
        if r.backoff:
            r.hold = None
            self._backoff_step(r, dt, vehicles, workers, obstacles)
            return
        lim, why, ref = math.inf, None, None
        if r.emerg_t > 0:
            r.emerg_t -= dt
            lim, why = 0., 'emerg'
        hazard = self._scan_hazards(r, vehicles, workers, obstacles)
        if hazard:
            s = r.samples[hazard[0]][0]
            if s < lim:
                lim, why, ref = s, hazard[1], hazard[2]
        # Free lane before the nearest stopping point that any vehicle imposes (body ahead, yield,
        # keep-clear entry), whatever else is nearer; drives the hold hysteresis below.
        veh_room, veh_ref = math.inf, None
        if self._vehicle_hit is not None:
            vs = self._vehicle_hit[3] if len(self._vehicle_hit) > 3 else r.samples[self._vehicle_hit[0]][0]
            veh_room, veh_ref = vs-r.gap, self._vehicle_hit[2]
            if why == 'veh' and ref is veh_ref:
                lim = min(lim, vs)
        # Crossings and merges. AMRs have right of way over forklifts (Nav2 does not negotiate with
        # forklifts); between forklifts whoever arrives later yields, ties go to priority.
        y_to, y_lim = None, math.inf
        for q in vehicles:
            if q.agent is r or not q.samples or (q.agent is not None and q.agent.yield_to is r):
                continue
            reach = r.look+(q.agent.look if q.agent else 3.)+6
            if (q.x-r.pose[0])**2+(q.y-r.pose[1])**2 > reach*reach:
                continue
            fc = self._future_conflict(r, q)
            if not fc:
                continue
            s_a, s_b = r.samples[fc[0]][0], q.samples[fc[1]][0]
            if q.agent is None:
                give = True
            else:
                t_a = s_a/max(r.v, .5)
                t_b = math.inf if (q.v < .05 and q.agent.wait_t > .6) else s_b/max(q.v, .5)
                give = t_a > t_b+.35 or (abs(t_a-t_b) <= .35 and r.priority() < q.agent.priority())
                if r.yield_to is q.agent and t_b < math.inf and r.priority() < 100:
                    give = True
            if give:
                limit = max(0., s_a-.45)
                if limit < y_lim:
                    y_lim, y_to = limit, q
        if y_to and y_lim < lim:
            lim, why, ref = y_lim, 'yield', y_to
        if y_to and y_lim < veh_room:
            veh_room, veh_ref = y_lim, y_to
        # Keep clear: no stop for a vehicle with the body across a narrow corridor's mouth.
        zone = self._zone_ahead(r)
        if zone is not None:
            blocker = self._zone_blocker(r, zone[1], vehicles)
            if blocker is not None:
                if zone[0] < lim:
                    lim, why, ref = zone[0], 'yield', blocker
                if zone[0] < veh_room:
                    veh_room, veh_ref = zone[0], blocker
        if why in ('yield', 'veh') and ref is not None and math.cos(wrap(ref.yaw-r.pose[2])) > .8:
            following = r.why == 'follow' and r.ref is not None and r.ref.id == ref.id
            if ref.v > (.01 if following else .05):
                why = 'follow'
        r.yield_to = y_to.agent if y_to else None
        # Hold release: the way must stay clear for RESUME_DWELL (separate enter/leave conditions).
        if r.hold is not None:
            r.hold['clear'] = r.hold['clear']+dt if veh_room >= r.resume_room else 0.
            if veh_ref is not None:
                r.hold['ref'] = veh_ref
            if r.hold['clear'] >= RESUME_DWELL:
                r.hold = None
            elif why is None or why in VEHICLE_REASONS:
                why, ref = r.hold['why'], r.hold['ref']      # one stable reason while held
        # Target speed: cruise, curve limit, braking profile to the stopping point.
        vt = r.speed
        r.curve = False
        sm = r.samples
        for i in range(1, len(sm)):
            k = abs(wrap(sm[i][1][2]-sm[i-1][1][2]))/.35
            if k > .08:
                vc = math.sqrt(r.a_lat/k)
                allowed = math.sqrt(vc*vc+2*r.brake*sm[i-1][0])
                if allowed < vt:
                    vt, r.curve = allowed, True
        available = math.inf
        if lim < math.inf:
            available = lim-(0 if why == 'yield' else r.gap)
            vs = math.sqrt(2*r.brake*available) if available > 0 else 0.
            vt = min(vt, vs)
        if r.hold is not None:
            vt = 0.
        dv = vt-r.v
        if dv > 0:
            r.v += min(dv, r.accel*dt)
        else:
            if why == 'emerg':
                decel = 2*r.emerg
            elif why in VEHICLE_REASONS and available < math.inf:
                # Behind a vehicle: the deceleration that stops in the free lane (service braking at
                # least, emergency at most), instead of emergency braking on every speed change.
                decel = r.emerg if available <= 1e-3 else clamp(r.v*r.v/(2*available), r.brake, r.emerg)
            elif lim < math.inf:
                decel = r.emerg                  # people, objects, structure: as before
            else:
                decel = r.brake                  # curve, cruise, held: service braking
            r.v += max(dv, -decel*dt)
        r.v = max(r.v, 0.)
        stopped = r.v < STOP_SPEED
        # Enter a hold: stopped for a vehicle that is not driving away ahead of it (a leader being
        # followed opens the way by itself; the braking profile tracks it without a hold).
        if stopped and r.hold is None and why in ('veh', 'yield') and veh_room < r.resume_room:
            r.hold = {'why': why, 'ref': ref, 'clear': 0.}
        r.wait_t = r.wait_t+dt if stopped and (lim < math.inf or r.hold is not None) else 0.
        if r.wait_t > 12 and r.boost_t <= 0:
            r.boost_t = 5.
        r.boost_t -= dt
        if (why == 'veh' and ref is not None and r.wait_t > 1.5 and ref.agent is not None and
                ((ref.agent.why == 'veh' and ref.agent.ref is r.view_ref and r.priority() < ref.agent.priority())
                 or (r.wait_t > 9 and ref.agent.why in ('veh', 'yield') and ref.agent.wait_t > 3))
                and self._rear_clear(r, 1.2, vehicles, workers, obstacles)):
            r.backoff, r.wait_t, r.hold = {'left': 3., 'hold': 2.6, 'from': ref}, 0., None
        # User object on the lane: plan a lateral detour while there is room.
        r.next_plan -= dt
        if r.v > .4 or (r.wait_t > 20 and r.replans >= 3):
            r.replans = 0
        if why in ('obj', 'static') and r.detour and r.wait_t > 1.5:
            r.detour, r.next_plan = None, 0.
        if why == 'obj' and not r.detour and r.next_plan <= 0 and (r.wait_t > .8 or lim > 4.8):
            r.next_plan = 1.2
            r.detour_fail = not self._plan_detour(r, lim, ref.polygon, vehicles, obstacles)
            if r.detour_fail and lim < 2.2 and r.replans < 3 and self._rear_clear(r, 2.2, vehicles, workers, obstacles):
                r.replans += 1
                r.backoff, r.next_plan = {'left': 2.6, 'hold': .4, 'from': None}, 0.
        if not r.detour and why != 'obj':
            r.detour_fail = False
        r.why, r.ref = why, ref
        r.field = 2 if (why == 'emerg' or (lim < math.inf and lim <= r.prot+.05 and why not in ('follow', 'yield'))) \
            else 1 if (lim < math.inf or r.hold is not None or (r.curve and r.v < r.speed*.6)) else 0

    def step(self, dt, vehicles, workers, obstacles):
        """``vehicles`` holds VehicleViews for every forklift and every AMR."""
        if dt <= 0:
            return
        n = math.ceil(dt/.034)
        h = dt/n
        for _ in range(n):
            for r in self.forklifts:
                r.plan_samples()
            views = {id(v.agent): v for v in vehicles if v.agent is not None}
            for r in self.forklifts:
                r.view_ref = views.get(id(r))
            for r in self.forklifts:
                self._decide(r, vehicles, workers, obstacles, h)
            for r in self.forklifts:
                r.d += r.v*h
                r.pose = r.pose_at(r.d)
                r.obb = r.footprint(r.pose)
                if r.detour and r.d > r.detour['d1']+r.detour['ramp']:
                    r.detour = None
                view = views.get(id(r))
                if view is not None:
                    view.x, view.y, view.yaw, view.v, view.obb, view.samples = \
                        r.pose[0], r.pose[1], r.pose[2], r.v, r.obb, r.samples

    @staticmethod
    def state(r):
        if r.backoff or r.v < -.05:
            return 'reversing', r.why or ''
        if r.v < .06:
            return 'stopped', r.why or ''
        if r.why or r.curve:
            return 'slowing', r.why or 'curve'
        return 'moving', ''
