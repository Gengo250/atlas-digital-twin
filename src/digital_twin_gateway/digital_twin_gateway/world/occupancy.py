"""Spatial occupancy from camera observations (Phase 9).

Input: observation batches from the perception service, one per processed frame of a source: the source's
floor coverage (fraction of each zone's sample points it can see: camera model + static line of sight) and the
world-frame observations of its tracks (estimated floor position with ``sigma_m``, class, confidence, track id).
Nothing here reads simulation entity positions: the only inputs are what the cameras observed, plus the fleet's
own ROS telemetry used to attribute detections of AMRs to known robots (source attribution, never overwritten).

World objects: observations are fused across tracks and cameras in the world frame. A track keeps its fused
object; a new track joins an existing object of the same class only within the association gate (max of
``association_gate_m`` and 2σ), otherwise it starts a new object. The association kind is recorded
(``single_source`` / ``multi_source``) so identity uncertainty stays explicit.

Zones (``atlas_scene.zones``): corridor segments and station discs. State per zone:

    UNKNOWN              never observed by any source
    STALE                observed before, but no source has covered it for ``observation_expiry_s``
    FREE                 observed recently, no confirmed object inside for ``clearance_confirm_s``
    OCCUPIED             a confirmed object inside (e.g. a person crossing, a moving forklift)
    TEMPORARILY_BLOCKED  a person/forklift stationary inside for ``temporary_block_s`` (traffic waits; no graph change)
    BLOCKED              a static object (pallet, box, cone) present ``blockage_confirm_s``, or a person/forklift
                         stationary ``person_block_s`` → candidate graph restriction (VISUAL_OCCUPANCY)

A missing detection never frees a zone by itself: an object is dropped only when a source covering its zone
saw no matching observation for the drop time; without coverage the object stays (marked unconfirmed) until
``restriction_expiry_s``, after which it expires (event ``occupancy_expired``) instead of blocking forever.
A blocking static object with a person/forklift/AMR next to it (``occlusion_guard_m``) counts as not covered:
the neighbour may stand between it and the camera, and occlusion is not observed absence.
Partial coverage: a zone counts as observed when one source sees ``min_coverage`` of its sample points, so a FREE zone
may still have blind spots. Each zone reports ``coverage`` (largest fraction seen by one current source: a lower
bound of what all sources see together) and ``partial_coverage`` (below ``full_coverage``), so the operator knows
that "free" only describes the visible part; the state rules themselves do not depend on it.
Clearing needs ``clearance_confirm_s`` of observed absence (hysteresis against flicker). Times use the
occupancy clock: simulation seconds in the lite twin (frames are stamped with the engine time they show).
"""
from collections import deque
from dataclasses import dataclass, field
import math
import time

STATIC_CLASSES = ('pallet', 'box', 'cone')
MOBILE_CLASSES = ('person', 'forklift')
STATES = ('UNKNOWN', 'STALE', 'FREE', 'OCCUPIED', 'TEMPORARILY_BLOCKED', 'BLOCKED')


@dataclass
class FusedObject:
    id: str
    class_votes: dict
    x: float
    y: float
    sigma: float
    first_seen: float
    last_seen: float
    first_wall: float
    observations: int = 0
    confidence_sum: float = 0.
    max_confidence: float = 0.
    sources: dict = field(default_factory=dict)       # source id → last occupancy-clock time
    tracks: set = field(default_factory=set)
    history: deque = field(default_factory=lambda: deque(maxlen=40))   # (t, x, y)
    stationary_since: float | None = None
    zones: frozenset = frozenset()
    confirmed_at: float | None = None
    confirmed_wall: float | None = None
    telemetry_robot: str | None = None
    model_version: str | None = None
    calibration_versions: set = field(default_factory=set)
    last_wall: float | None = None      # capture wall time of the newest observation (synchronization latency)
    blocking_since: float | None = None

    @property
    def class_name(self):
        return max(self.class_votes.items(), key=lambda kv: kv[1])[0]

    @property
    def mean_confidence(self):
        return self.confidence_sum/max(1, self.observations)

    def speed(self, window=2.):
        pts = [p for p in self.history if p[0] >= self.history[-1][0]-window] if self.history else []
        if len(pts) < 2 or pts[-1][0]-pts[0][0] < .5:
            return None
        return math.dist(pts[0][1:], pts[-1][1:])/(pts[-1][0]-pts[0][0])


@dataclass
class ZoneStatus:
    zone_id: str
    state: str = 'UNKNOWN'
    observed_until: float | None = None
    first_observed: float | None = None
    coverage: dict = field(default_factory=dict)      # source id → (time, fraction)
    since: float | None = None                        # time the current state started
    occupied_since: float | None = None
    clear_since: float | None = None
    objects: tuple = ()
    confidence: float | None = None
    reason: str | None = None
    available_width: float | None = None
    last_change_wall: float | None = None


class OccupancyManager:
    def __init__(self, zones, config, events=None, wall=time.time, persist=None, metrics=None, connections_for_zone=None):
        self.zones = {z.id: z for z in zones}
        self.config = config
        self.events = events
        self.wall = wall
        self.persist = persist                      # callable(kind, dict)
        self.metrics = metrics
        self.status = {z.id: ZoneStatus(z.id) for z in zones}
        self.objects: dict[str, FusedObject] = {}
        self.track_object = {}                      # track id → fused object id
        self.sources = {}                           # source id → info dict (last batch, status, ...)
        self.seq = 0
        self.now = None
        self.robot_poses = {}                       # robot id → (x, y) from ROS telemetry
        self.connections_for_zone = connections_for_zone or {}
        self.inconsistencies = deque(maxlen=50)
        self.expired = 0
        self.observation_sample = {}                # object id → last persisted time

    # ---------------------------------------------------------------- inputs
    def set_robot_poses(self, poses):
        self.robot_poses = dict(poses)

    def ingest(self, batch):
        """One frame's observations of one source (dict, see module doc). Returns the number of observations
        accepted, or None when the frame is refused (out of order / repeated)."""
        c = self.config
        t = batch.get('sim_time')
        if t is None:
            t = batch.get('captured_wall', self.wall())
        source = batch['source_id']
        info = self.sources.setdefault(source, {'batches': 0, 'last_t': None, 'last_seq': None, 'source_type': batch.get('source_type'),
                                                'status': 'online', 'refused': 0})
        if info['last_seq'] is not None and batch.get('frame_seq') is not None and batch['frame_seq'] <= info['last_seq'] \
                and batch.get('session') == info.get('session'):
            info['refused'] += 1
            return None                              # out of order or repeated frame
        if info['last_t'] is not None and t < info['last_t']-1e-6 and batch.get('session') == info.get('session'):
            info['refused'] += 1
            return None
        info.update(batches=info['batches']+1, last_t=t, last_seq=batch.get('frame_seq'), session=batch.get('session'),
                    last_wall=self.wall(), camera_position=batch.get('camera_position'), model_version=batch.get('model_version'),
                    calibration_version=batch.get('calibration_version'), calibration_valid=batch.get('calibration_valid', True))
        if not batch.get('calibration_valid', True):
            return 0                                 # no spatial information without a valid calibration
        for zone_id, fraction in (batch.get('coverage') or {}).items():
            st = self.status.get(zone_id)
            if st is None or fraction < c.min_coverage:
                continue
            st.coverage[source] = (t, float(fraction))
            st.observed_until = t if st.observed_until is None else max(st.observed_until, t)
            if st.first_observed is None:
                st.first_observed = t
        accepted = 0
        for o in batch.get('observations', ()):
            if o.get('sigma_m', math.inf) > c.max_sigma_m or o.get('confidence', 0) < c.min_confidence*.75:
                continue
            self._associate(source, o, t, batch)
            accepted += 1
        return accepted

    def _associate(self, source, o, t, batch):
        c = self.config
        cls = o['class_name']
        track = o['track_id']
        obj = self.objects.get(self.track_object.get(track))
        if obj is None:
            best, best_d = None, math.inf
            for cand in self.objects.values():
                # A held blocking static object (kept through an occlusion, F12.14) does not move: a new track at its
                # place is the same object, however long it was hidden (else duplicates pile up at one spot).
                held = cand.class_name in STATIC_CLASSES and cand.blocking_since is not None
                if cand.class_name != cls or (t-cand.last_seen > c.track_expiry_s*2 and not held):
                    continue
                d = math.dist((cand.x, cand.y), (o['x'], o['y']))
                gate = max(c.association_gate_m, 2*math.hypot(cand.sigma, o['sigma_m']))
                if d <= gate and d < best_d:
                    best, best_d = cand, d
            if best is None:
                self.seq += 1
                best = FusedObject(f'vobj_{self.seq:05d}', {}, o['x'], o['y'], o['sigma_m'], t, t, batch.get('captured_wall', self.wall()))
                self.objects[best.id] = best
            obj = best
            self.track_object[track] = obj.id
        # Inverse-variance fusion with a forgetting factor (objects move): newest evidence dominates.
        w_old = 1/max(obj.sigma, .05)**2*.5
        w_new = 1/max(o['sigma_m'], .05)**2
        obj.x = (obj.x*w_old+o['x']*w_new)/(w_old+w_new)
        obj.y = (obj.y*w_old+o['y']*w_new)/(w_old+w_new)
        obj.sigma = max(.05, (w_old+w_new)**-.5)
        obj.class_votes[cls] = obj.class_votes.get(cls, 0)+1
        obj.last_seen = max(obj.last_seen, t)
        captured = batch.get('captured_wall')
        if captured is not None and (obj.last_wall is None or captured > obj.last_wall):
            obj.last_wall = captured
        obj.observations += 1
        obj.confidence_sum += o['confidence']
        obj.max_confidence = max(obj.max_confidence, o['confidence'])
        obj.sources[source] = t
        obj.tracks.add(track)
        obj.history.append((t, obj.x, obj.y))
        obj.model_version = batch.get('model_version')
        if batch.get('calibration_version'):
            obj.calibration_versions.add(batch['calibration_version'])
        if obj.confirmed_at is None and obj.observations >= c.min_observations and obj.mean_confidence >= c.min_confidence \
                and t-obj.first_seen >= c.occupancy_confirm_s:
            obj.confirmed_at, obj.confirmed_wall = t, self.wall()
            self._emit('object_detected', obj.id, {'class_name': obj.class_name, 'x': round(obj.x, 2), 'y': round(obj.y, 2),
                                                   'sigma_m': round(obj.sigma, 2), 'sources': sorted(obj.sources),
                                                   'tracks': sorted(obj.tracks)[:8]}, obj.mean_confidence, t, batch)
        if self.persist and obj.confirmed_at is not None and t-self.observation_sample.get(obj.id, -1e9) >= 1.:
            self.observation_sample[obj.id] = t
            self.persist('observation', {'source_id': source, 'track_id': track, 'object_id': obj.id, 'class_name': cls,
                                         'confidence': o['confidence'], 'x': o['x'], 'y': o['y'], 'sigma_m': o['sigma_m'],
                                         'sim_time': batch.get('sim_time'), 'frame_seq': batch.get('frame_seq'),
                                         'model_version': batch.get('model_version'), 'calibration_version': batch.get('calibration_version')})

    def _emit(self, kind, entity, payload, confidence, t, batch=None):
        if self.events is None:
            return
        self.events.emit(kind, source='computer_vision', entity_id=entity, payload=payload,
                         confidence=None if confidence is None else max(0., min(1., float(confidence))), sim_time=t,
                         model_version=(batch or {}).get('model_version'), calibration_version=(batch or {}).get('calibration_version'))

    # ---------------------------------------------------------------- evaluation
    def _covered(self, zone_id, t):
        st = self.status.get(zone_id)
        return st is not None and st.observed_until is not None and t-st.observed_until <= self.config.observation_expiry_s

    def evaluate(self, now):
        """Advance object lifetimes and zone states to ``now`` (occupancy clock); returns the transitions."""
        c = self.config
        self.now = now
        # -------------------------------------------------- object lifetime, stationarity, attribution
        for obj in list(self.objects.values()):
            inside = frozenset(z.id for z in self.zones.values() if z.contains(obj.x, obj.y, min(obj.sigma, .3)))
            static = obj.class_name in STATIC_CLASSES
            drop_after = c.track_expiry_s*(2.5 if static and obj.blocking_since is not None else 1.)
            covered = any(self._covered(z, now) for z in inside) if inside else False
            if covered and static and obj.blocking_since is not None and self._possibly_occluded(obj, now):
                covered = False          # not seen is not observed absent while something may stand in front of it
            unseen = now-obj.last_seen
            if (covered and unseen > drop_after) or (not covered and unseen > max(drop_after, c.restriction_expiry_s)) \
                    or (obj.confirmed_at is None and unseen > c.track_expiry_s):
                if not covered and obj.confirmed_at is not None:
                    self.expired += 1
                    self._emit('occupancy_expired', obj.id, {'class_name': obj.class_name, 'zones': sorted(obj.zones),
                                                              'unseen_s': round(unseen, 1)}, None, now)
                self._drop(obj, now)
                continue
            speed = obj.speed()
            moving = speed is not None and speed > c.stationary_speed
            if moving:
                obj.stationary_since = None
            elif obj.stationary_since is None and speed is not None:
                obj.stationary_since = obj.history[0][0] if len(obj.history) else now
            if obj.class_name == 'amr':
                near = [(math.dist((obj.x, obj.y), p), r) for r, p in self.robot_poses.items()]
                d, robot = min(near) if near else (math.inf, None)
                robot = robot if d <= max(1.2, 2*obj.sigma) else None
                if robot is None and obj.confirmed_at is not None and obj.telemetry_robot is None:
                    self.inconsistencies.append({'object': obj.id, 'kind': 'amr_without_telemetry', 'at': now,
                                                 'x': round(obj.x, 2), 'y': round(obj.y, 2)})
                obj.telemetry_robot = robot
            if obj.confirmed_at is not None and obj.zones != inside:
                for z in inside-obj.zones:
                    self._emit('object_entered_zone', obj.id, {'zone': z, 'class_name': obj.class_name}, obj.mean_confidence, now)
                for z in obj.zones-inside:
                    self._emit('object_exited_zone', obj.id, {'zone': z, 'class_name': obj.class_name}, obj.mean_confidence, now)
            obj.zones = inside
        # -------------------------------------------------- zone states
        transitions = []
        by_zone = {}
        for obj in self.objects.values():
            if obj.confirmed_at is None or obj.telemetry_robot is not None:
                continue                              # unconfirmed, or one of the fleet's own robots (coordinator's job)
            for z in obj.zones:
                by_zone.setdefault(z, []).append(obj)
        for zone_id, st in self.status.items():
            objs = by_zone.get(zone_id, [])
            new, reason = self._state(st, objs, now)
            if objs:
                st.occupied_since = st.occupied_since if st.occupied_since is not None else now
                st.clear_since = None
            else:
                st.occupied_since = None
                if st.clear_since is None and self._covered(zone_id, now):
                    st.clear_since = now
            st.objects = tuple(sorted(o.id for o in objs))
            st.confidence = round(max((o.mean_confidence for o in objs), default=0.) or 0., 3) if objs else None
            st.available_width = self._available_width(self.zones[zone_id], objs)
            if new != st.state:
                transitions.append((zone_id, st.state, new, reason))
                self._transition(st, new, reason, now)
            st.reason = reason
        for obj in self.objects.values():
            blocking = obj.confirmed_at is not None and any(self.status[z].state == 'BLOCKED' for z in obj.zones) \
                and self._blocks(obj, now)
            obj.blocking_since = (obj.blocking_since or now) if blocking else None
        if self.metrics:
            counts = {s: 0 for s in STATES}
            for st in self.status.values():
                counts[st.state] += 1
            for s, n in counts.items():
                self.metrics.zones.labels(s).set(n)
            per_class = {}
            for o in self.objects.values():
                if o.confirmed_at is not None:
                    per_class[o.class_name] = per_class.get(o.class_name, 0)+1
            for k in ('person', 'forklift', 'amr', 'pallet', 'box', 'cone'):
                self.metrics.fused_objects.labels(k).set(per_class.get(k, 0))
        return transitions

    def _possibly_occluded(self, obj, now):
        """A recently seen person/forklift/AMR, or a fleet robot (telemetry), stands within ``occlusion_guard_m`` of
        the object. F12.14: a worker standing between cam_02 and a pallet hid it for > 6 s every ~20 s; each time
        the pallet was dropped as observed absent and the visual restriction was released while it was still there."""
        c = self.config
        reach = c.occlusion_guard_m+obj.sigma
        for other in self.objects.values():
            if other is obj or other.class_name in STATIC_CLASSES or other.confirmed_at is None \
                    or now-other.last_seen > c.track_expiry_s*2:
                continue
            if math.dist((obj.x, obj.y), (other.x, other.y)) <= reach+other.sigma:
                return True
        return any(math.dist((obj.x, obj.y), p) <= reach for p in self.robot_poses.values())

    def _blocks(self, obj, now):
        c = self.config
        if obj.class_name in STATIC_CLASSES:
            return now-obj.confirmed_at >= c.blockage_confirm_s-c.occupancy_confirm_s or now-obj.first_seen >= c.blockage_confirm_s
        if obj.class_name in MOBILE_CLASSES:
            return obj.stationary_since is not None and now-obj.stationary_since >= c.person_block_s
        return False

    def _state(self, st, objs, now):
        c = self.config
        if st.observed_until is None:
            return 'UNKNOWN', 'never observed'
        covered = now-st.observed_until <= c.observation_expiry_s
        if objs:
            blocking = [o for o in objs if self._blocks(o, now)]
            if blocking:
                o = blocking[0]
                reason = 'persistent_obstacle' if o.class_name in STATIC_CLASSES else f'stationary_{o.class_name}'
                return 'BLOCKED', f'{reason}:{o.class_name}'
            temp = [o for o in objs if o.class_name in MOBILE_CLASSES and o.stationary_since is not None
                    and now-o.stationary_since >= c.temporary_block_s]
            if temp:
                return 'TEMPORARILY_BLOCKED', f'stationary_{temp[0].class_name}'
            if not covered:
                return 'STALE', 'objects unconfirmed: no current coverage'
            return 'OCCUPIED', 'moving_' + objs[0].class_name if any(o.stationary_since is None for o in objs) else objs[0].class_name
        if not covered:
            return 'STALE', 'no current coverage'
        if st.state in ('OCCUPIED', 'TEMPORARILY_BLOCKED', 'BLOCKED') and (st.clear_since is None or now-st.clear_since < c.clearance_confirm_s):
            return st.state, 'clearance not yet confirmed'
        return 'FREE', 'observed free'

    def _transition(self, st, new, reason, now):
        previous = st.state
        st.state, st.since, st.last_change_wall = new, now, self.wall()
        kind = {'OCCUPIED': 'zone_occupied', 'BLOCKED': 'zone_blocked', 'TEMPORARILY_BLOCKED': 'zone_temporarily_blocked',
                'STALE': 'zone_stale'}.get(new)
        if new == 'FREE' and previous in ('OCCUPIED', 'BLOCKED', 'TEMPORARILY_BLOCKED'):
            kind = 'zone_cleared'
        payload = {'zone': st.zone_id, 'state': new, 'previous_state': previous, 'reason': reason, 'objects': list(st.objects),
                   'sources': sorted(st.coverage), 'available_width_m': st.available_width, 'coverage': self.current_coverage(st, now),
                   'connections': sorted(self.connections_for_zone.get(st.zone_id, ()))[:16]}
        if kind and not (previous == 'UNKNOWN' and new in ('FREE', 'STALE')):
            self._emit(kind, st.zone_id, payload, st.confidence, now)
        if self.persist:
            self.persist('zone', {'zone_id': st.zone_id, 'state': new, 'previous_state': previous, 'sim_time': now, 'confidence': st.confidence,
                                  'objects': list(st.objects), 'sources': sorted(st.coverage), 'reason': reason})

    def _drop(self, obj, now):
        self.objects.pop(obj.id, None)
        for track in obj.tracks:
            if self.track_object.get(track) == obj.id:
                self.track_object.pop(track, None)
        self.observation_sample.pop(obj.id, None)
        if self.persist and obj.confirmed_at is not None:
            self.persist('object', {'id': obj.id, 'class_name': obj.class_name, 'first_seen_sim': obj.first_seen, 'last_seen_sim': obj.last_seen,
                                    'sources': sorted(obj.sources), 'tracks': sorted(obj.tracks)[:32], 'max_confidence': obj.max_confidence,
                                    'x': obj.x, 'y': obj.y})

    @staticmethod
    def _available_width(zone, objs):
        if zone.kind == 'station' or zone.width is None:
            return None
        if not objs:
            return round(zone.width, 2)
        p = zone.polygon
        xs, ys = [q[0] for q in p], [q[1] for q in p]
        along_x = (max(xs)-min(xs)) >= (max(ys)-min(ys))
        lo, hi = (min(ys), max(ys)) if along_x else (min(xs), max(xs))
        intervals = []
        for o in objs:
            half = max(footprint_of(o.class_name))/2+o.sigma
            c = o.y if along_x else o.x
            intervals.append((max(lo, c-half), min(hi, c+half)))
        intervals.sort()
        gaps, cursor = [], lo
        for a, b in intervals:
            if a > cursor:
                gaps.append(a-cursor)
            cursor = max(cursor, b)
        gaps.append(hi-cursor)
        return round(max(0., max(gaps)), 2)

    # ---------------------------------------------------------------- outputs
    def blocking_objects(self):
        """Confirmed objects currently blocking a zone (BLOCKED state cause)."""
        return [o for o in self.objects.values() if o.blocking_since is not None]

    def virtual_obstacles(self):
        """Footprints of blocking objects for graph closures (estimated, enlarged by their uncertainty)."""
        out = []
        for o in self.blocking_objects():
            fp = footprint_of(o.class_name)
            side = max(fp)+2*o.sigma
            out.append(VirtualObstacle(o.id, o.x, o.y, 0., side, side, o.class_name, o.mean_confidence, tuple(sorted(o.zones)),
                                       o.first_wall, o.confirmed_wall, sorted(o.sources)))
        return out

    def current_coverage(self, st, now=None):
        """Largest fraction of the zone's sample points seen by one source within ``observation_expiry_s`` (a lower
        bound of the union of all sources), or None without current coverage."""
        now = self.now if now is None else now
        if now is None:
            return None
        current = [f for t, f in st.coverage.values() if now-t <= self.config.observation_expiry_s]
        return round(max(current), 2) if current else None

    def snapshot(self, limit_objects=64):
        zones = []
        for st in self.status.values():
            if st.state == 'UNKNOWN':
                continue
            zones.append({'id': st.zone_id, 'state': st.state, 'reason': st.reason, 'objects': list(st.objects)[:16],
                          'sources': sorted(st.coverage)[:8], 'confidence': st.confidence, 'since': st.since,
                          'age_s': None if st.observed_until is None or self.now is None else round(self.now-st.observed_until, 2),
                          'available_width_m': st.available_width, 'coverage': (cov := self.current_coverage(st)),
                          'partial_coverage': cov is not None and cov < self.config.full_coverage,
                          'occupied_s': None if st.occupied_since is None or self.now is None else round(self.now-st.occupied_since, 1)})
        objects = []
        for o in sorted(self.objects.values(), key=lambda o: -o.last_seen)[:limit_objects]:
            if o.confirmed_at is None:
                continue
            objects.append({'id': o.id, 'class_name': o.class_name, 'x': round(o.x, 2), 'y': round(o.y, 2), 'sigma_m': round(o.sigma, 2),
                            'confidence': round(o.mean_confidence, 3), 'sources': sorted(o.sources)[:8], 'tracks': len(o.tracks),
                            'association': 'multi_source' if len(o.sources) > 1 else 'single_source',
                            'stationary_s': None if o.stationary_since is None or self.now is None else round(self.now-o.stationary_since, 1),
                            'age_s': None if self.now is None else round(self.now-o.last_seen, 2), 'zones': sorted(o.zones)[:4],
                            'blocking': o.blocking_since is not None, 'telemetry_robot': o.telemetry_robot,
                            'footprint': list(footprint_of(o.class_name)),
                            'observed_wall': None if o.last_wall is None else round(o.last_wall, 3)})
        return {'zones': zones, 'objects': objects, 'unknown_zones': sum(1 for s in self.status.values() if s.state == 'UNKNOWN'),
                'inconsistencies': list(self.inconsistencies)[-10:]}


@dataclass(frozen=True)
class VirtualObstacle:
    """Duck-typed like a WorldObstacle for ``MissionRouting.closures`` (id, x, y, yaw, length, width)."""
    id: str
    x: float
    y: float
    yaw: float
    length: float
    width: float
    class_name: str
    confidence: float
    zones: tuple
    first_wall: float
    confirmed_wall: float | None
    sources: list


def footprint_of(class_name):
    return {'person': (.5, .5), 'forklift': (2.6, 1.2), 'amr': (.97, .61), 'pallet': (1.22, 1.02), 'box': (.62, .52),
            'cone': (.42, .42)}.get(class_name, (.6, .6))
