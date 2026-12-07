"""Mission history and metrics (Phase 11): one record per mission, its status history and route revisions.

``on_update`` is called for every mission change (WorldStore.update_mission; any thread). It derives the
operational events (created, started, waiting, recovering, blocked, replanned, completed, failed, cancelled)
and queues the database writes. ``tick`` (Gateway world publisher, simulation time) accumulates the measured
metrics of running missions: travelled distance from the robot's pose (the engine's world-state, the same
data shown in the twin), waiting time by reason, and the simulated battery energy used. The planned distance
is the route's length (graph missions) as computed by the planner.

Gateway restart: missions of an earlier session still pending/active/waiting/recovering in the database are
marked ``failed`` with ``interrupted`` and the reason (their outcome is unknown; never reported succeeded).
"""
from datetime import datetime, timezone
import math
import threading
import time
from sqlalchemy import select, update
from . import schema

EVENT_FOR = {'pending': 'mission_created', 'active': 'mission_started', 'waiting': 'mission_waiting', 'recovering': 'mission_recovering',
             'blocked': 'mission_blocked', 'succeeded': 'mission_completed', 'failed': 'mission_failed',
             'canceled': 'mission_cancelled', 'rejected': 'mission_rejected'}
RUNNING = ('pending', 'active', 'recovering', 'waiting')
ENDED = ('succeeded', 'failed', 'canceled', 'rejected', 'blocked')


def utcnow():
    return datetime.now(timezone.utc)


class MissionRecorder:
    def __init__(self, db=None, events=None, metrics=None, session_id=None, scenario_run_id=None, alerts=None, settings=None):
        self.db, self.events, self.metrics, self.alerts, self.settings = db, events, metrics, alerts, settings
        self.session_id, self.scenario_run_id = session_id, scenario_run_id
        self.lock = threading.Lock()
        self.known = {}                      # mission id → dict(status, revision, started, ...)
        self.stats = {}                      # mission id → accumulators
        self.sim_time = None
        self.restriction_info = None         # callable(connections) → (sources, restriction ids) for replans
        # Nav2 feedback updates a driving mission ~20 times per second per robot. The row is rewritten at once on
        # every status, waiting or route change and at the end; progress alone (distance, recoveries counters) at
        # most every ``progress_write_s`` (F10.4: one write per feedback put 255 000 UPDATEs on 46 missions and
        # delayed final statuses by ~40 s under the 3-AMR load).
        self.progress_write_s = 2.0
        self.clock = time.monotonic

    def recover_interrupted(self):
        if self.db is None or not self.db.available:
            return 0
        with self.db.transaction() as session:
            q = update(schema.MissionRecord).where(schema.MissionRecord.status.in_(RUNNING), schema.MissionRecord.session_id != self.session_id) \
                .values(status='failed', interrupted=True, ended_at=utcnow(), updated_at=utcnow(),
                        detail='Gateway restarted before the mission ended: outcome unknown (not completed)')
            n = session.execute(q).rowcount or 0
        if n and self.events:
            self.events.emit('mission_interrupted', source='gateway', payload={'missions': n, 'reason': 'gateway restart'})
        return n

    # ---------------------------------------------------------------- mission changes (any thread)
    def on_update(self, m):
        now = utcnow()
        with self.lock:
            prev = self.known.get(m.id)
            first = prev is None
            status_changed = first or prev['status'] != m.status or prev.get('waiting_for') != m.waiting_for
            revision = m.route.revision if m.route else 0
            revised = m.route is not None and (first or revision > prev.get('revision', 0))
            st = self.stats.setdefault(m.id, {'travelled': 0., 'waiting': {}, 'last_pose': None, 'last_sim': None, 'sim_created': self.sim_time,
                                              'started_at': None, 'sim_started': None, 'energy': 0., 'last_battery': None,
                                              'robot': m.robot_id, 'status': m.status, 'waiting_for': None, 'wait_alerted': False})
            st['status'], st['waiting_for'] = m.status, m.waiting_for
            if m.status == 'active' and st['started_at'] is None:
                st['started_at'], st['sim_started'] = now, self.sim_time
            self.known[m.id] = {'status': m.status, 'revision': revision, 'waiting_for': m.waiting_for}
            ended = m.status in ENDED
            if ended:
                st['sim_ended'] = self.sim_time
            tick = self.clock()
            write = first or status_changed or revised or m.recoveries != prev.get('recoveries') or m.detail != prev.get('detail') \
                or tick-st.get('last_write', -math.inf) >= self.progress_write_s
            if write:
                st['last_write'] = tick
            self.known[m.id].update(recoveries=m.recoveries, detail=m.detail)
        # The mission row first: status history and route revisions reference it (foreign keys, queue order).
        if write:
            self._upsert(m, now)
        if status_changed:
            if first or prev['status'] != m.status:
                kind = EVENT_FOR.get(m.status)
                if first and m.status != 'pending':
                    self._event('mission_created', m, {'status': m.status})
                if m.status == 'pending' and first and m.robot_id:
                    self._event('mission_assigned', m, {'robot_id': m.robot_id})
                if kind:
                    self._event(kind, m, {'status': m.status, 'detail': m.detail, 'waiting_for': m.waiting_for,
                                          'waiting_on': m.waiting_on})
            self._history(m, now)
            if ended and self.metrics:
                self.metrics.missions.labels(m.status).inc()
                if st.get('sim_started') is not None and self.sim_time is not None:
                    self.metrics.mission_duration.observe(max(0., self.sim_time-st['sim_started']))
            if self.alerts is not None:
                if m.status == 'blocked':
                    self.alerts.raise_alert('mission_blocked', m.id, f'Missão {m.id} de {m.robot_id} bloqueada: {m.detail or "sem detalhe"}',
                                            entity_id=m.robot_id, source='fleet_coordinator')
                elif m.status == 'failed':
                    self.alerts.raise_alert('mission_failed', m.id, f'Missão {m.id} de {m.robot_id} falhou: {m.detail or "sem detalhe"}',
                                            entity_id=m.robot_id, source='fleet_coordinator')
                if ended:
                    self.alerts.resolve('excessive_waiting', m.id, f'missão encerrada ({m.status})')
        if revised and m.route.revision >= 1:
            self._revision(m, now)

    def _event(self, kind, m, payload):
        if self.events:
            self.events.emit(kind, source='fleet_coordinator', entity_id=m.robot_id, sim_time=self.sim_time, correlation_id=m.id,
                             payload={'mission_id': m.id, 'destination': m.destination, 'strategy': m.strategy, **payload})

    def _history(self, m, now):
        if self.db is None:
            return
        sim = self.sim_time
        self.db.submit(lambda s: s.add(schema.MissionStatusHistory(mission_id=m.id, status=m.status, detail=m.detail, waiting_for=m.waiting_for,
                                                                   waiting_on=m.waiting_on, at=now, sim_time=sim)), 'mission_history')

    def _revision(self, m, now):
        r = m.route
        sources, ids = (self.restriction_info(r.closed_connections) if self.restriction_info and r.closed_connections else ([], []))
        if r.revision > 1 or r.reason != 'initial':
            if self.metrics:
                self.metrics.replans.labels(r.reason).inc()
            self._event('mission_replanned', m, {'revision': r.revision, 'reason': r.reason, 'distance_m': r.distance_m,
                                                 'closed_connections': list(r.closed_connections)[:16], 'restriction_sources': sources,
                                                 'restrictions': ids[:16]})
        if self.metrics:
            self.metrics.planning_seconds.observe(r.planning_ms/1000)
        if self.db is None:
            return
        sim = self.sim_time
        row = dict(mission_id=m.id, revision=r.revision, reason=r.reason, algorithm=r.algorithm, distance_m=r.distance_m,
                   planning_ms=r.planning_ms, corridors=list(r.corridors), closed_connections=list(r.closed_connections),
                   blocking=list(r.blocking_obstacles), restriction_sources=sources, path=[list(p) for p in r.path], at=now, sim_time=sim)

        def job(session):
            exists = session.scalar(select(schema.MissionRouteRevision.id).where(schema.MissionRouteRevision.mission_id == m.id,
                                                                                  schema.MissionRouteRevision.revision == r.revision))
            if exists is None:
                session.add(schema.MissionRouteRevision(**row))
        # The mission row exists first (foreign key): on_update queues the upsert before this job.
        self.db.submit(job, 'route_revision')

    def _upsert(self, m, now):
        if self.db is None:
            return
        with self.lock:
            st = dict(self.stats.get(m.id, {}))
        ended = m.status in ENDED
        duration = None
        if st.get('sim_started') is not None:
            end = st.get('sim_ended') if ended else self.sim_time
            duration = None if end is None else max(0., end-st['sim_started'])
        values = dict(id=m.id, session_id=self.session_id, robot_id=m.robot_id, destination=m.destination, strategy=m.strategy,
                      status=m.status, detail=m.detail, created_at=m.created_at, updated_at=now, started_at=st.get('started_at'),
                      ended_at=now if ended else None, sim_created=st.get('sim_created'), sim_ended=st.get('sim_ended') if ended else None,
                      planned_distance_m=m.route.distance_m if m.route and m.route.revision == 1 else None,
                      travelled_m=round(st.get('travelled', 0.), 3), duration_s=duration,
                      waiting_s=round(sum(st.get('waiting', {}).values()), 2), waiting_by_reason={k: round(v, 2) for k, v in st.get('waiting', {}).items()},
                      replans=m.route.replans if m.route else 0, recoveries=m.recoveries, route_revisions=m.route.revision if m.route else 0,
                      yields=m.yields, energy_wh=round(st['energy'], 4) if st.get('energy') else None, interrupted=False,
                      scenario_run_id=self.scenario_run_id)

        def job(session):
            row = session.get(schema.MissionRecord, m.id)
            if row is None:
                session.add(schema.MissionRecord(**values))
            else:
                for k, v in values.items():
                    if k == 'planned_distance_m' and v is None:
                        continue
                    if k == 'ended_at' and v is not None and row.ended_at is not None:
                        continue
                    setattr(row, k, v)
        self.db.submit(job, 'mission')

    # ---------------------------------------------------------------- metrics (world publisher, sim time)
    def tick(self, sim_time, entities, missions):
        """Accumulate measured metrics of running missions; ``entities`` world entities, ``missions`` robot → Mission."""
        if sim_time is None:
            return
        poses = {e.id: e for e in entities if e.type == 'amr'}
        flush = []
        with self.lock:
            dt_global = None if self.sim_time is None else sim_time-self.sim_time
            self.sim_time = sim_time
            for robot, m in missions.items():
                if m is None or m.status not in RUNNING:
                    continue
                st = self.stats.get(m.id)
                e = poses.get(robot)
                if st is None or e is None:
                    continue
                if st['last_pose'] is not None and st['last_sim'] is not None:
                    dt = sim_time-st['last_sim']
                    if 0 < dt < 5:
                        step = math.dist(st['last_pose'], (e.x, e.y))
                        if step < 3.:               # a jump (teleport, reset) is not travel
                            st['travelled'] += step
                        if m.status == 'waiting':
                            reason = m.waiting_for or 'unspecified'
                            st['waiting'][reason] = st['waiting'].get(reason, 0.)+dt
                battery = getattr(e, 'battery', None)
                energy = getattr(battery, 'energy_wh', None) if battery is not None else None
                if energy is not None:
                    # energy drawn during the mission (charging raises it: only decreases count)
                    if st['last_battery'] is not None and energy < st['last_battery']:
                        st['energy'] += st['last_battery']-energy
                    st['last_battery'] = energy
                st['last_pose'], st['last_sim'] = (e.x, e.y), sim_time
                waited = sum(st['waiting'].values())
                if self.alerts is not None and self.settings is not None and waited > self.settings.excessive_wait_s and not st['wait_alerted']:
                    st['wait_alerted'] = True
                    flush.append(('alert', m, waited))
                if int(sim_time) % 5 == 0 and (dt_global or 0) > 0 and int(sim_time-dt_global) % 5 != 0:
                    flush.append(('upsert', m, None))
        for kind, m, waited in flush:
            if kind == 'alert':
                self.alerts.raise_alert('excessive_waiting', m.id, f'{m.robot_id} aguarda há {waited:.0f} s ({m.waiting_for or "motivo não informado"})',
                                        entity_id=m.robot_id, source='fleet_coordinator')
            else:
                self._upsert(m, utcnow())
        if self.metrics:
            running = [m for m in missions.values() if m is not None and m.status in RUNNING]
            self.metrics.active_missions.set(len(running))
            for reason in ('station', 'corridor', 'robot', 'person'):
                self.metrics.waiting_robots.labels(reason).set(sum(1 for m in running if m.status == 'waiting' and m.waiting_for == reason))
