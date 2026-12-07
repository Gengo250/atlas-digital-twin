"""The Gateway's operational runtime: wires the database, events, auth, alerts, missions, occupancy,
restrictions, replay snapshots and media into the existing Gateway without changing its ROS behaviour.

Threads: ROS callbacks (mission updates), the asyncio loop (world publisher, coordination, API) and the DB
writer. Every hook here is non-blocking (in-memory state + queued writes).
"""
from datetime import datetime, timezone
import json
import logging

import threading
import time
import urllib.request

from . import schema
from .alerts import AlertManager
from .auth import Audit, AuthService
from .db import Database
from .events import EventBus
from .media import MediaError, MediaStore
from .metrics import GatewayMetrics
from .missions import MissionRecorder
from ..world.occupancy import OccupancyManager
from ..world.restrictions import RestrictionRegistry

log = logging.getLogger('atlas.ops')


def utcnow():
    return datetime.now(timezone.utc)


def load_scene_zones(scene_path):
    try:
        from atlas_scene.zones import load_zones
    except ImportError:
        return []
    if scene_path is None:
        return []
    try:
        return load_zones(json.loads(open(scene_path).read()))
    except (OSError, ValueError, KeyError) as error:
        log.warning(f'zones unavailable: {error}')
        return []


class OpsRuntime:
    def __init__(self, settings, ops, world, scene_path=None, zones=None, metrics=None, db=None, media=None):
        self.settings, self.ops, self.world = settings, ops, world
        self.session_id = world.session_id
        self.scene_path = scene_path
        self.metrics = metrics or GatewayMetrics()
        self.db = db
        if self.db is None and ops.db_configured:
            try:
                self.db = Database(ops.database_url.get_secret_value(), ops.database_pool_size, ops.write_queue_size,
                                   ops.retry_buffer, self.metrics)
            except Exception as error:                 # bad URL / driver: run without persistence, say why
                log.error(f'operational database not usable: {error}')
                self.db = None
        self.events = EventBus(self.session_id, persist=self._persist_event if self.db else None, metrics=self.metrics)
        self.audit = Audit(self.db)
        self.auth = AuthService(ops, self.db, self.audit, self.metrics, settings.allowed_origins)
        self.alerts = AlertManager(ops, self.db, self.events, self.metrics, self.session_id,
                                   scope=ops.scenario_run_id if ops.session_kind == 'scenario' else None)
        self.missions = MissionRecorder(self.db, self.events, self.metrics, self.session_id, ops.scenario_run_id, self.alerts, ops)
        self.media = media if media is not None else MediaStore(ops, self.db, self.metrics)
        self.zones = zones if zones is not None else load_scene_zones(scene_path)
        self.occupancy = OccupancyManager(self.zones, ops.occupancy, self.events, persist=self._persist_occupancy, metrics=self.metrics)
        self.restrictions = RestrictionRegistry(self.events, persist=self._persist_restriction, metrics=self.metrics)
        self.restrictions_closed_paths = {}
        self.perception_mode = ops.perception_mode
        self.perception = {'last_batch_wall': None, 'sources': {}, 'reported': {}}
        self.snapshot_period = 1/ops.snapshot_hz
        self.last_snapshot = 0.
        self.snapshot_seq = 0
        self.last_world_seen = None
        self.telemetry_state = 'unknown'
        self.perception_state = 'unknown'
        self.battery_level = {}
        self.charging = {}
        self.db_state = None
        self.media_state = None
        self.lock = threading.Lock()
        self.alerts.evidence_fetcher = self._evidence if self.media.client is not None else None
        world.mission_observer = self.missions.on_update
        world.extension = self.extension
        world.ops = self
        self.missions.restriction_info = lambda conns: (self.restrictions.sources_for(set(conns), self.perception_mode),
                                                        self.restrictions.restriction_ids(set(conns), self.perception_mode))
        if self.db is not None:
            self.db.on_gap = self._gap

    # ---------------------------------------------------------------- lifecycle
    def start(self):
        if self.db is not None:
            self.db.start()
            if self.db.available:
                try:
                    self.missions.recover_interrupted()
                    self.alerts.load_open()
                    self._seed_configuration()
                except Exception:
                    log.exception('operational start-up reads failed')
            started = utcnow()
            kind, run = self.ops.session_kind, self.ops.scenario_run_id
            self.db.submit(lambda s: s.merge(schema.TwinSession(id=self.session_id, kind=kind, started_at=started, scenario_run_id=run,
                                                                info={'gateway_port': self.settings.port, 'auth_mode': self.ops.auth_mode})), 'session')
        self.events.emit('session_started', source='gateway', payload={'kind': self.ops.session_kind, 'database': bool(self.db),
                                                                      'object_store': self.media.available})

    def stop(self):
        self.events.emit('session_ended', source='gateway')
        if self.db is not None:
            ended = utcnow()

            def end(session):
                row = session.get(schema.TwinSession, self.session_id)
                if row is not None:
                    row.ended_at, row.ended_reason = ended, 'shutdown'
            self.db.submit(end, 'session')
            self.db.flush(5.)
            self.db.stop()

    def maintenance(self):
        """Retention: expired media objects, old snapshots / observations / events (bounded deletes)."""
        removed = {'media': self.media.cleanup() if self.media.available else 0}
        if self.db is None or not self.db.available:
            return removed
        from datetime import timedelta
        from sqlalchemy import delete
        now = utcnow()
        plan = ((schema.WorldSnapshot, schema.WorldSnapshot.at, self.ops.retention_days_snapshots),
                (schema.PerceptionObservation, schema.PerceptionObservation.at, self.ops.retention_days_observations),
                (schema.OperationalEvent, schema.OperationalEvent.observed_at, self.ops.retention_days_events))
        with self.db.transaction() as session:
            for model, column, days in plan:
                result = session.execute(delete(model).where(column < now-timedelta(days=days)))
                removed[model.__tablename__] = result.rowcount
            session.execute(delete(schema.AuthSession).where(schema.AuthSession.expires_at < now-timedelta(days=7)))
        log.info('retention', extra={'removed': json.dumps(removed)})
        return removed

    def _seed_configuration(self):
        """Entity configuration records for the scene's entities, sources and zones (only missing ones)."""
        from .configstore import seed_from_scene
        seed_from_scene(self.db, self.scene_path, self.zones, self.settings)

    # ---------------------------------------------------------------- persistence callbacks
    def _persist_event(self, e):
        data = e.model_dump()

        def job(session):
            from .configstore import insert_ignore
            insert_ignore(session, schema.OperationalEvent, data, 'event_id')
        return self.db.submit(job, 'event')

    def _persist_occupancy(self, kind, d):
        if self.db is None:
            return
        at, sid = utcnow(), self.session_id
        if kind == 'zone':
            self.db.submit(lambda s: s.add(schema.ZoneOccupancyHistory(session_id=sid, at=at, **d)), 'occupancy')
        elif kind == 'observation':
            self.db.submit(lambda s: s.add(schema.PerceptionObservation(session_id=sid, at=at, **d)), 'observation')
        elif kind == 'object':
            row = dict(id=f'{sid[:8]}:{d["id"]}', session_id=sid, class_name=d['class_name'], first_seen=at, last_seen=at,
                       sources=d['sources'], tracks=d['tracks'], max_confidence=d['max_confidence'], last_x=d['x'], last_y=d['y'])
            self.db.submit(lambda s: s.merge(schema.TrackedObject(**row)), 'object')

    def _persist_restriction(self, kind, r):
        if self.db is None:
            return
        sid = self.session_id
        ts = lambda w: datetime.fromtimestamp(w, timezone.utc) if w else None
        row = dict(id=f'{sid[:8]}:{r.id}:{int(r.created_wall)}'[:128], session_id=sid, connection=r.connection, source=r.source, reason=r.reason,
                   confidence=r.confidence, status=r.status, created_at=ts(r.created_wall), confirmed_at=ts(r.confirmed_wall),
                   expires_at=ts(r.expires_wall), ended_at=utcnow() if r.status != 'ACTIVE' else None, blocking=list(r.blocking), zones=list(r.zones))
        self.db.submit(lambda s: s.merge(schema.Restriction(**row)), 'restriction')

    def _gap(self, first, last, count):
        self.events.emit('storage_gap', source='storage', payload={'first_loss': first.isoformat(), 'last_loss': last.isoformat(), 'writes_lost': count})

    # ---------------------------------------------------------------- perception
    def ingest(self, batch):
        t0 = time.time()
        source = batch['source_id']
        reported = self.perception['reported'].get(source, {})
        if batch.get('captured_wall'):
            self.metrics.observation_latency.observe(max(0., t0-batch['captured_wall']))
        with self.lock:
            accepted = self.occupancy.ingest(batch)
            self.perception['last_batch_wall'] = t0
            # freshness from the capture time when known (a delayed link must not look fresh), else from arrival
            captured = batch.get('captured_wall')
            fresh = min(t0, captured) if captured else t0
            self.perception['sources'][source] = {'kind': batch.get('source_type', 'unknown'), 'wall': fresh, 'arrived_wall': t0, 'fps': batch.get('fps'),
                                                  'calibration_valid': batch.get('calibration_valid', True),
                                                  'calibration_version': batch.get('calibration_version'), 'model_version': batch.get('model_version')}
        if accepted is None:
            self.metrics.observation_rejected.labels('out_of_order').inc()
        else:
            self.metrics.observation_batches.labels(source).inc()
        if not batch.get('calibration_valid', True):
            self.alerts.raise_alert('calibration_invalid', source, f'Calibração inválida para a fonte {source}: observações espaciais descartadas',
                                    entity_id=source, source='computer_vision')
        elif reported.get('calibration_invalid'):
            self.alerts.resolve('calibration_invalid', source, 'calibração válida recebida')
        return accepted

    def source_report(self, report):
        """Periodic status of every source from the perception service (connection, errors)."""
        now = time.time()
        for s in report.get('sources', ()):
            sid = s['id']
            prev = self.perception['reported'].get(sid, {})
            status = s.get('status', 'unknown')
            if status in ('offline', 'error') and prev.get('status') not in ('offline', 'error'):
                self.events.emit('source_disconnected', source='computer_vision', entity_id=sid, source_id=sid,
                                 payload={'status': status, 'error': s.get('last_error')})
                self.alerts.raise_alert('camera_disconnected', sid, f'Fonte de vídeo {sid} indisponível: {s.get("last_error") or status}',
                                        entity_id=sid, source='computer_vision')
            elif status == 'online' and prev.get('status') in ('offline', 'error'):
                self.events.emit('source_restored', source='computer_vision', entity_id=sid, source_id=sid, payload={'status': status})
                self.alerts.resolve('camera_disconnected', sid, 'fonte reconectada')
            self.perception['reported'][sid] = {'status': status, 'wall': now, 'kind': s.get('kind'), 'fps': s.get('fps'),
                                                'calibration_invalid': s.get('calibration') == 'invalid'}
        inference = report.get('inference', {})
        if inference.get('available') is False:
            self.alerts.raise_alert('inference_unavailable', 'perception', f'Inferência indisponível: {inference.get("reason", "")}'[:200],
                                    source='computer_vision')
        elif inference.get('available'):
            self.alerts.resolve('inference_unavailable', 'perception', 'inferência retomada')
        self.perception['service_wall'] = now

    def perception_availability(self):
        last = self.perception.get('service_wall') or self.perception.get('last_batch_wall')
        if last is None:
            return 'unknown'
        age = time.time()-last
        return 'online' if age < 5 else 'stale' if age < 20 else 'offline'

    def evaluate(self, sim_time, robot_poses=None):
        """Occupancy step (coordination loop); raises/resolves zone alerts."""
        with self.lock:
            if robot_poses is not None:
                self.occupancy.set_robot_poses(robot_poses)
            transitions = self.occupancy.evaluate(sim_time)
            blocking = {o.id: o for o in self.occupancy.blocking_objects()}
        for zone_id, old, new, reason in transitions:
            if new == 'BLOCKED':
                st = self.occupancy.status[zone_id]
                self.alerts.raise_alert('persistent_visual_obstacle', zone_id,
                                        f'Bloqueio confirmado pela visão em {zone_id}: {reason}; largura livre estimada '
                                        f'{st.available_width if st.available_width is not None else "—"} m',
                                        zone_id=zone_id, source='computer_vision', confidence=st.confidence,
                                        evidence=[{'kind': 'objects', 'objects': list(st.objects)[:8], 'sources': sorted(st.coverage)[:8]}])
            elif old == 'BLOCKED' and new in ('FREE', 'OCCUPIED', 'TEMPORARILY_BLOCKED'):
                self.alerts.resolve('persistent_visual_obstacle', zone_id, f'zona {new.lower()} após observação')
            elif old == 'BLOCKED' and new == 'STALE':
                pass                     # condition unknown: the alert stays open
        return transitions, blocking

    def restriction_closures(self, routing, sim_obstacles):
        """Effective closed connections for routing (mode-dependent) and the per-source updates."""
        sim = routing.closures(sim_obstacles) if sim_obstacles else {}
        self.restrictions.update('SIMULATION_OBSTACLE', sim, {o.id: {'reason': f'known obstacle {o.kind}', 'confidence': 1.}
                                                               for o in sim_obstacles})
        with self.lock:
            virtual = self.occupancy.virtual_obstacles()
        visual = routing.closures(virtual) if virtual else {}
        meta = {v.id: {'reason': f'visual {v.class_name}', 'confidence': v.confidence, 'zones': v.zones,
                       'first_wall': v.first_wall, 'confirmed_wall': v.confirmed_wall} for v in virtual}
        created, removed = self.restrictions.update('VISUAL_OCCUPANCY', visual, meta, expiry_s=self.ops.occupancy.restriction_expiry_s)
        for r in created:
            if r.source == 'VISUAL_OCCUPANCY':
                self.alerts.raise_alert('corridor_blocked', r.connection, f'Conexão {r.connection} fechada por ocupação visual ({r.reason})',
                                        zone_id=r.zones[0] if r.zones else None, source='computer_vision', confidence=r.confidence)
        for r in removed:
            if r.source == 'VISUAL_OCCUPANCY':
                self.alerts.resolve('corridor_blocked', r.connection, 'restrição visual removida (zona liberada)')
        self.restrictions.expire()
        lanes = getattr(routing, 'lanes', None)
        if lanes is not None:
            self.restrictions_closed_paths = {c: _lane_path(lanes, c) for c in {r.connection for r in self.restrictions.active.values()}}
        return self.restrictions.effective(self.perception_mode)

    def set_perception_mode(self, mode, principal):
        previous, self.perception_mode = self.perception_mode, mode
        self.events.emit('perception_mode_changed', source='operator', payload={'from': previous, 'to': mode, 'by': principal.username})
        return previous

    # ---------------------------------------------------------------- world publisher hook (20 Hz, asyncio thread)
    def world_tick(self, state):
        m = self.metrics
        sim = state.simulation
        m.ros_connected.set(1 if state.connection.ros == 'online' else 0)
        if sim.real_time_factor is not None:
            m.rtf.set(sim.real_time_factor)
        if sim.sim_time is not None:
            m.sim_time.set(sim.sim_time)
        m.overruns.set(sim.overruns)
        counts = {'amr': 0, 'human': 0, 'forklift': 0}
        for e in state.entities:
            counts[e.type] = counts.get(e.type, 0)+1
            if e.type == 'amr' and e.battery is not None:
                self._battery(e)
        for k, v in counts.items():
            m.entities.labels(k).set(v)
        for r in state.robots:
            m.navigation_online.labels(r.id).set(1 if r.interlock_availability == 'online' else 0)
        m.reservations.labels('station').set(sum(1 for s in state.stations if s.owner))
        m.reservations.labels('corridor').set(sum(1 for c in state.corridors if c.claimed_by))
        for ev in state.events:
            if ev.kind == 'contact' and (self.last_world_seen is None or ev.seq > self.last_world_seen):
                m.contacts.inc()
        if state.events:
            self.last_world_seen = max(self.last_world_seen or 0, state.events[-1].seq)
        self._telemetry(state)
        self._perception_health()
        self._storage_health()
        missions = {r.id: r.mission for r in state.robots}
        self.missions.tick(sim.sim_time if sim.availability == 'online' else None, state.entities, missions)
        now = time.monotonic()
        if self.db is not None and now-self.last_snapshot >= self.snapshot_period and sim.availability == 'online':
            self.last_snapshot = now
            self._snapshot(state)

    def _battery(self, e):
        b = e.battery
        level = b.level
        prev = self.battery_level.get(e.id)
        self.metrics.battery.labels(e.id).set(b.percent)
        if level != prev:
            self.battery_level[e.id] = level
            if level == 'critical':
                self.events.emit('battery_critical', source='simulation', entity_id=e.id, sim_time=b.sim_time, payload={'percent': b.percent})
                self.alerts.raise_alert('battery_critical', e.id, f'Bateria simulada de {e.id} em {b.percent:.0f}%', entity_id=e.id, source='simulation')
            elif level == 'low':
                self.events.emit('battery_low', source='simulation', entity_id=e.id, sim_time=b.sim_time, payload={'percent': b.percent})
                self.alerts.raise_alert('battery_low', e.id, f'Bateria simulada de {e.id} em {b.percent:.0f}%', entity_id=e.id, source='simulation')
            if level == 'ok':
                self.alerts.resolve('battery_low', e.id, f'bateria em {b.percent:.0f}%')
            if level != 'critical':
                self.alerts.resolve('battery_critical', e.id, f'bateria em {b.percent:.0f}%')
        if self.charging.get(e.id) != b.charging:
            if e.id in self.charging:
                self.events.emit('charging_started' if b.charging else 'charging_stopped', source='simulation', entity_id=e.id,
                                 sim_time=b.sim_time, payload={'percent': b.percent})
            self.charging[e.id] = b.charging

    def _telemetry(self, state):
        status = state.connection.simulation
        if status == self.telemetry_state:
            return
        previous, self.telemetry_state = self.telemetry_state, status
        if status in ('stale', 'offline') and previous in ('online',):
            self.events.emit('telemetry_stale', source='gateway', payload={'simulation': status, 'ros': state.connection.ros})
            self.alerts.raise_alert('telemetry_unavailable', 'simulation', f'Telemetria do motor {status}: estados exibidos podem estar desatualizados',
                                    source='gateway')
        elif status == 'online' and previous in ('stale', 'offline'):
            self.events.emit('telemetry_restored', source='gateway', payload={'simulation': status})
            self.alerts.resolve('telemetry_unavailable', 'simulation', 'telemetria restabelecida')

    def _perception_health(self):
        """The perception service went silent (no status report nor observation batch for 20 s): an alert, since
        every visual zone then goes STALE and visual restrictions can only expire. Never raised before the service
        has been seen once (a deployment without perception is not a failure)."""
        status = self.perception_availability()
        if status == self.perception_state or status == 'stale':
            return
        previous, self.perception_state = self.perception_state, status
        if status == 'offline' and previous == 'online':
            self.events.emit('inference_unavailable', source='gateway', payload={'perception': status})
            self.alerts.raise_alert('inference_unavailable', 'perception', 'Serviço de percepção sem comunicação: zonas visuais ficarão STALE',
                                    source='gateway')
        elif status == 'online' and previous == 'offline':
            self.events.emit('inference_restored', source='gateway', payload={'perception': status})
            self.alerts.resolve('inference_unavailable', 'perception', 'serviço de percepção restabelecido')

    def _storage_health(self):
        if self.db is not None and self.db.available != self.db_state:
            if self.db_state is not None:
                if self.db.available:
                    self.events.emit('storage_restored', source='storage', payload={'store': 'database'})
                    self.alerts.resolve('database_failure', 'database', 'banco operacional disponível')
                else:
                    self.events.emit('storage_unavailable', source='storage', payload={'store': 'database', 'error': self.db.last_error})
                    self.alerts.raise_alert('database_failure', 'database', f'Banco operacional indisponível: {self.db.last_error}', source='storage')
            self.db_state = self.db.available
        if self.media.client is not None and self.media.available != self.media_state:
            if self.media_state is not None and not self.media.available:
                self.alerts.raise_alert('storage_failure', 'object_store', f'Armazenamento de mídia indisponível: {self.media.last_error}', source='storage')
            elif self.media_state is False and self.media.available:
                self.alerts.resolve('storage_failure', 'object_store', 'armazenamento de mídia disponível')
            self.media_state = self.media.available

    def _snapshot(self, state):
        self.snapshot_seq += 1
        payload = compact_snapshot(state)
        row = dict(session_id=self.session_id, seq=self.snapshot_seq, at=state.timestamp, sim_time=state.simulation.sim_time, payload=payload)
        self.db.submit(lambda s: s.add(schema.WorldSnapshot(**row)), 'snapshot')

    # ---------------------------------------------------------------- evidence (background thread)
    def _evidence(self, alert):
        """Annotated frame of a source that saw the alert's zone, stored in object storage."""
        if alert['type'] not in ('persistent_visual_obstacle', 'corridor_blocked'):
            return []
        zone = alert.get('zone_id')
        st = self.occupancy.status.get(zone) if zone else None
        sources = sorted(st.coverage, key=lambda s: -st.coverage[s][0]) if st else []
        if not sources:
            return [{'kind': 'unavailable', 'reason': 'no source covers the zone'}]
        token = self.ops.service_token.get_secret_value() if self.ops.service_token else ''
        url = f'{self.ops.perception_url}/api/v1/perception/sources/{sources[0]}/frame.jpg'
        request = urllib.request.Request(url, headers={'Authorization': f'Bearer {token}'} if token else {})
        with urllib.request.urlopen(request, timeout=4) as response:
            data = response.read()
            frame = response.headers.get('X-Frame-Seq')
        try:
            asset = self.media.put(data, 'image/jpeg', 'alert_evidence', f'perception:{sources[0]}', access='VIEWER', related_alert=alert['id'],
                                   sync_record=False)
        except MediaError as error:
            return [{'kind': 'unavailable', 'reason': str(error)[:120]}]
        return [{'kind': 'annotated_frame', 'media_id': asset['id'], 'source_id': sources[0], 'frame_seq': frame, 'sha256': asset['sha256']}]

    # ---------------------------------------------------------------- world-state extension (inside WorldStore lock)
    def extension(self):
        snap = self.occupancy.snapshot()
        sources = []
        now = time.time()
        for sid, info in sorted(self.perception['sources'].items()):
            rep = self.perception['reported'].get(sid, {})
            age = now-info['wall']
            status = rep.get('status') if rep.get('status') in ('offline', 'error') else ('online' if age < 3 else 'stale' if age < 15 else 'offline')
            sources.append({'id': sid, 'kind': info['kind'][:64], 'status': status, 'fps': info.get('fps'), 'age_s': round(age, 2),
                            'calibration': 'valid' if info.get('calibration_valid') else 'invalid',
                            'calibration_version': info.get('calibration_version'), 'model_version': info.get('model_version')})
        for sid, rep in sorted(self.perception['reported'].items()):
            if sid not in self.perception['sources']:
                sources.append({'id': sid, 'kind': (rep.get('kind') or 'unknown')[:64], 'status': rep.get('status') if rep.get('status') in
                                ('online', 'stale', 'offline', 'error') else 'unknown', 'fps': rep.get('fps'), 'age_s': None,
                                'calibration': 'missing', 'calibration_version': None, 'model_version': None})
        active = self.alerts.active()
        restrictions = []
        for r in self.restrictions.describe():
            r = dict(r)
            r['path'] = self.restrictions_closed_paths.get(r['connection'], ())
            restrictions.append(r)
        return {
            'occupancy': {'mode': self.perception_mode, 'clock': 'sim', 'zones': snap['zones'][:256], 'objects': snap['objects'][:64],
                          'unknown_zones': snap['unknown_zones'], 'sources': sources[:32], 'perception': self.perception_availability()},
            'restrictions': restrictions,
            'alerts': {'open': sum(1 for a in active if a['status'] == 'OPEN'), 'acknowledged': sum(1 for a in active if a['status'] == 'ACKNOWLEDGED'),
                       'critical': sum(1 for a in active if a['severity'] == 'CRITICAL'),
                       'latest': [(a['id'], a['severity'], a['message'][:160]) for a in active[:5]]},
            'storage': {'database': 'offline' if self.db is None or not self.db.available else 'online',
                        'object_store': 'online' if self.media.available else 'offline' if self.media.client is not None else 'unknown',
                        'dropped_writes': self.db.dropped if self.db else 0},
            'mode': 'SCENARIO' if self.ops.session_kind == 'scenario' else 'LIVE',
        }


def _lane_path(lanes, connection):
    """Centre line of a graph connection as ((x, y), ...). ``lanes`` is CampusRouter.lanes(): connection →
    (a, b, width, corridor); dicts or objects with points / a, b are accepted too."""
    lane = lanes.get(connection) if isinstance(lanes, dict) else None
    if lane is None:
        return ()
    if isinstance(lane, (tuple, list)):
        pts = list(lane[:2]) if len(lane) >= 2 else []
    else:
        pts = lane.get('points') if isinstance(lane, dict) else getattr(lane, 'points', None)
        if pts is None:
            a, b = (lane.get('a'), lane.get('b')) if isinstance(lane, dict) else (getattr(lane, 'a', None), getattr(lane, 'b', None))
            pts = [a, b] if a is not None and b is not None else []
    return tuple((round(float(p[0]), 2), round(float(p[1]), 2)) for p in pts[:64])


def _lane_meta(lanes, connection):
    lane = lanes.get(connection) if isinstance(lanes, dict) else None
    if isinstance(lane, (tuple, list)) and len(lane) >= 4:
        return {'width': round(float(lane[2]), 2), 'corridor': lane[3]}
    return {}


def compact_snapshot(state):
    """Replay payload: what the twin shows, compactly (no events list: events are stored separately)."""
    ents = [[e.id, e.type, round(e.x, 3), round(e.y, 3), round(e.yaw, 3), e.state, round(e.speed, 2), round(e.z, 2),
             None if e.battery is None else round(e.battery.percent, 1), e.activity, e.carrying] for e in state.entities]
    missions = []
    for r in state.robots:
        m = r.mission
        if m is None:
            continue
        missions.append({'id': m.id, 'robot_id': m.robot_id, 'destination': m.destination, 'status': m.status, 'detail': m.detail,
                         'waiting_for': m.waiting_for, 'revision': m.route.revision if m.route else None,
                         'route_reason': m.route.reason if m.route else None,
                         'path': [list(p) for p in (m.route.path if m.route else r.path)][:128],
                         'distance_remaining_m': m.distance_remaining_m})
    occ = state.occupancy
    return {'v': 1, 'sim_time': state.simulation.sim_time, 'rtf': state.simulation.real_time_factor, 'entities': ents,
            'obstacles': [[o.id, o.kind, round(o.x, 3), round(o.y, 3), round(o.yaw, 3), o.length, o.width] for o in state.obstacles],
            'missions': missions,
            'zones': [[z.id, z.state, z.reason] for z in occ.zones if z.state != 'FREE'] if occ else [],
            'objects': [[o.id, o.class_name, o.x, o.y, o.sigma_m, o.blocking] for o in occ.objects] if occ else [],
            'restrictions': [[r.id, r.connection, r.source, r.status] for r in state.restrictions],
            'alerts': {'open': state.alerts.open, 'critical': state.alerts.critical} if state.alerts else None}
