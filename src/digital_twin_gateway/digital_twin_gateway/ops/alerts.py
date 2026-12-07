"""Persistent operational alerts (Phase 10): OPEN → ACKNOWLEDGED → RESOLVED.

* Deduplication: one open alert per ``dedup_key`` (type + entity/zone); a repeated occurrence only bumps
  ``occurrences`` and ``last_occurrence_at`` (within ``alert_suppress_s`` it is not even re-announced).
* Rate limiting: at most ``alert_rate_per_min`` new alerts per minute; the excess is counted (metric and the
  next created alert's message), never silently lost.
* Acknowledging records who and when; it does not resolve the condition. Resolution happens when the
  component that raised the alert reports the condition cleared (``resolve``), with the reason.
* Evidence: references to media assets (annotated camera frames) and events.
* Isolation (F12.17): a scenario run's alerts are its own. Their dedup keys carry the run id, the scenario Gateway
  starts with no open alerts, the live Gateway never loads them, and they are resolved when the run ends
  (``close_scenario_alerts``). Before, a run inherited the open alerts of earlier runs (a new occurrence was merged
  into a dead run's alert) and the live console listed scenario alerts after a restart.
"""
from datetime import datetime, timezone
import logging
import threading
import time
from uuid import uuid4
from sqlalchemy import select
from . import schema

log = logging.getLogger('atlas.alerts')
SEVERITIES = ('INFO', 'WARNING', 'CRITICAL')
# type → (severity, Portuguese title)
TYPES = {
    'corridor_blocked': ('WARNING', 'Corredor bloqueado'),
    'persistent_visual_obstacle': ('WARNING', 'Obstáculo persistente detectado pela visão'),
    'mission_blocked': ('CRITICAL', 'Missão bloqueada'),
    'mission_failed': ('WARNING', 'Missão falhou'),
    'excessive_waiting': ('WARNING', 'Espera excessiva'),
    'robot_conflict': ('WARNING', 'Conflito entre robôs'),
    'camera_disconnected': ('WARNING', 'Câmera desconectada'),
    'telemetry_unavailable': ('CRITICAL', 'Telemetria indisponível'),
    'inference_unavailable': ('WARNING', 'Inferência do modelo indisponível'),
    'database_failure': ('CRITICAL', 'Falha do banco operacional'),
    'storage_failure': ('WARNING', 'Falha do armazenamento de mídia'),
    'battery_low': ('WARNING', 'Bateria simulada baixa'),
    'battery_critical': ('CRITICAL', 'Bateria simulada crítica'),
    'localization_uncertain': ('WARNING', 'Localização incerta'),
    'calibration_invalid': ('WARNING', 'Calibração de câmera inválida'),
    'no_alternative_route': ('CRITICAL', 'Sem rota alternativa'),
}


def utcnow():
    return datetime.now(timezone.utc)


class AlertManager:
    def __init__(self, settings, db=None, events=None, metrics=None, session_id=None, wall=time.time, scope=None):
        self.settings, self.db, self.events, self.metrics = settings, db, events, metrics
        self.session_id = session_id
        self.scope = scope                   # scenario run id (isolated run) or None (live operation)
        self.wall = wall
        self.lock = threading.Lock()
        self.open = {}                       # dedup key → alert dict (OPEN or ACKNOWLEDGED)
        self.recent_resolved = []
        self.created_times = []
        self.suppressed = 0
        self.evidence_fetcher = None         # callable(alert dict) → list of evidence refs (background)

    def key(self, type, key):
        base = f'{type}:{key}'
        return (f'run:{self.scope}|{base}' if self.scope else base)[:160]

    def load_open(self):
        """Open live alerts of earlier Gateway runs are kept open (their conditions were never reported cleared).
        A scenario run starts with none; scenario alerts are never loaded into live operation (ended runs' alerts
        are resolved first)."""
        if self.db is None or not self.db.available or self.scope:
            return
        close_scenario_alerts(self.db)
        scenario_sessions = select(schema.TwinSession.id).where(schema.TwinSession.kind == 'scenario')
        with self.db.read() as session:
            rows = session.scalars(select(schema.Alert).where(schema.Alert.status != 'RESOLVED')
                                   .where(schema.Alert.session_id.is_(None) | schema.Alert.session_id.not_in(scenario_sessions))).all()
        with self.lock:
            for a in rows:
                self.open[a.dedup_key] = self._row_dict(a)

    @staticmethod
    def _row_dict(a):
        return {'id': a.id, 'dedup_key': a.dedup_key, 'severity': a.severity, 'type': a.type, 'message': a.message,
                'entity_id': a.entity_id, 'zone_id': a.zone_id, 'session_id': a.session_id, 'source': a.source,
                'confidence': a.confidence, 'evidence': list(a.evidence or []), 'status': a.status, 'occurrences': a.occurrences,
                'created_at': a.created_at, 'last_occurrence_at': a.last_occurrence_at, 'acknowledged_by': a.acknowledged_by,
                'acknowledged_at': a.acknowledged_at, 'resolved_at': a.resolved_at, 'resolution': a.resolution}

    def raise_alert(self, type, key, message, *, entity_id=None, zone_id=None, source='gateway', confidence=None,
                    evidence=None, severity=None):
        sev = severity or TYPES.get(type, ('WARNING',))[0]
        dedup = self.key(type, key)
        now = utcnow()
        with self.lock:
            existing = self.open.get(dedup)
            if existing is not None:
                bump = (now-existing['last_occurrence_at']).total_seconds() >= self.settings.alert_suppress_s
                existing['occurrences'] += 1
                existing['last_occurrence_at'] = now
                if evidence:
                    existing['evidence'] = (existing['evidence']+list(evidence))[-10:]
                alert = dict(existing)
                created = False
            else:
                t = self.wall()
                self.created_times = [x for x in self.created_times if t-x < 60]
                if len(self.created_times) >= self.settings.alert_rate_per_min:
                    self.suppressed += 1
                    return None
                self.created_times.append(t)
                note = f' (+{self.suppressed} alertas suprimidos por limite de taxa)' if self.suppressed else ''
                self.suppressed = 0
                alert = {'id': str(uuid4()), 'dedup_key': dedup, 'severity': sev, 'type': type, 'message': (message+note)[:512],
                         'entity_id': entity_id, 'zone_id': zone_id, 'session_id': self.session_id, 'source': source,
                         'confidence': confidence, 'evidence': list(evidence or []), 'status': 'OPEN', 'occurrences': 1,
                         'created_at': now, 'last_occurrence_at': now, 'acknowledged_by': None, 'acknowledged_at': None,
                         'resolved_at': None, 'resolution': None}
                self.open[dedup] = alert
                alert = dict(alert)
                created, bump = True, False
        self._persist(alert)
        if created:
            if self.metrics:
                self.metrics.alerts_created.labels(type).inc()
            if self.events:
                self.events.emit('alert_created', source='alerting', entity_id=entity_id or zone_id,
                                 payload={k: alert[k] for k in ('id', 'type', 'severity', 'message', 'zone_id')},
                                 confidence=confidence, correlation_id=alert['id'])
            if self.evidence_fetcher is not None:
                threading.Thread(target=self._fetch_evidence, args=(alert,), daemon=True, name='alert-evidence').start()
        self._gauge()
        return alert

    def _fetch_evidence(self, alert):
        try:
            refs = self.evidence_fetcher(alert) or []
        except Exception as error:
            log.warning(f'evidence for alert {alert["id"]} unavailable: {error}')
            refs = [{'kind': 'unavailable', 'reason': str(error)[:120]}]
        if not refs:
            return
        with self.lock:
            current = self.open.get(alert['dedup_key'])
            if current is None or current['id'] != alert['id']:
                return
            current['evidence'] = (current['evidence']+refs)[-10:]
            alert = dict(current)
        self._persist(alert)

    def resolve(self, type, key, resolution):
        dedup = self.key(type, key)
        with self.lock:
            alert = self.open.pop(dedup, None)
            if alert is None:
                return None
            alert.update(status='RESOLVED', resolved_at=utcnow(), resolution=resolution[:256])
            self.recent_resolved = (self.recent_resolved+[alert])[-100:]
        self._persist(alert)
        if self.events:
            self.events.emit('alert_resolved', source='alerting', entity_id=alert['entity_id'] or alert['zone_id'],
                             payload={'id': alert['id'], 'type': type, 'resolution': resolution[:256]}, correlation_id=alert['id'])
        self._gauge()
        return alert

    def acknowledge(self, alert_id, principal, comment=None):
        with self.lock:
            alert = next((a for a in self.open.values() if a['id'] == alert_id), None)
            if alert is None:
                return None
            if alert['status'] == 'OPEN':
                alert.update(status='ACKNOWLEDGED', acknowledged_by=principal.username, acknowledged_at=utcnow())
            alert = dict(alert)
        self._persist(alert)
        if self.db is not None:
            at = utcnow()
            self.db.submit(lambda s: s.add(schema.AlertAcknowledgement(alert_id=alert_id, user_id=principal.id if principal.kind == 'user' else None,
                                                                       username=principal.username, at=at, comment=(comment or None) and comment[:512])))
        if self.events:
            self.events.emit('alert_acknowledged', source='operator', entity_id=alert['entity_id'] or alert['zone_id'],
                             payload={'id': alert_id, 'by': principal.username, 'comment': (comment or '')[:200]}, correlation_id=alert_id)
        self._gauge()
        return alert

    def active(self):
        with self.lock:
            return sorted((dict(a) for a in self.open.values()), key=lambda a: a['created_at'], reverse=True)

    def find(self, alert_id):
        with self.lock:
            for a in list(self.open.values())+self.recent_resolved:
                if a['id'] == alert_id:
                    return dict(a)
        return None

    def _persist(self, alert):
        if self.db is None:
            return
        data = dict(alert)

        def job(session):
            row = session.get(schema.Alert, data['id'])
            if row is None:
                session.add(schema.Alert(**data))
            else:
                for k, v in data.items():
                    setattr(row, k, v)
        self.db.submit(job, 'alert')

    def _gauge(self):
        if self.metrics:
            counts = {s: 0 for s in SEVERITIES}
            with self.lock:
                for a in self.open.values():
                    counts[a['severity']] = counts.get(a['severity'], 0)+1
            for s, n in counts.items():
                self.metrics.alerts_open.labels(s).set(n)


def close_scenario_alerts(db, run_id=None, resolution='execução de cenário encerrada'):
    """Resolve the still-open alerts of scenario runs (one run, or every run when ``run_id`` is None): their isolated
    Gateway is gone, so nobody can report their conditions cleared. Returns how many were resolved."""
    if db is None or not db.available:
        return 0
    sessions = select(schema.TwinSession.id).where(schema.TwinSession.kind == 'scenario')
    if run_id is not None:
        sessions = sessions.where(schema.TwinSession.scenario_run_id == run_id)
    now = utcnow()
    with db.transaction() as session:
        rows = session.scalars(select(schema.Alert).where(schema.Alert.status != 'RESOLVED')
                               .where(schema.Alert.session_id.in_(sessions))).all()
        for a in rows:
            a.status, a.resolved_at, a.resolution = 'RESOLVED', now, resolution
        return len(rows)
