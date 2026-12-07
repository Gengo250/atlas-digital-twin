"""Unified operational event contract (schema ``operational-event.v1``) and the event bus.

Contract (original specification) plus the fields needed for traceability:

    {"event_id", "entity_id", "event_type", "observed_at", "received_at", "source", "confidence",
     "schema_version", "payload", "session_id", "source_id", "source_seq", "sim_time", "clock_domain",
     "model_version", "calibration_version", "correlation_id"}

``observed_at`` is when the fact happened (wall clock, UTC); ``sim_time`` is the simulation time of the
observation when it came from the simulated runtime (``clock_domain`` 'sim'), otherwise null ('wall').
``event_id`` is stable: derived (UUIDv5) from (source_id, source_seq, event_type) when the source numbers its
events, so a retransmission is the same event; the bus ignores ids it has seen (bounded memory) and the
database insert ignores conflicts (idempotent). Events older than the newest one of the same source are
accepted and stored (history is ordered by ``observed_at``) but flagged ``late``; they never modify current
operational state (state is held by the components that emit events, not rebuilt from them).
"""
from collections import OrderedDict, deque
from datetime import datetime, timezone
import logging
import threading
from typing import Annotated, Any, Literal
from uuid import NAMESPACE_URL, uuid4, uuid5
from pydantic import AwareDatetime, BaseModel, ConfigDict, Field

log = logging.getLogger('atlas.events')
SCHEMA_VERSION = '1.0'
EVENT_NAMESPACE = uuid5(NAMESPACE_URL, 'https://atlas.digital-twin/operational-event')

EventType = Literal[
    'object_detected', 'object_tracked', 'object_entered_zone', 'object_exited_zone',
    'zone_occupied', 'zone_blocked', 'zone_temporarily_blocked', 'zone_cleared', 'occupancy_expired', 'zone_stale',
    'restriction_created', 'restriction_removed', 'restriction_expired',
    'mission_created', 'mission_assigned', 'mission_started', 'mission_waiting', 'mission_blocked', 'mission_replanned',
    'mission_completed', 'mission_failed', 'mission_cancelled', 'mission_recovering', 'mission_rejected', 'mission_interrupted',
    'replan_timing',
    'source_disconnected', 'source_restored', 'telemetry_stale', 'telemetry_restored', 'inference_unavailable',
    'inference_restored', 'storage_unavailable', 'storage_restored', 'storage_gap',
    'alert_created', 'alert_acknowledged', 'alert_resolved', 'battery_low', 'battery_critical', 'charging_started',
    'charging_stopped', 'simulation_event', 'scenario_started', 'scenario_finished', 'perception_mode_changed',
    'model_activated', 'session_started', 'session_ended', 'fault_injected', 'fault_cleared']
Source = Literal['computer_vision', 'ros_telemetry', 'simulation', 'operator', 'fleet_coordinator', 'gateway', 'scenario_runner',
                 'storage', 'alerting']


def utcnow():
    return datetime.now(timezone.utc)


class OperationalEvent(BaseModel):
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    event_id: Annotated[str, Field(max_length=64)]
    entity_id: Annotated[str, Field(max_length=128)] | None
    event_type: EventType
    observed_at: AwareDatetime
    received_at: AwareDatetime
    source: Source
    confidence: float | None = Field(default=None, ge=0, le=1)
    schema_version: Literal['1.0'] = SCHEMA_VERSION
    payload: dict[str, Any] = Field(default_factory=dict)
    session_id: Annotated[str, Field(max_length=64)] | None = None
    source_id: Annotated[str, Field(max_length=64)] | None = None
    source_seq: int | None = Field(default=None, ge=0)
    sim_time: float | None = None
    clock_domain: Literal['sim', 'wall'] = 'wall'
    model_version: Annotated[str, Field(max_length=128)] | None = None
    calibration_version: Annotated[str, Field(max_length=32)] | None = None
    correlation_id: Annotated[str, Field(max_length=64)] | None = None


def stable_id(source_id, source_seq, event_type):
    return str(uuid5(EVENT_NAMESPACE, f'{source_id}:{source_seq}:{event_type}'))


class EventBus:
    """Thread-safe emitter: dedupe, late detection, recent history (REST/WS), persistence and listeners."""

    def __init__(self, session_id, persist=None, metrics=None, history=500, seen=20000):
        self.session_id = session_id
        self.persist = persist                  # callable(OperationalEvent) → bool (queued)
        self.metrics = metrics
        self.lock = threading.Lock()
        self.recent = deque(maxlen=history)
        self.seen = OrderedDict()
        self.seen_limit = seen
        self.newest = {}                        # source_id → newest observed_at
        self.listeners = []
        self.counter = 0
        self.duplicates = 0
        self.late = 0

    def emit(self, event_type, *, source, entity_id=None, payload=None, observed_at=None, confidence=None, source_id=None,
             source_seq=None, sim_time=None, model_version=None, calibration_version=None, correlation_id=None, event_id=None):
        now = utcnow()
        observed_at = observed_at or now
        if event_id is None:
            event_id = stable_id(source_id, source_seq, event_type) if source_id is not None and source_seq is not None else str(uuid4())
        payload = dict(payload or {})
        with self.lock:
            if event_id in self.seen:
                self.duplicates += 1
                if self.metrics:
                    self.metrics.events_duplicate.inc()
                return None
            self.seen[event_id] = True
            if len(self.seen) > self.seen_limit:
                self.seen.popitem(last=False)
            key = source_id or source
            newest = self.newest.get(key)
            if newest is not None and observed_at < newest:
                payload['late'] = True
                self.late += 1
                if self.metrics:
                    self.metrics.events_out_of_order.inc()
            else:
                self.newest[key] = observed_at
            try:
                event = OperationalEvent(event_id=event_id, entity_id=entity_id, event_type=event_type, observed_at=observed_at,
                                         received_at=now, source=source, confidence=confidence, payload=payload,
                                         session_id=self.session_id, source_id=source_id, source_seq=source_seq, sim_time=sim_time,
                                         clock_domain='sim' if sim_time is not None else 'wall', model_version=model_version,
                                         calibration_version=calibration_version, correlation_id=correlation_id)
            except ValueError as error:
                log.warning(f'invalid event {event_type} dropped: {error}')
                return None
            self.recent.append(event)
            self.counter += 1
        if self.metrics:
            self.metrics.events.labels(event_type).inc()
        log.info('event', extra={'event_type': event_type, 'event_id': event_id, 'entity_id': entity_id,
                                 'correlation_id': correlation_id, 'source': source})
        if self.persist is not None:
            self.persist(event)
        for listener in list(self.listeners):
            try:
                listener(event)
            except Exception:
                log.exception('event listener failed')
        return event

    def latest(self, limit=100, event_type=None):
        with self.lock:
            items = [e for e in self.recent if event_type is None or e.event_type == event_type]
        return items[-limit:]
