"""Operational graph restrictions with explicit sources (Phase 9).

A restriction closes one campus-graph connection for mission routing. Sources:

    STATIC_MAP           structure in the compiled scene/map: already excluded when the graph artifact is built
                         (nothing is added at runtime; listed for completeness)
    SIMULATION_OBSTACLE  a known obstacle of the lite engine leaves the lane too narrow (Phase 8.2 behaviour)
    VISUAL_OCCUPANCY     a blocking object confirmed by the perception pipeline (occupancy.py) leaves it too narrow
    MANUAL_RESTRICTION   closed by an operator (until reopened or expired)
    TEMPORARY_TRAFFIC    a capacity-1 corridor claimed by another robot (informational: handled by waiting, not closed)

``effective(mode)`` is the set the router uses: ``telemetry`` = SIMULATION_OBSTACLE + MANUAL, ``visual`` = VISUAL +
MANUAL (evaluation mode: graph closures from the cameras only; the engine obstacles still exist physically and
Nav2's sensors and every safety layer still see them), ``combined`` = all closing sources.
Restriction ids are stable per (source, connection), so repeated confirmations update one record.
"""
from dataclasses import dataclass, field
import time

CLOSING = {'telemetry': ('SIMULATION_OBSTACLE', 'MANUAL_RESTRICTION'), 'visual': ('VISUAL_OCCUPANCY', 'MANUAL_RESTRICTION'),
           'combined': ('SIMULATION_OBSTACLE', 'VISUAL_OCCUPANCY', 'MANUAL_RESTRICTION')}
SOURCES = ('STATIC_MAP', 'SIMULATION_OBSTACLE', 'VISUAL_OCCUPANCY', 'MANUAL_RESTRICTION', 'TEMPORARY_TRAFFIC')


@dataclass
class Restriction:
    id: str
    connection: str
    source: str
    reason: str
    confidence: float | None
    created_wall: float
    confirmed_wall: float
    expires_wall: float | None
    blocking: tuple
    zones: tuple = ()
    status: str = 'ACTIVE'
    detail: dict = field(default_factory=dict)

    def public(self):
        return {'id': self.id, 'connection': self.connection, 'source': self.source, 'reason': self.reason,
                'confidence': None if self.confidence is None else round(self.confidence, 3), 'status': self.status,
                'created_wall': self.created_wall, 'confirmed_wall': self.confirmed_wall, 'expires_wall': self.expires_wall,
                'blocking': list(self.blocking)[:8], 'zones': list(self.zones)[:8]}


class RestrictionRegistry:
    def __init__(self, events=None, wall=time.time, persist=None, metrics=None):
        self.events, self.wall, self.persist, self.metrics = events, wall, persist, metrics
        self.active: dict[str, Restriction] = {}
        self.history = []                    # recently ended (bounded)
        self.manual = {}                     # connection → (reason, actor, expires)

    @staticmethod
    def rid(source, connection):
        return f'{source.lower()}:{connection}'

    def update(self, source, closures, meta=None, expiry_s=None):
        """Replace the restrictions of ``source`` with ``closures`` (connection → blocking ids).
        ``meta``: blocking id → dict(reason, confidence, zones, ...). Returns (created, removed) lists."""
        now = self.wall()
        meta = meta or {}
        created, removed = [], []
        wanted = {self.rid(source, c): (c, tuple(sorted(ids))) for c, ids in closures.items()}
        for rid, (conn, ids) in wanted.items():
            info = [meta.get(i, {}) for i in ids]
            conf = max((m.get('confidence') or 0. for m in info), default=None) if info else None
            reason = '; '.join(sorted({m.get('reason', source.lower()) for m in info})) or source.lower()
            zones = tuple(sorted({z for m in info for z in m.get('zones', ())}))
            r = self.active.get(rid)
            if r is None:
                r = Restriction(rid, conn, source, reason[:256], conf, now, now, now+expiry_s if expiry_s else None, ids, zones,
                                detail={'first_wall': min((m.get('first_wall') or now for m in info), default=now),
                                        'confirmed_wall': max((m.get('confirmed_wall') or now for m in info), default=now)})
                self.active[rid] = r
                created.append(r)
                self._event('restriction_created', r)
            else:
                r.confirmed_wall, r.blocking, r.confidence, r.reason, r.zones = now, ids, conf, reason[:256], zones
                if expiry_s:
                    r.expires_wall = now+expiry_s
        for rid in [k for k, r in self.active.items() if r.source == source and k not in wanted]:
            r = self.active.pop(rid)
            r.status = 'CLEARED'
            removed.append(r)
            self._end(r, 'restriction_removed')
        self._gauge()
        return created, removed

    def expire(self):
        now = self.wall()
        for rid in [k for k, r in self.active.items() if r.expires_wall is not None and r.expires_wall <= now]:
            r = self.active.pop(rid)
            r.status = 'EXPIRED'
            self._end(r, 'restriction_expired')
            if r.source == 'MANUAL_RESTRICTION':
                self.manual.pop(r.connection, None)
        self._gauge()

    def close_manual(self, connection, reason, actor, expires_s=None):
        self.manual[connection] = (reason, actor, expires_s)
        closures = {c: {f'manual:{a}'} for c, (_, a, _) in self.manual.items()}
        meta = {f'manual:{a}': {'reason': f'manual: {r}'[:200], 'confidence': 1.} for c, (r, a, _) in self.manual.items()}
        self.update('MANUAL_RESTRICTION', closures, meta)
        if expires_s:
            self.active[self.rid('MANUAL_RESTRICTION', connection)].expires_wall = self.wall()+expires_s

    def open_manual(self, connection):
        if connection not in self.manual:
            return False
        self.manual.pop(connection)
        closures = {c: {f'manual:{a}'} for c, (_, a, _) in self.manual.items()}
        self.update('MANUAL_RESTRICTION', closures, {})
        return True

    def effective(self, mode='combined'):
        sources = CLOSING[mode]
        out = {}
        for r in self.active.values():
            if r.source in sources:
                out.setdefault(r.connection, set()).update(r.blocking)
        return out

    def sources_for(self, connections, mode='combined'):
        sources = CLOSING[mode]
        return sorted({r.source for r in self.active.values() if r.connection in connections and r.source in sources})

    def restriction_ids(self, connections, mode='combined'):
        sources = CLOSING[mode]
        return sorted(r.id for r in self.active.values() if r.connection in connections and r.source in sources)

    def by_connection(self, connection):
        return [r for r in self.active.values() if r.connection == connection]

    def describe(self, limit=128):
        return [r.public() for r in sorted(self.active.values(), key=lambda r: r.created_wall)][:limit]

    def _end(self, r, kind):
        self.history.append(r)
        del self.history[:-200]
        self._event(kind, r)

    def _event(self, kind, r):
        if self.persist:
            self.persist(kind, r)
        if self.events is not None and r.source != 'TEMPORARY_TRAFFIC':
            self.events.emit(kind, source='computer_vision' if r.source == 'VISUAL_OCCUPANCY' else
                             'operator' if r.source == 'MANUAL_RESTRICTION' else 'simulation', entity_id=r.connection,
                             payload=r.public(), confidence=r.confidence, correlation_id=r.id[:64])

    def _gauge(self):
        if self.metrics:
            counts = {s: 0 for s in SOURCES}
            for r in self.active.values():
                counts[r.source] = counts.get(r.source, 0)+1
            for s, n in counts.items():
                self.metrics.restrictions.labels(s).set(n)
