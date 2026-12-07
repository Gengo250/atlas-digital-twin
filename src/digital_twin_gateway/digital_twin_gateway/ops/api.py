"""Operational REST API (Phases 9–12): authentication, users, audit, alerts, history and export, replay,
configuration, perception ingestion, restrictions, media, scenarios, dashboard, model registry, metrics and
readiness. Every route declares its permission (ops/auth.py); history and replay are read-only views of the
operational database and never touch live state.
"""
import csv
from datetime import datetime, timedelta, timezone
import io
import json
import logging
import math

from typing import Annotated, Any, Literal
import urllib.error
import urllib.request
from urllib.parse import quote
from fastapi import APIRouter, Body, Depends, HTTPException, Query, Request, Response
from fastapi.responses import JSONResponse, StreamingResponse
from pydantic import BaseModel, ConfigDict, Field
from sqlalchemy import func, select
from . import schema
from .auth import Principal, client_ip, current, require
from .configstore import ConfigError, ConfigStore
from .media import MediaError

log = logging.getLogger('atlas.ops.api')
router = APIRouter(prefix='/api/v1')
MAX_PAGE = 1000
MAX_EXPORT = 100_000
RANK = {'VIEWER': 0, 'OPERATOR': 1, 'SERVICE': 1, 'ADMIN': 2}


# ---------------------------------------------------------------------------------------------- helpers
def ops(request):
    runtime = getattr(request.app.state, 'ops', None)
    if runtime is None:
        raise HTTPException(503, 'Camada operacional indisponível')
    return runtime


def database(request):
    runtime = ops(request)
    if runtime.db is None:
        raise HTTPException(503, 'Banco operacional não configurado (TWIN_DATABASE_URL)')
    if not runtime.db.available and not runtime.db.check():
        raise HTTPException(503, f'Banco operacional indisponível: {runtime.db.last_error}')
    return runtime.db


def audit(request, principal, action, target_type, target_id, result='success', detail=None):
    ops(request).audit.record(principal.id, principal.username, action, target_type, target_id, result, detail, ip=client_ip(request))


def parse_time(value, name):
    if value is None or value == '':
        return None
    try:
        t = datetime.fromisoformat(value.replace('Z', '+00:00'))
    except ValueError as error:
        raise HTTPException(422, f'{name}: expected ISO-8601 time') from error
    return t if t.tzinfo else t.replace(tzinfo=timezone.utc)


def window(q, column, start, end):
    s, e = parse_time(start, 'from'), parse_time(end, 'to')
    if s and e and e < s:
        raise HTTPException(422, '"to" precedes "from"')
    if s:
        q = q.where(column >= s)
    if e:
        q = q.where(column <= e)
    return q


def iso(v):
    return v.isoformat() if isinstance(v, datetime) else v


def rows_out(rows, columns, fmt, name):
    """JSON list or streamed CSV (JSON-valued columns serialized)."""
    if fmt == 'csv':
        def generate():
            buffer = io.StringIO()
            writer = csv.writer(buffer)
            writer.writerow(columns)
            for r in rows:
                writer.writerow([json.dumps(r[c], default=str, ensure_ascii=False) if isinstance(r[c], (dict, list)) else iso(r[c])
                                 for c in columns])
                if buffer.tell() > 65536:
                    yield buffer.getvalue()
                    buffer.seek(0)
                    buffer.truncate()
            yield buffer.getvalue()
        return StreamingResponse(generate(), media_type='text/csv; charset=utf-8',
                                 headers={'Content-Disposition': f'attachment; filename="{name}.csv"'})
    return rows


def as_dict(row, columns):
    return {c: getattr(row, c) for c in columns}


def paged(limit, offset, fmt):
    cap = MAX_EXPORT if fmt == 'csv' else MAX_PAGE
    return max(1, min(limit, cap)), max(0, offset)


Fmt = Literal['json', 'csv']


# ---------------------------------------------------------------------------------------------- auth
class LoginBody(BaseModel):
    model_config = ConfigDict(extra='forbid')
    username: Annotated[str, Field(min_length=1, max_length=64)]
    password: Annotated[str, Field(min_length=1, max_length=256)]


class PasswordBody(BaseModel):
    model_config = ConfigDict(extra='forbid')
    current_password: Annotated[str, Field(max_length=256)]
    new_password: Annotated[str, Field(min_length=10, max_length=256)]


def set_cookie(response, request, token):
    s = ops(request).ops
    response.set_cookie(s.cookie_name, token, max_age=s.session_ttl_s, httponly=True, secure=s.cookie_secure, samesite='lax', path='/')


@router.post('/auth/login')
def login(body: LoginBody, request: Request, response: Response):
    runtime = ops(request)
    if runtime.auth.disabled:
        return {'user': runtime.auth.principal({}, {}).public(), 'auth_mode': 'disabled'}
    if not runtime.auth.origin_ok(request):
        raise HTTPException(403, 'Origem não permitida')
    token, principal = runtime.auth.login(body.username, body.password, client_ip(request), request.headers.get('user-agent'))
    set_cookie(response, request, token)
    return {'user': principal.public(), 'auth_mode': 'required', 'expires_in_s': runtime.ops.session_ttl_s}


@router.post('/auth/logout')
def logout(request: Request, response: Response, principal: Principal = Depends(current)):
    runtime = ops(request)
    runtime.auth.logout(request.cookies.get(runtime.ops.cookie_name))
    response.delete_cookie(runtime.ops.cookie_name, path='/')
    audit(request, principal, 'logout', 'user', principal.username)
    return {'ok': True}


@router.get('/auth/me')
def me(request: Request, principal: Principal = Depends(current)):
    return {'user': principal.public(), 'auth_mode': ops(request).ops.auth_mode}


@router.post('/auth/password')
def change_password(body: PasswordBody, request: Request, principal: Principal = Depends(current)):
    from .auth import verify_password
    if principal.kind != 'user':
        raise HTTPException(400, 'Apenas usuários alteram senha')
    runtime = ops(request)
    with database(request).transaction() as session:
        user = session.get(schema.User, principal.id)
        if user is None or not verify_password(user.password_hash, body.current_password):
            audit(request, principal, 'password_change', 'user', principal.username, 'failure', {'reason': 'wrong_current'})
            raise HTTPException(403, 'Senha atual incorreta')
        try:
            runtime.auth.set_password(session, user, body.new_password)
        except ValueError as error:
            raise HTTPException(422, str(error)) from error
        runtime.auth.invalidate_user(session, user.id, keep_session=principal.session_id)
    audit(request, principal, 'password_change', 'user', principal.username)
    return {'ok': True}


# ---------------------------------------------------------------------------------------------- users and audit
class UserCreate(BaseModel):
    model_config = ConfigDict(extra='forbid')
    username: Annotated[str, Field(min_length=1, max_length=64)]
    password: Annotated[str, Field(min_length=10, max_length=256)]
    roles: list[Literal['ADMIN', 'OPERATOR', 'VIEWER']] = Field(min_length=1, max_length=3)
    display_name: Annotated[str, Field(max_length=128)] | None = None
    must_change_password: bool = True


class UserUpdate(BaseModel):
    model_config = ConfigDict(extra='forbid')
    roles: list[Literal['ADMIN', 'OPERATOR', 'VIEWER']] | None = Field(default=None, min_length=1, max_length=3)
    active: bool | None = None
    display_name: Annotated[str, Field(max_length=128)] | None = None
    reset_password: Annotated[str, Field(min_length=10, max_length=256)] | None = None


def user_out(session, auth, u):
    return {'id': u.id, 'username': u.username, 'display_name': u.display_name, 'active': u.active, 'roles': auth.user_roles(session, u.id),
            'must_change_password': u.must_change_password, 'created_at': u.created_at, 'updated_at': u.updated_at}


@router.get('/admin/users')
def list_users(request: Request, principal: Principal = Depends(require('users.manage'))):
    auth = ops(request).auth
    with database(request).read() as session:
        return [user_out(session, auth, u) for u in session.scalars(select(schema.User).order_by(schema.User.username))]


@router.post('/admin/users', status_code=201)
def create_user(body: UserCreate, request: Request, principal: Principal = Depends(require('users.manage'))):
    auth = ops(request).auth
    try:
        with database(request).transaction() as session:
            u = auth.create_user(session, body.username, body.password, body.roles, body.display_name, body.must_change_password)
            out = user_out(session, auth, u)
    except ValueError as error:
        audit(request, principal, 'user_create', 'user', body.username, 'failure', {'reason': str(error)[:120]})
        raise HTTPException(409 if 'exists' in str(error) else 422, str(error)) from error
    audit(request, principal, 'user_create', 'user', body.username, detail={'roles': body.roles})
    return out


def _admins_left(session, excluding):
    q = select(func.count()).select_from(schema.UserRole).join(schema.User, schema.User.id == schema.UserRole.user_id) \
        .where(schema.UserRole.role_id == 'ADMIN', schema.User.active.is_(True), schema.User.id != excluding)
    return session.scalar(q)


@router.patch('/admin/users/{user_id}')
def update_user(user_id: str, body: UserUpdate, request: Request, principal: Principal = Depends(require('users.manage'))):
    auth = ops(request).auth
    changes = body.model_dump(exclude_none=True)
    with database(request).transaction() as session:
        u = session.get(schema.User, user_id)
        if u is None:
            raise HTTPException(404, 'Usuário não encontrado')
        removing_admin = ('roles' in changes and 'ADMIN' not in changes['roles']) or changes.get('active') is False
        if removing_admin and 'ADMIN' in auth.user_roles(session, u.id) and _admins_left(session, u.id) == 0:
            raise HTTPException(409, 'Não é possível remover o último administrador ativo')
        if 'roles' in changes:
            auth.set_roles(session, u.id, changes['roles'])
        if 'active' in changes:
            auth.set_active(session, u, changes['active'])
        if 'display_name' in changes:
            u.display_name = changes['display_name']
        if 'reset_password' in changes:
            try:
                auth.set_password(session, u, changes['reset_password'], must_change=True)
            except ValueError as error:
                raise HTTPException(422, str(error)) from error
        u.updated_at = datetime.now(timezone.utc)
        out = user_out(session, auth, u)
    detail = {k: v for k, v in changes.items() if k != 'reset_password'}
    if 'reset_password' in changes:
        detail['password_reset'] = True
    audit(request, principal, 'user_update', 'user', out['username'], detail=detail)
    return out


@router.get('/admin/audit')
def audit_log(request: Request, principal: Principal = Depends(require('audit.read')), action: str | None = None, actor: str | None = None,
              start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to'), limit: int = 200, offset: int = 0,
              format: Fmt = 'json'):
    limit, offset = paged(limit, offset, format)
    q = window(select(schema.AuditLog), schema.AuditLog.at, start, end)
    if action:
        q = q.where(schema.AuditLog.action == action)
    if actor:
        q = q.where(schema.AuditLog.actor_name == actor)
    cols = ['id', 'at', 'actor_name', 'action', 'target_type', 'target_id', 'result', 'detail', 'ip']
    with database(request).read() as session:
        rows = [as_dict(r, cols) for r in session.scalars(q.order_by(schema.AuditLog.at.desc()).limit(limit).offset(offset))]
    return rows_out(rows, cols, format, 'audit')


# ---------------------------------------------------------------------------------------------- alerts
class AckBody(BaseModel):
    model_config = ConfigDict(extra='forbid')
    comment: Annotated[str, Field(max_length=512)] | None = None


ALERT_COLS = ['id', 'severity', 'type', 'message', 'entity_id', 'zone_id', 'session_id', 'source', 'confidence', 'evidence', 'status',
              'occurrences', 'created_at', 'last_occurrence_at', 'acknowledged_by', 'acknowledged_at', 'resolved_at', 'resolution']


@router.get('/alerts/active')
def active_alerts(request: Request, principal: Principal = Depends(require('alerts.read'))):
    return [{k: a[k] for k in ALERT_COLS} for a in ops(request).alerts.active()]


@router.get('/alerts')
def list_alerts(request: Request, principal: Principal = Depends(require('alerts.read')), status: str | None = None,
                severity: str | None = None, type: str | None = None, entity_id: str | None = None, zone_id: str | None = None,
                start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to'), limit: int = 200, offset: int = 0,
                format: Fmt = 'json'):
    limit, offset = paged(limit, offset, format)
    q = window(select(schema.Alert), schema.Alert.created_at, start, end)
    for col, value in ((schema.Alert.status, status), (schema.Alert.severity, severity), (schema.Alert.type, type),
                       (schema.Alert.entity_id, entity_id), (schema.Alert.zone_id, zone_id)):
        if value:
            q = q.where(col == value)
    with database(request).read() as session:
        total = session.scalar(select(func.count()).select_from(q.subquery()))
        rows = [as_dict(r, ALERT_COLS) for r in session.scalars(q.order_by(schema.Alert.created_at.desc()).limit(limit).offset(offset))]
    if format == 'csv':
        return rows_out(rows, ALERT_COLS, format, 'alerts')
    return {'total': total, 'items': rows, 'limit': limit, 'offset': offset}


@router.get('/alerts/{alert_id}')
def get_alert(alert_id: str, request: Request, principal: Principal = Depends(require('alerts.read'))):
    found = ops(request).alerts.find(alert_id)
    acks = []
    if ops(request).db is not None and ops(request).db.available:
        with ops(request).db.read() as session:
            row = session.get(schema.Alert, alert_id)
            if found is None and row is not None:
                found = as_dict(row, ALERT_COLS)
            acks = [{'username': a.username, 'at': a.at, 'comment': a.comment} for a in
                    session.scalars(select(schema.AlertAcknowledgement).where(schema.AlertAcknowledgement.alert_id == alert_id))]
    if found is None:
        raise HTTPException(404, 'Alerta não encontrado')
    return {**{k: found.get(k) for k in ALERT_COLS}, 'acknowledgements': acks}


@router.post('/alerts/{alert_id}/ack')
def acknowledge(alert_id: str, request: Request, body: AckBody = Body(default_factory=AckBody),
                principal: Principal = Depends(require('alert.ack'))):
    alert = ops(request).alerts.acknowledge(alert_id, principal, body.comment)
    if alert is None:
        raise HTTPException(404, 'Alerta não encontrado ou já resolvido')
    audit(request, principal, 'alert_ack', 'alert', alert_id, detail={'type': alert['type']})
    return {k: alert[k] for k in ALERT_COLS}


# ---------------------------------------------------------------------------------------------- history
EVENT_COLS = ['event_id', 'event_type', 'entity_id', 'observed_at', 'received_at', 'sim_time', 'clock_domain', 'source', 'source_id',
              'confidence', 'correlation_id', 'model_version', 'calibration_version', 'session_id', 'payload']
MISSION_COLS = ['id', 'session_id', 'robot_id', 'destination', 'strategy', 'status', 'detail', 'created_at', 'started_at', 'ended_at',
                'sim_created', 'sim_ended', 'planned_distance_m', 'travelled_m', 'duration_s', 'waiting_s', 'waiting_by_reason', 'replans',
                'recoveries', 'route_revisions', 'yields', 'energy_wh', 'interrupted', 'scenario_run_id']


@router.get('/history/sessions')
def sessions(request: Request, principal: Principal = Depends(require('history.read')), kind: str | None = None, limit: int = 100,
             offset: int = 0):
    limit, offset = paged(limit, offset, 'json')
    q = select(schema.TwinSession)
    if kind:
        q = q.where(schema.TwinSession.kind == kind)
    with database(request).read() as session:
        out = []
        for s in session.scalars(q.order_by(schema.TwinSession.started_at.desc()).limit(limit).offset(offset)):
            snaps = session.execute(select(func.count(), func.min(schema.WorldSnapshot.at), func.max(schema.WorldSnapshot.at))
                                    .where(schema.WorldSnapshot.session_id == s.id)).one()
            out.append({'id': s.id, 'kind': s.kind, 'started_at': s.started_at, 'ended_at': s.ended_at, 'ended_reason': s.ended_reason,
                        'scenario_run_id': s.scenario_run_id, 'snapshots': snaps[0], 'first_snapshot': snaps[1], 'last_snapshot': snaps[2],
                        'live': s.id == ops(request).session_id})
    return out


@router.get('/history/events')
def events(request: Request, principal: Principal = Depends(require('history.read')), type: list[str] | None = Query(None),
           entity_id: str | None = None, source: str | None = None, session_id: str | None = None, correlation_id: str | None = None,
           start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to'), limit: int = 200, offset: int = 0,
           order: Literal['asc', 'desc'] = 'desc', format: Fmt = 'json'):
    limit, offset = paged(limit, offset, format)
    E = schema.OperationalEvent
    q = window(select(E), E.observed_at, start, end)
    if type:
        q = q.where(E.event_type.in_(type[:32]))
    for col, value in ((E.entity_id, entity_id), (E.source, source), (E.session_id, session_id), (E.correlation_id, correlation_id)):
        if value:
            q = q.where(col == value)
    ordering = (E.observed_at.asc(), E.event_id) if order == 'asc' else (E.observed_at.desc(), E.event_id)
    with database(request).read() as session:
        total = None if format == 'csv' else session.scalar(select(func.count()).select_from(q.subquery()))
        rows = [as_dict(r, EVENT_COLS) for r in session.scalars(q.order_by(*ordering).limit(limit).offset(offset))]
    if format == 'csv':
        return rows_out(rows, EVENT_COLS, format, 'events')
    return {'total': total, 'items': rows, 'limit': limit, 'offset': offset}


@router.get('/events/recent')
def recent_events(request: Request, principal: Principal = Depends(require('view')), limit: int = 100, type: str | None = None):
    return [e.model_dump() for e in ops(request).events.latest(max(1, min(limit, 500)), type)]


@router.get('/history/missions')
def missions(request: Request, principal: Principal = Depends(require('history.read')), robot_id: str | None = None,
             status: str | None = None, session_id: str | None = None, scenario_run_id: str | None = None,
             start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to'), limit: int = 200, offset: int = 0,
             format: Fmt = 'json'):
    limit, offset = paged(limit, offset, format)
    M = schema.MissionRecord
    q = window(select(M), M.created_at, start, end)
    for col, value in ((M.robot_id, robot_id), (M.status, status), (M.session_id, session_id), (M.scenario_run_id, scenario_run_id)):
        if value:
            q = q.where(col == value)
    with database(request).read() as session:
        total = None if format == 'csv' else session.scalar(select(func.count()).select_from(q.subquery()))
        rows = [as_dict(r, MISSION_COLS) for r in session.scalars(q.order_by(M.created_at.desc()).limit(limit).offset(offset))]
    if format == 'csv':
        return rows_out(rows, MISSION_COLS, format, 'missions')
    return {'total': total, 'items': rows, 'limit': limit, 'offset': offset}


@router.get('/history/missions/{mission_id}')
def mission_detail(mission_id: str, request: Request, principal: Principal = Depends(require('history.read'))):
    with database(request).read() as session:
        m = session.get(schema.MissionRecord, mission_id)
        if m is None:
            raise HTTPException(404, 'Missão não encontrada')
        statuses = [{'status': h.status, 'detail': h.detail, 'waiting_for': h.waiting_for, 'waiting_on': h.waiting_on, 'at': h.at,
                     'sim_time': h.sim_time} for h in session.scalars(select(schema.MissionStatusHistory)
                                                                       .where(schema.MissionStatusHistory.mission_id == mission_id)
                                                                       .order_by(schema.MissionStatusHistory.id))]
        revisions = [{'revision': r.revision, 'reason': r.reason, 'algorithm': r.algorithm, 'distance_m': r.distance_m,
                      'planning_ms': r.planning_ms, 'corridors': r.corridors, 'closed_connections': r.closed_connections,
                      'blocking': r.blocking, 'restriction_sources': r.restriction_sources, 'path': r.path, 'at': r.at, 'sim_time': r.sim_time}
                     for r in session.scalars(select(schema.MissionRouteRevision).where(schema.MissionRouteRevision.mission_id == mission_id)
                                              .order_by(schema.MissionRouteRevision.revision))]
        timing = [e.payload for e in session.scalars(select(schema.OperationalEvent).where(
            schema.OperationalEvent.correlation_id == mission_id, schema.OperationalEvent.event_type == 'replan_timing')
            .order_by(schema.OperationalEvent.observed_at))]
    return {**as_dict(m, MISSION_COLS), 'status_history': statuses, 'route_revisions': revisions, 'replan_timing': timing}


@router.get('/history/trajectories')
def trajectories(request: Request, entity_id: str, principal: Principal = Depends(require('history.read')), session_id: str | None = None,
                 start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to'), max_points: int = 5000,
                 format: Fmt = 'json'):
    """Entity poses from the replay snapshots (2 Hz by default), decimated to ``max_points``."""
    S = schema.WorldSnapshot
    sid = session_id or ops(request).session_id
    q = window(select(S.at, S.sim_time, S.payload).where(S.session_id == sid), S.at, start, end).order_by(S.at).limit(50_000)
    points = []
    with database(request).read() as session:
        for at, sim_time, payload in session.execute(q):
            for e in payload.get('entities', ()):
                if e[0] == entity_id:
                    points.append({'at': at, 'sim_time': sim_time, 'x': e[2], 'y': e[3], 'yaw': e[4], 'state': e[5], 'speed': e[6],
                                   'battery': e[8] if len(e) > 8 else None})
                    break
    stride = max(1, math.ceil(len(points)/max(10, min(max_points, 50_000))))
    points = points[::stride]
    cols = ['at', 'sim_time', 'x', 'y', 'yaw', 'state', 'speed', 'battery']
    if format == 'csv':
        return rows_out(points, cols, format, f'trajectory_{entity_id}')
    return {'entity_id': entity_id, 'session_id': sid, 'stride': stride, 'points': points}


@router.get('/history/occupancy')
def occupancy_history(request: Request, principal: Principal = Depends(require('history.read')), zone_id: str | None = None,
                      state: str | None = None, session_id: str | None = None, start: str | None = Query(None, alias='from'),
                      end: str | None = Query(None, alias='to'), limit: int = 500, offset: int = 0, format: Fmt = 'json'):
    limit, offset = paged(limit, offset, format)
    Z = schema.ZoneOccupancyHistory
    q = window(select(Z), Z.at, start, end)
    for col, value in ((Z.zone_id, zone_id), (Z.state, state), (Z.session_id, session_id)):
        if value:
            q = q.where(col == value)
    cols = ['zone_id', 'state', 'previous_state', 'at', 'sim_time', 'confidence', 'objects', 'sources', 'reason', 'session_id']
    with database(request).read() as session:
        rows = [as_dict(r, cols) for r in session.scalars(q.order_by(Z.at.desc()).limit(limit).offset(offset))]
    return rows_out(rows, cols, format, 'occupancy')


@router.get('/history/observations')
def observations(request: Request, principal: Principal = Depends(require('history.read')), source_id: str | None = None,
                 class_name: str | None = None, session_id: str | None = None, start: str | None = Query(None, alias='from'),
                 end: str | None = Query(None, alias='to'), limit: int = 500, offset: int = 0, format: Fmt = 'json'):
    limit, offset = paged(limit, offset, format)
    P = schema.PerceptionObservation
    q = window(select(P), P.at, start, end)
    for col, value in ((P.source_id, source_id), (P.class_name, class_name), (P.session_id, session_id)):
        if value:
            q = q.where(col == value)
    cols = ['source_id', 'track_id', 'object_id', 'class_name', 'confidence', 'x', 'y', 'sigma_m', 'at', 'sim_time', 'frame_seq',
            'model_version', 'calibration_version']
    with database(request).read() as session:
        rows = [as_dict(r, cols) for r in session.scalars(q.order_by(P.at.desc()).limit(limit).offset(offset))]
    return rows_out(rows, cols, format, 'observations')


@router.get('/history/restrictions')
def restrictions_history(request: Request, principal: Principal = Depends(require('history.read')), source: str | None = None,
                         connection: str | None = None, session_id: str | None = None, start: str | None = Query(None, alias='from'),
                         end: str | None = Query(None, alias='to'), limit: int = 500, offset: int = 0, format: Fmt = 'json'):
    limit, offset = paged(limit, offset, format)
    R = schema.Restriction
    q = window(select(R), R.created_at, start, end)
    for col, value in ((R.source, source), (R.connection, connection), (R.session_id, session_id)):
        if value:
            q = q.where(col == value)
    cols = ['id', 'connection', 'source', 'reason', 'confidence', 'status', 'created_at', 'confirmed_at', 'expires_at', 'ended_at',
            'blocking', 'zones', 'session_id']
    with database(request).read() as session:
        rows = [as_dict(r, cols) for r in session.scalars(q.order_by(R.created_at.desc()).limit(limit).offset(offset))]
    return rows_out(rows, cols, format, 'restrictions')


# ---------------------------------------------------------------------------------------------- replay
@router.get('/replay/{session_id}/range')
def replay_range(session_id: str, request: Request, principal: Principal = Depends(require('replay.read'))):
    S = schema.WorldSnapshot
    with database(request).read() as session:
        n, first, last, s0, s1 = session.execute(select(func.count(), func.min(S.at), func.max(S.at), func.min(S.sim_time), func.max(S.sim_time))
                                                 .where(S.session_id == session_id)).one()
    if not n:
        raise HTTPException(404, 'Sessão sem registros de replay')
    return {'session_id': session_id, 'snapshots': n, 'from': first, 'to': last, 'sim_from': s0, 'sim_to': s1,
            'live': session_id == ops(request).session_id}


@router.get('/replay/{session_id}/frames')
def replay_frames(session_id: str, request: Request, principal: Principal = Depends(require('replay.read')),
                  start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to'), limit: int = 240):
    """Snapshots of a window, in order (the client plays them on its own clock: replay never feeds live state)."""
    S = schema.WorldSnapshot
    q = window(select(S.seq, S.at, S.sim_time, S.payload).where(S.session_id == session_id), S.at, start, end)
    with database(request).read() as session:
        rows = session.execute(q.order_by(S.at).limit(max(1, min(limit, 1200)))).all()
    return {'session_id': session_id, 'mode': 'REPLAY', 'frames': [{'seq': r.seq, 'at': r.at, 'sim_time': r.sim_time, 'state': r.payload} for r in rows]}


@router.get('/replay/{session_id}/events')
def replay_events(session_id: str, request: Request, principal: Principal = Depends(require('replay.read')),
                  start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to'), limit: int = 500):
    E = schema.OperationalEvent
    q = window(select(E).where(E.session_id == session_id), E.observed_at, start, end)
    with database(request).read() as session:
        return [as_dict(r, EVENT_COLS) for r in session.scalars(q.order_by(E.observed_at).limit(max(1, min(limit, 2000))))]


# ---------------------------------------------------------------------------------------------- configuration
class EntityPatch(BaseModel):
    model_config = ConfigDict(extra='forbid')
    version: int
    changes: dict[str, Any]


class SourceCreate(BaseModel):
    model_config = ConfigDict(extra='forbid')
    id: Annotated[str, Field(max_length=64)]
    kind: Literal['file', 'usb', 'rtsp', 'http']
    label: Annotated[str, Field(max_length=128)] | None = None
    entity_id: Annotated[str, Field(max_length=64)] | None = None
    zone_ids: list[str] = Field(default_factory=list, max_length=64)
    config: dict[str, Any] = Field(default_factory=dict)
    active: bool = True


def config_store(request):
    return ConfigStore(database(request))


def config_call(fn, *args):
    try:
        return fn(*args)
    except ConfigError as error:
        raise HTTPException(error.status, str(error)) from error


@router.get('/config/entities')
def entities(request: Request, kind: str | None = None, principal: Principal = Depends(require('view'))):
    return config_store(request).entities(kind)


@router.patch('/config/entities/{entity_id}')
def patch_entity(entity_id: str, body: EntityPatch, request: Request, principal: Principal = Depends(require('config.write'))):
    out = config_call(config_store(request).update_entity, entity_id, body.changes, body.version, principal.username)
    audit(request, principal, 'entity_update', 'entity', entity_id, detail={'fields': sorted(body.changes), 'version': out['version']})
    return out


@router.get('/config/history/{target_id}')
def config_history(target_id: str, request: Request, principal: Principal = Depends(require('view'))):
    return config_store(request).history(target_id)


@router.get('/config/sources')
def sources(request: Request, principal: Principal = Depends(require('cameras.read'))):
    return config_store(request).sources()


@router.post('/config/sources', status_code=201)
def create_source(body: SourceCreate, request: Request, principal: Principal = Depends(require('perception.config'))):
    out = config_call(config_store(request).create_source, body.model_dump(), principal.username)
    audit(request, principal, 'source_create', 'source', body.id, detail={'kind': body.kind})
    return out


@router.patch('/config/sources/{source_id}')
def patch_source(source_id: str, body: EntityPatch, request: Request, principal: Principal = Depends(require('perception.config'))):
    out = config_call(config_store(request).update_source, source_id, body.changes, body.version, principal.username)
    audit(request, principal, 'source_update', 'source', source_id, detail={'fields': sorted(body.changes)})
    return out


class SourceSettingsBody(BaseModel):
    model_config = ConfigDict(extra='forbid')
    version: int
    settings: dict[str, Any]


@router.put('/config/sources/{source_id}/settings')
def put_source_settings(source_id: str, body: SourceSettingsBody, request: Request, principal: Principal = Depends(require('perception.config'))):
    """Perception settings of a camera (Phase 15): inference on/off, target rate, occupancy contribution, preview
    quality/rate, inference image size, confidence threshold. Stored (versioned, audited) and pushed to the perception
    service, which also re-reads the catalogue every few seconds (a missed push is applied there; settings survive
    restarts of both services). ``perception.applied`` says whether the running service took them now."""
    out = config_call(config_store(request).update_source_settings, source_id, body.settings, body.version, principal.username)
    audit(request, principal, 'source_settings', 'source', source_id, detail={'settings': body.settings, 'version': out['version']})
    applied, error, state = False, None, None
    try:
        state = perception_call(request, 'POST', f'/api/v1/perception/sources/{quote(source_id, safe=":")}/settings',
                                {'settings': out['settings'], 'version': out['version'], 'active': out['active']}, timeout=3)
        applied = True
    except HTTPException as exc:
        error = str(exc.detail)[:300]
    return {**out, 'perception': {'applied': applied, 'error': error, 'source': state}}


@router.get('/config/sources/{source_id}/calibrations')
def calibrations(source_id: str, request: Request, principal: Principal = Depends(require('cameras.read'))):
    return config_store(request).calibrations(source_id)


@router.post('/config/sources/{source_id}/calibrations', status_code=201)
def add_calibration(source_id: str, request: Request, calibration: dict[str, Any] = Body(...), activate: bool = False,
                    principal: Principal = Depends(require('perception.config'))):
    out = config_call(config_store(request).add_calibration, source_id, calibration, principal.username, activate)
    audit(request, principal, 'calibration_add', 'source', source_id, detail={'version': out['version'], 'activated': activate})
    return out


@router.get('/internal/sources/{source_id}')
def internal_source(source_id: str, request: Request, principal: Principal = Depends(require('perception.ingest'))):
    """Full source configuration (credentials included) for the perception service only."""
    out = config_store(request).source_secret_config(source_id)
    if out is None:
        raise HTTPException(404, 'source not found')
    return out


# ---------------------------------------------------------------------------------------------- perception
class ObservationIn(BaseModel):
    model_config = ConfigDict(extra='ignore', allow_inf_nan=False)
    track_id: Annotated[str, Field(max_length=128)]
    class_name: Literal['person', 'forklift', 'pallet', 'box', 'amr', 'cone']
    confidence: float = Field(ge=0, le=1)
    x: float = Field(ge=-1000, le=1000)
    y: float = Field(ge=-1000, le=1000)
    sigma_m: float = Field(gt=0, le=50)
    distance_m: float | None = None
    velocity: tuple[float, float] | None = None
    hits: int | None = None


class ObservationBatch(BaseModel):
    model_config = ConfigDict(extra='ignore', allow_inf_nan=False)
    source_id: Annotated[str, Field(max_length=64)]
    source_type: Annotated[str, Field(max_length=32)] = 'unknown'
    session: Annotated[str, Field(max_length=64)] | None = None
    frame_seq: int | None = Field(default=None, ge=0)
    sim_time: float | None = None
    captured_wall: float | None = None
    fps: float | None = None
    calibration_valid: bool = True
    calibration_version: Annotated[str, Field(max_length=32)] | None = None
    model_version: Annotated[str, Field(max_length=128)] | None = None
    camera_position: tuple[float, float, float] | None = None
    coverage: dict[str, float] = Field(default_factory=dict, max_length=512)
    observations: list[ObservationIn] = Field(default_factory=list, max_length=256)
    rejected: dict[str, int] = Field(default_factory=dict, max_length=16)


@router.post('/perception/observations')
def ingest(batch: ObservationBatch, request: Request, principal: Principal = Depends(require('perception.ingest'))):
    data = batch.model_dump()
    data['observations'] = [o for o in data['observations']]
    runtime = ops(request)
    faults = getattr(runtime.world, 'link_faults', None)
    if faults is not None and (faults.active('perception') or faults.queued.get('perception')):
        # degraded link under test: the batch is delayed or lost like a network would (the result is not known yet)
        outcome = faults.submit('perception', lambda _received, value: runtime.ingest(value), data)
        return {'accepted': outcome != 'dropped', 'observations_accepted': 0, 'link': outcome}
    accepted = runtime.ingest(data)
    return {'accepted': accepted is not None, 'observations_accepted': accepted or 0}


@router.post('/perception/status')
def perception_status(request: Request, report: dict[str, Any] = Body(...), principal: Principal = Depends(require('perception.ingest'))):
    if len(json.dumps(report, default=str)) > 65536:
        raise HTTPException(413, 'status report too large')
    ops(request).source_report(report)
    return {'ok': True, 'mode': ops(request).perception_mode}


@router.get('/occupancy')
def occupancy(request: Request, principal: Principal = Depends(require('view'))):
    runtime = ops(request)
    with runtime.lock:
        snap = runtime.occupancy.snapshot()
        sources = {k: {kk: vv for kk, vv in v.items() if kk != 'camera_position'} for k, v in runtime.occupancy.sources.items()}
    return {**snap, 'mode': runtime.perception_mode, 'sources': sources, 'zones_total': len(runtime.zones)}


@router.get('/occupancy/zones')
def zones(request: Request, principal: Principal = Depends(require('view'))):
    return [{'id': z.id, 'kind': z.kind, 'polygon': [list(p) for p in z.polygon], 'capacity': z.capacity, 'width': z.width, 'parent': z.parent}
            for z in ops(request).zones]


class ModeBody(BaseModel):
    mode: Literal['telemetry', 'visual', 'combined']


@router.get('/perception/mode')
def get_mode(request: Request, principal: Principal = Depends(require('view'))):
    return {'mode': ops(request).perception_mode}


@router.put('/perception/mode')
def put_mode(body: ModeBody, request: Request, principal: Principal = Depends(require('perception.config'))):
    previous = ops(request).set_perception_mode(body.mode, principal)
    audit(request, principal, 'perception_mode', 'system', 'perception_mode', detail={'from': previous, 'to': body.mode})
    return {'mode': body.mode, 'previous': previous}


class LinkFaultBody(BaseModel):
    model_config = ConfigDict(extra='forbid')
    channel: Literal['world', 'perception']
    delay_s: float = Field(default=0, ge=0, le=30)
    loss: float = Field(default=0, ge=0, le=1)
    duration_s: float | None = Field(default=None, gt=0, le=3600)
    seed: int | None = Field(default=None, ge=0, le=2**31-1)


def _link_faults(request):
    store = getattr(ops(request), 'world', None)
    faults = getattr(store, 'link_faults', None)
    if faults is None:
        raise HTTPException(503, 'link-fault layer unavailable')
    return faults


@router.get('/faults/link')
def get_link_faults(request: Request, principal: Principal = Depends(require('faults.inject'))):
    return {'allowed': ops(request).ops.fault_injection_allowed, **_link_faults(request).state()}


@router.put('/faults/link')
def put_link_fault(body: LinkFaultBody, request: Request, principal: Principal = Depends(require('faults.inject'))):
    """Inject delay / message loss on one Gateway input (tests: acceptance scenario G). Development or scenario only."""
    if not ops(request).ops.fault_injection_allowed:
        audit(request, principal, 'link_fault_set', 'link', body.channel, 'denied', body.model_dump())
        raise HTTPException(403, 'fault injection is disabled in this deployment')
    state = _link_faults(request).set(body.channel, body.delay_s, body.loss, body.duration_s, body.seed)
    audit(request, principal, 'link_fault_set', 'link', body.channel, detail=body.model_dump())
    ops(request).events.emit('fault_injected', source='gateway', entity_id=f'link:{body.channel}', payload=body.model_dump())
    return state


@router.delete('/faults/link')
def clear_link_faults(request: Request, channel: Literal['world', 'perception'] | None = None,
                      principal: Principal = Depends(require('faults.inject'))):
    state = _link_faults(request).clear(channel)
    audit(request, principal, 'link_fault_clear', 'link', channel or '*')
    ops(request).events.emit('fault_cleared', source='gateway', entity_id=f'link:{channel or "*"}', payload={'channel': channel or '*'})
    return state


class RestrictionBody(BaseModel):
    model_config = ConfigDict(extra='forbid')
    connection: Annotated[str, Field(min_length=1, max_length=96)]
    reason: Annotated[str, Field(min_length=1, max_length=200)]
    expires_s: float | None = Field(default=None, gt=0, le=86400)


@router.get('/restrictions')
def restrictions(request: Request, principal: Principal = Depends(require('view'))):
    runtime = ops(request)
    return {'mode': runtime.perception_mode, 'active': runtime.restrictions.describe(),
            'effective': sorted(runtime.restrictions.effective(runtime.perception_mode))}


@router.post('/restrictions', status_code=201)
def close_connection(body: RestrictionBody, request: Request, principal: Principal = Depends(require('restriction.write'))):
    runtime = ops(request)
    routing = getattr(runtime.world, 'routing', None)
    lanes = getattr(routing, 'lanes', None)
    if lanes is not None and body.connection not in lanes:
        raise HTTPException(404, f'connection {body.connection!r} is not in the campus graph')
    runtime.restrictions.close_manual(body.connection, body.reason, principal.username, body.expires_s)
    audit(request, principal, 'restriction_close', 'connection', body.connection, detail={'reason': body.reason, 'expires_s': body.expires_s})
    return {'connection': body.connection, 'active': True}


@router.delete('/restrictions/{connection}')
def open_connection(connection: str, request: Request, principal: Principal = Depends(require('restriction.write'))):
    if not ops(request).restrictions.open_manual(connection):
        raise HTTPException(404, 'no manual restriction on this connection')
    audit(request, principal, 'restriction_open', 'connection', connection)
    return {'connection': connection, 'active': False}


@router.get('/graph/connections')
def connections(request: Request, principal: Principal = Depends(require('view'))):
    routing = getattr(ops(request).world, 'routing', None)
    lanes = getattr(routing, 'lanes', None) or {}
    from .runtime import _lane_meta, _lane_path
    return [{'id': c, 'path': _lane_path(lanes, c), **_lane_meta(lanes, c)} for c in sorted(lanes)]


# ---------------------------------------------------------------------------------------------- media
@router.post('/media', status_code=201)
async def upload(request: Request, kind: Literal['video', 'annotated_frame', 'report', 'dataset_manifest', 'alert_evidence'] = 'video',
                 access: Literal['VIEWER', 'OPERATOR', 'ADMIN'] = 'OPERATOR', related_alert: str | None = None,
                 principal: Principal = Depends(require('media.write'))):
    runtime = ops(request)
    length = int(request.headers.get('content-length') or 0)
    if length > runtime.ops.media_max_upload_bytes:
        raise HTTPException(413, 'Arquivo maior que o limite configurado')
    data = await request.body()
    mime = (request.headers.get('content-type') or 'application/octet-stream').split(';')[0].strip()
    from starlette.concurrency import run_in_threadpool
    try:
        asset = await run_in_threadpool(runtime.media.put, data, mime, kind, f'user:{principal.username}', access, None, related_alert)
    except MediaError as error:
        audit(request, principal, 'media_upload', 'media', None, 'failure', {'reason': str(error)[:120]})
        if 'unavailable' in str(error) or 'configured' in str(error):
            log.warning(f'media upload failed: {str(error)[:300]}')     # internal endpoint details stay in the server log
            raise HTTPException(503, 'object storage unavailable') from error
        raise HTTPException(422, str(error)) from error
    audit(request, principal, 'media_upload', 'media', asset['id'], detail={'kind': kind, 'size': asset['size'], 'mime': mime})
    return {k: asset[k] for k in ('id', 'sha256', 'mime', 'size', 'kind', 'access', 'created_at', 'expires_at')}


@router.get('/media')
def list_media(request: Request, principal: Principal = Depends(require('media.read')), related_alert: str | None = None,
               kind: str | None = None, limit: int = 100, offset: int = 0):
    limit, offset = paged(limit, offset, 'json')
    A = schema.MediaAsset
    rank = max(RANK.get(r, 0) for r in principal.roles)
    allowed = [k for k, v in RANK.items() if v <= rank and k != 'SERVICE']
    q = select(A).where(A.deleted_at.is_(None), A.access.in_(allowed))
    if related_alert:
        q = q.where(A.related_alert == related_alert)
    if kind:
        q = q.where(A.kind == kind)
    cols = ['id', 'kind', 'mime', 'size', 'sha256', 'source', 'related_alert', 'related_event', 'related_model', 'access', 'created_at', 'expires_at']
    with database(request).read() as session:
        return [as_dict(r, cols) for r in session.scalars(q.order_by(A.created_at.desc()).limit(limit).offset(offset))]


@router.get('/media/{asset_id}')
def download(asset_id: str, request: Request, principal: Principal = Depends(require('media.read'))):
    runtime = ops(request)
    with database(request).read() as session:
        asset = session.get(schema.MediaAsset, asset_id)
        if asset is not None:
            session.expunge(asset)
    if asset is None or asset.deleted_at is not None:
        raise HTTPException(404, 'Mídia não encontrada')
    if max(RANK.get(r, 0) for r in principal.roles) < RANK[asset.access]:
        audit(request, principal, 'media_read', 'media', asset_id, 'denied')
        raise HTTPException(403, 'Sem permissão para esta mídia')
    try:
        data = runtime.media.get(asset)
    except MediaError as error:
        raise HTTPException(502 if 'checksum' in str(error) else 503, str(error)) from error
    return Response(data, media_type=asset.mime, headers={'X-Content-SHA256': asset.sha256, 'Cache-Control': 'private, max-age=300',
                                                          'X-Content-Type-Options': 'nosniff'})


# ---------------------------------------------------------------------------------------------- scenarios
class RunBody(BaseModel):
    model_config = ConfigDict(extra='forbid')
    variant: Annotated[str, Field(max_length=32)] | None = None
    seed: int | None = Field(default=None, ge=0, le=2**31-1)
    parameters: dict[str, Any] = Field(default_factory=dict)


def scenarios_service(request):
    service = getattr(request.app.state, 'scenarios', None)
    if service is None:
        raise HTTPException(503, 'Serviço de cenários indisponível')
    return service


@router.get('/scenarios')
def list_scenarios(request: Request, principal: Principal = Depends(require('view'))):
    return scenarios_service(request).definitions()


@router.get('/scenarios/runs')
def list_runs(request: Request, principal: Principal = Depends(require('history.read')), scenario_id: str | None = None, limit: int = 50):
    return scenarios_service(request).runs(scenario_id, max(1, min(limit, 500)))


@router.get('/scenarios/runs/{run_id}')
def get_run(run_id: str, request: Request, principal: Principal = Depends(require('history.read'))):
    run = scenarios_service(request).run(run_id)
    if run is None:
        raise HTTPException(404, 'Execução não encontrada')
    return run


@router.post('/scenarios/{scenario_id}/runs', status_code=202)
def start_run(scenario_id: str, body: RunBody, request: Request, principal: Principal = Depends(require('scenario.run'))):
    try:
        run = scenarios_service(request).start(scenario_id, body.variant, body.seed, body.parameters, principal.username)
    except KeyError as error:
        raise HTTPException(404, str(error)) from error
    except (ValueError, RuntimeError) as error:
        raise HTTPException(409, str(error)) from error
    audit(request, principal, 'scenario_run', 'scenario', scenario_id, detail={'run_id': run['id'], 'variant': body.variant, 'seed': run['seed']})
    return run


@router.post('/scenarios/runs/{run_id}/cancel')
def cancel_run(run_id: str, request: Request, principal: Principal = Depends(require('scenario.run'))):
    if not scenarios_service(request).cancel(run_id):
        raise HTTPException(404, 'Execução não está em andamento')
    audit(request, principal, 'scenario_cancel', 'scenario_run', run_id)
    return {'cancelled': True}


# ---------------------------------------------------------------------------------------------- dashboard
def _p(values, q):
    if not values:
        return None
    v = sorted(values)
    return round(v[min(len(v)-1, int(round(q*(len(v)-1))))], 3)


@router.get('/dashboard/summary')
def dashboard(request: Request, principal: Principal = Depends(require('dashboard.read')), session_id: str | None = None,
              scenario_run_id: str | None = None, start: str | None = Query(None, alias='from'), end: str | None = Query(None, alias='to')):
    """Operational indicators computed from persisted records (not from the live view)."""
    s, e = parse_time(start, 'from'), parse_time(end, 'to')
    if s is None and e is None and session_id is None and scenario_run_id is None:
        s = datetime.now(timezone.utc)-timedelta(hours=24)
    M, E, A, Z, R = schema.MissionRecord, schema.OperationalEvent, schema.Alert, schema.ZoneOccupancyHistory, schema.Restriction

    def scope(q, at_col, session_col):
        if s:
            q = q.where(at_col >= s)
        if e:
            q = q.where(at_col <= e)
        if session_id:
            q = q.where(session_col == session_id)
        return q
    with database(request).read() as session:
        mq = scope(select(M), M.created_at, M.session_id)
        if scenario_run_id:
            mq = mq.where(M.scenario_run_id == scenario_run_id)
        missions = session.scalars(mq).all()
        event_counts = dict(session.execute(scope(select(E.event_type, func.count()), E.observed_at, E.session_id).group_by(E.event_type)).all())
        replan_payloads = [p for (p,) in session.execute(scope(select(E.payload), E.observed_at, E.session_id).where(E.event_type == 'replan_timing'))]
        alert_rows = session.execute(scope(select(A.type, A.severity, A.status, A.created_at, A.acknowledged_at, A.resolved_at), A.created_at,
                                           A.session_id)).all()
        zone_rows = session.execute(scope(select(Z.zone_id, Z.state, Z.at), Z.at, Z.session_id).order_by(Z.zone_id, Z.at)).all()
        restr_rows = session.execute(scope(select(R.source, R.status, R.created_at, R.ended_at), R.created_at, R.session_id)).all()
    by_status, by_robot = {}, {}
    durations, waiting, distance = [], {}, 0.
    for m in missions:
        by_status[m.status] = by_status.get(m.status, 0)+1
        r = by_robot.setdefault(m.robot_id, {'missions': 0, 'succeeded': 0, 'travelled_m': 0., 'busy_s': 0., 'waiting_s': 0., 'replans': 0,
                                             'energy_wh': 0.})
        r['missions'] += 1
        r['succeeded'] += m.status == 'succeeded'
        r['travelled_m'] += m.travelled_m or 0.
        r['busy_s'] += m.duration_s or 0.
        r['waiting_s'] += m.waiting_s or 0.
        r['replans'] += m.replans or 0
        r['energy_wh'] += m.energy_wh or 0.
        distance += m.travelled_m or 0.
        if m.status == 'succeeded' and m.duration_s is not None:
            durations.append(m.duration_s)
        for reason, secs in (m.waiting_by_reason or {}).items():
            waiting[reason] = waiting.get(reason, 0.)+secs
    finished = sum(by_status.get(k, 0) for k in ('succeeded', 'failed', 'blocked', 'canceled', 'rejected'))
    latencies = [p['stages']['restriction_to_goal_s'] for p in replan_payloads if 'restriction_to_goal_s' in p.get('stages', {})]
    replans_by_reason = {}
    for p in replan_payloads:
        replans_by_reason[p.get('reason')] = replans_by_reason.get(p.get('reason'), 0)+1
    alerts = {'by_type': {}, 'by_severity': {}, 'by_status': {}, 'ack_s': [], 'resolve_s': []}
    for t, sev, st, created, acked, resolved in alert_rows:
        alerts['by_type'][t] = alerts['by_type'].get(t, 0)+1
        alerts['by_severity'][sev] = alerts['by_severity'].get(sev, 0)+1
        alerts['by_status'][st] = alerts['by_status'].get(st, 0)+1
        if acked:
            alerts['ack_s'].append((acked-created).total_seconds())
        if resolved:
            alerts['resolve_s'].append((resolved-created).total_seconds())
    alerts['ack_p50_s'], alerts['resolve_p50_s'] = _p(alerts.pop('ack_s'), .5), _p(alerts.pop('resolve_s'), .5)
    blocked = {}
    last = {}
    for zone, state, at in zone_rows:
        prev = last.get(zone)
        if prev and prev[0] in ('BLOCKED', 'TEMPORARILY_BLOCKED'):
            blocked[zone] = blocked.get(zone, 0.)+(at-prev[1]).total_seconds()
        last[zone] = (state, at)
    now = datetime.now(timezone.utc) if e is None else e
    for zone, (state, at) in last.items():
        if state in ('BLOCKED', 'TEMPORARILY_BLOCKED'):
            blocked[zone] = blocked.get(zone, 0.)+max(0., (now-at).total_seconds())
    restrictions = {}
    for src, st, created, ended in restr_rows:
        d = restrictions.setdefault(src, {'count': 0, 'active_s': 0.})
        d['count'] += 1
        d['active_s'] += max(0., ((ended or now)-created).total_seconds())
    return {
        'window': {'from': s, 'to': e, 'session_id': session_id, 'scenario_run_id': scenario_run_id},
        'missions': {'total': len(missions), 'by_status': by_status, 'success_rate': round(by_status.get('succeeded', 0)/finished, 3) if finished else None,
                     'duration_mean_s': round(sum(durations)/len(durations), 2) if durations else None, 'duration_p95_s': _p(durations, .95),
                     'distance_m': round(distance, 1)},
        'robots': {k: {kk: round(vv, 2) if isinstance(vv, float) else vv for kk, vv in v.items()} for k, v in sorted(by_robot.items())},
        'waiting_by_reason_s': {k: round(v, 1) for k, v in sorted(waiting.items(), key=lambda kv: -kv[1])},
        'replans': {'by_reason': replans_by_reason, 'latency_p50_s': _p(latencies, .5), 'latency_p95_s': _p(latencies, .95), 'samples': len(latencies)},
        'alerts': alerts,
        'zones_blocked_s': dict(sorted(((k, round(v, 1)) for k, v in blocked.items()), key=lambda kv: -kv[1])[:20]),
        'restrictions': restrictions,
        'events': event_counts,
        'source': 'operational database',
    }


# ---------------------------------------------------------------------------------------------- models
def perception_call(request, method, path, body=None, timeout=10):
    runtime = ops(request)
    token = runtime.ops.service_token.get_secret_value() if runtime.ops.service_token else ''
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(f'{runtime.ops.perception_url}{path}', data=data, method=method,
                                 headers={'Content-Type': 'application/json', **({'Authorization': f'Bearer {token}'} if token else {})})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return json.loads(response.read() or b'{}')
    except urllib.error.HTTPError as error:
        raise HTTPException(error.code if 400 <= error.code < 500 else 502, f'perception service: {error.read()[:200].decode(errors="replace")}') from error
    except (urllib.error.URLError, OSError) as error:
        raise HTTPException(503, f'perception service unavailable: {error}') from error


MODEL_COLS = ['id', 'version', 'architecture', 'checkpoint_sha256', 'dataset_version', 'training_config', 'trained_at', 'code_commit', 'metrics',
              'classes', 'input_size', 'confidence', 'status', 'activated_at', 'checkpoint_path', 'registered_at']


@router.get('/models')
def models(request: Request, principal: Principal = Depends(require('view'))):
    with database(request).read() as session:
        rows = [as_dict(r, MODEL_COLS) for r in session.scalars(select(schema.ModelVersion).order_by(schema.ModelVersion.registered_at.desc()))]
        evals = {}
        for ev in session.scalars(select(schema.EvaluationResult)):
            evals.setdefault(ev.model_id, []).append({'split': ev.split, 'kind': ev.kind, 'dataset_id': ev.dataset_id, 'metrics': ev.metrics,
                                                      'created_at': ev.created_at})
    for r in rows:
        r['evaluations'] = evals.get(r['id'], [])
    return rows


def _activate(request, principal, model_id, action):
    db = database(request)
    with db.read() as session:
        model = session.get(schema.ModelVersion, model_id)
        if model is None:
            raise HTTPException(404, 'Modelo não registrado')
        if model.status not in ('validated', 'active', 'retired'):
            raise HTTPException(409, f'Modelo {model.status}: somente modelos validados podem ser ativados')
        path, sha = model.checkpoint_path, model.checkpoint_sha256
    result = perception_call(request, 'POST', '/api/v1/perception/model', {'model_id': model_id, 'checkpoint_path': path, 'sha256': sha}, timeout=60)
    now = datetime.now(timezone.utc)
    with db.transaction() as session:
        for m in session.scalars(select(schema.ModelVersion).where(schema.ModelVersion.status == 'active')):
            m.status = 'validated'
        m = session.get(schema.ModelVersion, model_id)
        m.status, m.activated_at = 'active', now
    ops(request).events.emit('model_activated', source='operator', entity_id=model_id[:128], model_version=model_id[:128],
                             payload={'by': principal.username, 'action': action, 'perception': result})
    audit(request, principal, f'model_{action}', 'model', model_id)
    return {'active': model_id, 'perception': result}


@router.post('/models/{model_id}/activate')
def activate_model(model_id: str, request: Request, principal: Principal = Depends(require('model.activate'))):
    return _activate(request, principal, model_id, 'activate')


@router.post('/models/rollback')
def rollback_model(request: Request, principal: Principal = Depends(require('model.activate'))):
    """Re-activate the model that was active before the current one."""
    with database(request).read() as session:
        rows = session.scalars(select(schema.ModelVersion).where(schema.ModelVersion.activated_at.is_not(None))
                               .order_by(schema.ModelVersion.activated_at.desc()).limit(2)).all()
    if len(rows) < 2:
        raise HTTPException(409, 'Nenhum modelo anterior para reverter')
    return _activate(request, principal, rows[1].id, 'rollback')


# ---------------------------------------------------------------------------------------------- metrics and readiness
@router.get('/metrics', include_in_schema=False)
def metrics(request: Request):
    """Prometheus exposition. Loopback clients and authenticated principals only (no secrets inside)."""
    runtime = ops(request)
    host = request.client.host if request.client else ''
    if host not in ('127.0.0.1', '::1', 'localhost', 'testclient'):
        principal = runtime.auth.principal(request.headers, request.cookies)
        if principal is None or not principal.can('dashboard.read'):
            raise HTTPException(401, 'Autenticação necessária')
    if runtime.db is not None:
        runtime.metrics.db_available.set(1 if runtime.db.available else 0)
        runtime.metrics.db_queue_depth.set(runtime.db.queue.qsize())
    hubs = [getattr(request.app.state, n, None) for n in ('hub', 'hub_v2', 'hub_world')]
    for name, hub in zip(('twin_v1', 'twin_v2', 'world'), hubs):
        if hub is not None:
            runtime.metrics.ws_clients.labels(name).set(len(hub.clients))
    from prometheus_client import CONTENT_TYPE_LATEST
    return Response(runtime.metrics.render(), media_type=CONTENT_TYPE_LATEST)


@router.get('/ready')
def ready(request: Request):
    """Readiness: ROS runtime, lite engine telemetry, operational database (when configured), object storage and
    perception (informational). 200 only when the components required for operation are ready."""
    runtime = ops(request)
    state = getattr(request.app.state, 'world_latest', None)
    checks = {
        'ros': state.connection.ros if state is not None else 'unknown',
        'simulation': state.connection.simulation if state is not None else 'unknown',
        'navigation': {r.id: r.interlock_availability for r in state.robots} if state is not None else {},
        'navigation_stack': {r.id: r.navigation_stack for r in state.robots} if state is not None else {},
        'database': 'disabled' if runtime.db is None else ('online' if runtime.db.available or runtime.db.check() else 'offline'),
        'object_store': 'disabled' if runtime.media.client is None else ('online' if runtime.media.available or runtime.media.check() else 'offline'),
        'perception': runtime.perception_availability(),
        'routing': 'online' if getattr(runtime.world, 'routing', None) is not None else 'unavailable',
        'auth_mode': runtime.ops.auth_mode,
    }
    required = [checks['ros'] == 'online', checks['simulation'] == 'online', checks['database'] in ('online', 'disabled')]
    if runtime.ops.auth_mode == 'required':
        required.append(checks['database'] == 'online')
    ok = all(required)
    # Informational: every robot can take a mission now (interlock online, Nav2 lifecycle active where reported).
    # Not part of `ready`, which keeps meaning "the twin can operate" while one robot's stack recovers.
    fleet_ready = bool(checks['navigation']) and all(
        a == 'online' and checks['navigation_stack'].get(r) in ('active', None) for r, a in checks['navigation'].items())
    return JSONResponse({'ready': ok, 'fleet_ready': fleet_ready, 'checks': checks}, status_code=200 if ok else 503)
