"""Authentication, sessions, role-based authorization and audit (Phase 11).

* Passwords: Argon2id (argon2-cffi defaults), never stored or logged in clear text.
* Sessions: opaque 256-bit random token in an HttpOnly, SameSite=Lax cookie (``Secure`` when configured);
  the database stores only its SHA-256 with absolute expiry (``session_ttl_s``) and idle expiry
  (``session_idle_s``); logout and deactivation revoke immediately (the short cache below is invalidated).
* Service principal: ``Authorization: Bearer <TWIN_SERVICE_TOKEN>`` (or ``?token=`` on WebSockets of local
  services: the camera render worker) for the perception service, the scenario runner and validation tools.
* Roles: ADMIN ⊃ OPERATOR ⊃ VIEWER (``PERMISSIONS``); SERVICE has OPERATOR rights plus perception ingestion.
  Every REST route, WebSocket, media and history read declares the permission it needs; hiding a button in
  the browser is never the protection.
* Mutating requests from a browser must come from an allowed origin (CSRF defence in addition to SameSite).
* Failed logins are rate limited per (username, client address) and audited.
"""
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
import hashlib
import hmac
import logging
import secrets
import threading
import time
from uuid import uuid4
from argon2 import PasswordHasher
from argon2.exceptions import InvalidHashError, VerificationError, VerifyMismatchError
from fastapi import Depends, HTTPException, Request, WebSocket
from sqlalchemy import delete, select, update
from . import schema

log = logging.getLogger('atlas.auth')
ROLES = ('ADMIN', 'OPERATOR', 'VIEWER')
ROLE_DESCRIPTIONS = {'ADMIN': 'Administração: usuários, perfis, entidades, câmeras, zonas e parâmetros',
                     'OPERATOR': 'Operação: missões, obstáculos permitidos, cenários, alertas e histórico',
                     'VIEWER': 'Visualização: gêmeo digital, câmeras, missões, histórico permitido e alertas'}
VIEWER_PERMS = {'view', 'history.read', 'replay.read', 'alerts.read', 'media.read', 'dashboard.read', 'cameras.read'}
OPERATOR_PERMS = VIEWER_PERMS | {'mission.write', 'obstacle.write', 'alert.ack', 'scenario.run', 'restriction.write'}
ADMIN_PERMS = OPERATOR_PERMS | {'users.manage', 'config.write', 'perception.config', 'model.activate', 'audit.read', 'media.write',
                                'faults.inject'}
PERMISSIONS = {'VIEWER': VIEWER_PERMS, 'OPERATOR': OPERATOR_PERMS, 'ADMIN': ADMIN_PERMS,
               'SERVICE': OPERATOR_PERMS | {'perception.ingest', 'media.write', 'faults.inject'}}
_hasher = PasswordHasher()
MIN_PASSWORD = 10


def utcnow():
    return datetime.now(timezone.utc)


def aware(value):
    """Datetimes read back from SQLite are naive (UTC): make them comparable with aware ones."""
    return value.replace(tzinfo=timezone.utc) if value is not None and value.tzinfo is None else value


def hash_password(password):
    if len(password) < MIN_PASSWORD:
        raise ValueError(f'password must have at least {MIN_PASSWORD} characters')
    return _hasher.hash(password)


def verify_password(stored, password):
    try:
        return _hasher.verify(stored, password)
    except (VerifyMismatchError, VerificationError, InvalidHashError):
        return False


def token_digest(token):
    return hashlib.sha256(token.encode()).hexdigest()


@dataclass(frozen=True)
class Principal:
    id: str | None
    username: str
    roles: frozenset
    kind: str = 'user'                      # user | service | anonymous
    session_id: str | None = None
    display_name: str = ''
    must_change_password: bool = False
    permissions: frozenset = field(default=frozenset())

    @classmethod
    def make(cls, id, username, roles, kind='user', **kw):
        perms = set()
        for r in roles:
            perms |= PERMISSIONS.get(r, set())
        return cls(id, username, frozenset(roles), kind, permissions=frozenset(perms), **kw)

    def can(self, permission):
        return permission in self.permissions

    def public(self):
        return {'id': self.id, 'username': self.username, 'display_name': self.display_name or self.username,
                'roles': sorted(self.roles), 'kind': self.kind, 'permissions': sorted(self.permissions),
                'must_change_password': self.must_change_password}


ANONYMOUS_ADMIN = Principal.make(None, 'anonymous', ['ADMIN'], kind='anonymous', display_name='Autenticação desativada')


class AuthService:
    def __init__(self, settings, db, audit, metrics=None, allowed_origins=()):
        self.settings, self.db, self.audit, self.metrics = settings, db, audit, metrics
        self.allowed_origins = set(allowed_origins)
        self.cache = {}                     # token digest → (expires monotonic, Principal)
        self.cache_lock = threading.Lock()
        self.failures = {}                  # (username, ip) → [timestamps]
        self.locked = {}                    # (username, ip) → until
        self.touch = {}                     # session id → last persisted last_seen (monotonic)

    @property
    def disabled(self):
        return self.settings.auth_mode == 'disabled'

    # ---------------------------------------------------------------- users
    def ensure_roles(self, session):
        for role in ROLES:
            if session.get(schema.Role, role) is None:
                session.add(schema.Role(id=role, description=ROLE_DESCRIPTIONS[role]))

    def create_user(self, session, username, password, roles, display_name=None, must_change=False):
        if not username or len(username) > 64 or not username.replace('_', '').replace('.', '').replace('-', '').isalnum():
            raise ValueError('username: 1-64 letters, digits, ".", "_" or "-"')
        if any(r not in ROLES for r in roles) or not roles:
            raise ValueError(f'roles must be a nonempty subset of {ROLES}')
        if session.scalar(select(schema.User).where(schema.User.username == username)) is not None:
            raise ValueError(f'user {username!r} already exists')
        self.ensure_roles(session)
        now = utcnow()
        user = schema.User(id=str(uuid4()), username=username, display_name=display_name or username, password_hash=hash_password(password),
                           active=True, must_change_password=must_change, created_at=now, updated_at=now, password_changed_at=now)
        session.add(user)
        session.flush()
        for r in sorted(set(roles)):
            session.add(schema.UserRole(user_id=user.id, role_id=r))
        return user

    def user_roles(self, session, user_id):
        return sorted(session.scalars(select(schema.UserRole.role_id).where(schema.UserRole.user_id == user_id)))

    def set_roles(self, session, user_id, roles):
        if any(r not in ROLES for r in roles) or not roles:
            raise ValueError(f'roles must be a nonempty subset of {ROLES}')
        self.ensure_roles(session)
        session.execute(delete(schema.UserRole).where(schema.UserRole.user_id == user_id))
        for r in sorted(set(roles)):
            session.add(schema.UserRole(user_id=user_id, role_id=r))
        self.invalidate_user(session, user_id)

    def set_password(self, session, user, password, must_change=False):
        user.password_hash = hash_password(password)
        user.password_changed_at = user.updated_at = utcnow()
        user.must_change_password = must_change
        self.invalidate_user(session, user.id)

    def set_active(self, session, user, active):
        user.active, user.updated_at = active, utcnow()
        if not active:
            self.invalidate_user(session, user.id)

    def invalidate_user(self, session, user_id, keep_session=None):
        q = update(schema.AuthSession).where(schema.AuthSession.user_id == user_id, schema.AuthSession.revoked_at.is_(None))
        if keep_session:
            q = q.where(schema.AuthSession.id != keep_session)
        session.execute(q.values(revoked_at=utcnow()))
        with self.cache_lock:
            self.cache = {k: v for k, v in self.cache.items() if v[1].id != user_id or v[1].session_id == keep_session}

    # ---------------------------------------------------------------- login / sessions
    def _limited(self, key):
        until = self.locked.get(key)
        if until and until > time.monotonic():
            return True
        window = [t for t in self.failures.get(key, []) if time.monotonic()-t < self.settings.login_window_s]
        self.failures[key] = window
        return False

    def _fail(self, key):
        window = self.failures.setdefault(key, [])
        window.append(time.monotonic())
        if len(window) >= self.settings.login_max_failures:
            self.locked[key] = time.monotonic()+self.settings.login_lockout_s
            self.failures[key] = []

    def login(self, username, password, ip=None, user_agent=None):
        """(token, Principal) or raises HTTPException 401/429/503."""
        key = (username.lower()[:64], ip or '')
        if self._limited(key):
            self.audit.record(None, username[:64], 'login', 'user', username[:64], 'locked', {'reason': 'rate_limited'}, ip=ip)
            if self.metrics:
                self.metrics.auth_failures.labels('rate_limited').inc()
            raise HTTPException(429, 'Muitas tentativas de login; aguarde alguns minutos')
        if self.db is None or not self.db.available and not self.db.check():
            raise HTTPException(503, 'Banco operacional indisponível: login impossível')
        with self.db.transaction() as session:
            user = session.scalar(select(schema.User).where(schema.User.username == username))
            ok = user is not None and verify_password(user.password_hash, password)
            if not ok or not user.active:
                self._fail(key)
                reason = 'inactive' if ok else 'invalid_credentials'
                self.audit.record(user.id if user else None, username[:64], 'login', 'user', username[:64], 'failure', {'reason': reason}, ip=ip)
                if self.metrics:
                    self.metrics.auth_failures.labels(reason).inc()
                raise HTTPException(401, 'Usuário ou senha inválidos' if not ok else 'Usuário desativado')
            roles = self.user_roles(session, user.id)
            token = secrets.token_urlsafe(32)
            now = utcnow()
            digest = token_digest(token)
            session.add(schema.AuthSession(id=digest, user_id=user.id, created_at=now, last_seen_at=now,
                                           expires_at=now+timedelta(seconds=self.settings.session_ttl_s), ip=(ip or '')[:64],
                                           user_agent=(user_agent or '')[:256]))
            principal = Principal.make(user.id, user.username, roles, session_id=digest, display_name=user.display_name,
                                       must_change_password=user.must_change_password)
        self.failures.pop(key, None)
        self.audit.record(principal.id, principal.username, 'login', 'user', principal.username, 'success', {}, ip=ip)
        return token, principal

    def logout(self, token):
        if not token or self.db is None:
            return
        digest = token_digest(token)
        with self.cache_lock:
            self.cache.pop(digest, None)
        with self.db.transaction() as session:
            session.execute(update(schema.AuthSession).where(schema.AuthSession.id == digest).values(revoked_at=utcnow()))

    def resolve_token(self, token):
        """Principal of a session token, or None (expired, revoked, idle, inactive user, unknown)."""
        if not token or self.db is None:
            return None
        digest = token_digest(token)
        now_m = time.monotonic()
        with self.cache_lock:
            hit = self.cache.get(digest)
            if hit and hit[0] > now_m:
                return hit[1]
        try:
            with self.db.transaction() as session:
                row = session.get(schema.AuthSession, digest)
                now = utcnow()
                if row is None or row.revoked_at is not None or aware(row.expires_at) <= now \
                        or (now-aware(row.last_seen_at)).total_seconds() > self.settings.session_idle_s:
                    return None
                user = session.get(schema.User, row.user_id)
                if user is None or not user.active:
                    return None
                if now_m-self.touch.get(digest, 0) > 30:
                    row.last_seen_at = now
                    self.touch[digest] = now_m
                principal = Principal.make(user.id, user.username, self.user_roles(session, user.id), session_id=digest,
                                           display_name=user.display_name, must_change_password=user.must_change_password)
        except Exception as error:     # database down: sessions cannot be verified
            log.warning(f'session check failed: {error.__class__.__name__}')
            return None
        with self.cache_lock:
            self.cache[digest] = (now_m+10., principal)
        return principal

    def service(self, token):
        expected = self.settings.service_token.get_secret_value() if self.settings.service_token else None
        if expected and token and hmac.compare_digest(token.encode(), expected.encode()):
            return Principal.make('service', 'service', ['SERVICE'], kind='service', display_name='Serviço interno')
        return None

    def principal(self, headers, cookies, query=None):
        if self.disabled:
            return ANONYMOUS_ADMIN
        auth = headers.get('authorization', '')
        if auth.lower().startswith('bearer '):
            return self.service(auth[7:].strip())
        if query and query.get('token'):
            return self.service(query.get('token'))
        return self.resolve_token(cookies.get(self.settings.cookie_name))

    def origin_ok(self, request):
        origin = request.headers.get('origin')
        if origin is None:
            return True                      # non-browser client (has no ambient cookie to abuse)
        host = request.headers.get('host', '')
        return origin in self.allowed_origins or origin in (f'http://{host}', f'https://{host}')


class Audit:
    """Audit trail of sensitive actions (who, what, target, when, result); never secrets or tokens."""
    SECRET_KEYS = ('password', 'token', 'secret', 'cookie', 'authorization')

    def __init__(self, db=None):
        self.db = db

    def record(self, actor_id, actor_name, action, target_type, target_id, result, detail=None, ip=None, correlation_id=None):
        clean = {k: v for k, v in (detail or {}).items() if not any(s in k.lower() for s in self.SECRET_KEYS)}
        log.info('audit', extra={'action': action, 'actor': actor_name, 'target': target_id, 'result': result})
        if self.db is None:
            return
        at = utcnow()

        def job(session):
            session.add(schema.AuditLog(at=at, actor_id=actor_id, actor_name=actor_name or '?', action=action, target_type=target_type,
                                        target_id=(str(target_id)[:128] if target_id is not None else None), result=result,
                                        detail=clean, ip=(ip or None), correlation_id=correlation_id))
        self.db.submit(job, 'audit')


# -------------------------------------------------------------------- FastAPI dependencies
def client_ip(request):
    return request.client.host if request.client else None


def current(request: Request):
    auth: AuthService = request.app.state.auth
    principal = auth.principal(request.headers, request.cookies)
    if principal is None:
        if auth.metrics:
            auth.metrics.auth_failures.labels('unauthenticated').inc()
        raise HTTPException(401, 'Autenticação necessária')
    if request.method not in ('GET', 'HEAD', 'OPTIONS') and principal.kind == 'user' and not auth.origin_ok(request):
        raise HTTPException(403, 'Origem não permitida')
    return principal


def require(permission):
    def dependency(principal: Principal = Depends(current)):
        if not principal.can(permission):
            raise HTTPException(403, f'Permissão necessária: {permission}')
        return principal
    dependency.__name__ = f'require_{permission.replace(".", "_")}'
    return dependency


async def websocket_principal(socket: WebSocket, permission='view'):
    """Principal of a WebSocket handshake with ``permission``, or None (the caller closes with 4401/4403)."""
    from starlette.concurrency import run_in_threadpool
    auth: AuthService = socket.app.state.auth
    principal = await run_in_threadpool(auth.principal, socket.headers, socket.cookies, socket.query_params)
    if principal is None or not principal.can(permission):
        if auth.metrics:
            auth.metrics.auth_failures.labels('websocket').inc()
        return None
    return principal
