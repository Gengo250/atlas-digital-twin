#!/usr/bin/env python3
"""Live perception service: onboard and fixed industrial cameras of the lite twin, and physical sources.

    source /opt/ros/jazzy/setup.bash && source ../install/setup.bash     # optional: ROS topics
    .venv/bin/python scripts/serve_perception.py [--profile low|standard|full] [--model runs/results/<id>/checkpoints/best.pt]
        [--gateway http://127.0.0.1:8000] [--port 8100] [--robots all|none|amr_01,...] [--sources fixed:cam_06,onboard]

Every camera of the catalogue is REGISTERED at start (configs/sources.yaml: the eight fixed cameras, the fleet's
onboard cameras, configured physical sources) and kept in step with the Gateway's catalogue and the fleet in the
world state while the service runs (Catalogue). What runs on each camera is a per-source setting (inference,
rate, occupancy contribution, preview quality: atlas_vision/camera_control.py), from the performance profile and
the operators' settings persisted by the Gateway. ``--sources`` pins the inference set instead (development,
scenario runs, experiments). Needs the built web bundle (camera.html); starts and supervises its own camera
render worker (Chromium). The service token (TWIN_SERVICE_TOKEN) authenticates it to the Gateway.
HTTP/WS on 127.0.0.1:8100 (browser requests carry the Gateway session cookie and are checked against the Gateway;
local services use the service token):
  WS   /ws/v1/perception?source_id=fixed:cam_06 (or ?robot_id=amr_02)  frames of one source: processed (detections,
       tracks, world estimates) while inference runs, raw otherwise; &quality=low|medium|high &fps=N &inference=on
  GET  /api/v1/perception/status | /health | /sources | /sources/{id} | /metrics | /coverage | /profiles
  GET  /api/v1/perception/sources/{id}/frame.jpg       newest processed frame, annotated (alert evidence)
  GET  /api/v1/perception/sources/{id}/thumbnail.jpg   newest raw frame, small (catalogue)
  POST /api/v1/perception/sources/{id}/settings        apply settings (the Gateway's push of persisted settings, or a
                                                       runtime override) — ADMIN or service
  POST /api/v1/perception/sources/{id}/enable|disable  inference on/off, runtime override (ADMIN or service)
  POST /api/v1/perception/sources/{id}/fail|restore    fault injection: the source behaves as a disconnected camera
                                                       (ATLAS_ENVIRONMENT=development or TWIN_SESSION_KIND=scenario only)
  POST /api/v1/perception/config                       enabled, confidence_threshold, fps
  POST /api/v1/perception/model                        activate a registered checkpoint (sha256 checked); /model/rollback
  GET  /api/v1/perception/models                       trained checkpoints under runs/results
"""
import argparse
import asyncio
from contextlib import asynccontextmanager, suppress
import hmac
import json
import logging
import os
import socket
import sys
import time
from pathlib import Path
from urllib.parse import urlencode
from urllib.request import Request as UrlRequest, urlopen
import yaml
from fastapi import Depends, FastAPI, HTTPException, Request, Response, WebSocket
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, ConfigDict, Field

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from atlas_vision.paths import VISION  # noqa: E402
from atlas_vision.perception import Perception  # noqa: E402
from atlas_vision.render_worker import launch_browser, mount_worker  # noqa: E402
from atlas_vision.camera_control import SettingsError, load_profiles, validate as validate_settings  # noqa: E402
from atlas_vision.sources import SourceSpec, load_specs  # noqa: E402

log = logging.getLogger('atlas.perception')


def fault_injection_allowed():
    """Fault injection is refused in production: only development deployments and isolated scenario runs."""
    return os.environ.get('ATLAS_ENVIRONMENT', '').lower() == 'development' or os.environ.get('TWIN_SESSION_KIND') == 'scenario'


class ConfigRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')
    enabled: bool | None = None
    confidence_threshold: float | None = Field(default=None, ge=.01, le=.99)
    max_inference_fps_per_robot: float | None = Field(default=None, gt=0, le=15)
    model_path: str | None = Field(default=None, max_length=512)


class SettingsRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')
    settings: dict = Field(default_factory=dict)
    version: int | None = None          # persisted settings version (the Gateway's push); None = runtime override
    active: bool | None = None
    reset: bool = False                 # drop this source's runtime overrides first (back to profile + persisted)


class ModelRequest(BaseModel):
    model_config = ConfigDict(extra='forbid')
    model_id: str | None = Field(default=None, max_length=128)
    checkpoint_path: str = Field(max_length=512)
    sha256: str | None = Field(default=None, max_length=64)


def gateway_get(gateway, path, token):
    req = UrlRequest(f'{gateway}{path}', headers={'Authorization': f'Bearer {token}'} if token else {})
    with urlopen(req, timeout=5) as response:
        return json.loads(response.read())


class Access:
    """Who is calling: the service token (local services), or a browser session verified by the Gateway."""

    def __init__(self, gateway, token, auth_mode):
        self.gateway, self.token, self.mode = gateway, token, auth_mode
        self.cache = {}

    def permissions(self, headers, cookies, query=None):
        if self.mode == 'disabled':
            return {'*'}
        auth = headers.get('authorization', '')
        presented = auth[7:].strip() if auth.lower().startswith('bearer ') else (query or {}).get('token')
        if presented:
            return {'*'} if self.token and hmac.compare_digest(presented.encode(), self.token.encode()) else set()
        cookie = cookies.get('atlas_session')
        if not cookie:
            return set()
        hit = self.cache.get(cookie)
        if hit and hit[0] > time.monotonic():
            return hit[1]
        try:
            req = UrlRequest(f'{self.gateway}/api/v1/auth/me', headers={'Cookie': f'atlas_session={cookie}'})
            with urlopen(req, timeout=3) as response:
                perms = set(json.loads(response.read())['user']['permissions'])
        except Exception:
            perms = set()
        self.cache = {k: v for k, v in self.cache.items() if v[0] > time.monotonic()}
        self.cache[cookie] = (time.monotonic()+10., perms)
        return perms

    def require(self, permission):
        def dependency(request: Request):
            perms = self.permissions(request.headers, request.cookies, request.query_params)
            if '*' not in perms and permission not in perms:
                raise HTTPException(401 if not perms else 403, f'Permissão necessária: {permission}')
            return perms
        return dependency


def load_catalogue(config):
    """(specs, defaults) of configs/sources.yaml: the registered cameras (fixed, onboard of the configured fleet,
    physical sources). Registration never depends on what is running when the service starts."""
    raw = yaml.safe_load(Path(config['sources_file']).read_text())
    return load_specs(raw.get('sources', [])), raw.get('defaults', {})


def onboard_spec(robot_id, defaults=None):
    n = robot_id.upper().replace('_', '-')
    return SourceSpec(id=f'onboard:{robot_id}', kind='sim_onboard', robot_id=robot_id, label=f'{n} · Câmera embarcada',
                      location=f'a bordo do {n}', fps=float((defaults or {}).get('onboard_fps', 3)))


def select_specs(config, selection, robots):
    """Pinned inference set for --sources: ids of the catalogue, 'onboard' (every onboard camera), 'onboard:<robot>',
    'none'. Returns (catalogue specs, pinned ids). Unknown ids are refused (a typo must not silently run nothing)."""
    specs, defaults = load_catalogue(config)
    catalogue = {s.id: s for s in specs}
    for r in robots:
        catalogue.setdefault(f'onboard:{r}', onboard_spec(r, defaults))
    pinned = []
    for item in [x.strip() for x in selection.split(',') if x.strip()]:
        if item == 'none':
            continue
        if item == 'onboard':
            pinned += [sid for sid, s in catalogue.items() if s.kind == 'sim_onboard']
        elif item.startswith('onboard:'):
            catalogue.setdefault(item, onboard_spec(item.split(':', 1)[1], defaults))
            pinned.append(item)
        elif item in catalogue:
            catalogue[item].enabled = True
            pinned.append(item)
        else:
            raise SystemExit(f'unknown source {item!r} (catalogue: {", ".join(catalogue)})')
    if len(pinned) != len(set(pinned)):
        raise SystemExit('duplicate sources selected')
    return list(catalogue.values()), pinned


def restrict_robots(specs, robots):
    """--robots: 'all' keeps every onboard camera, 'none' drops them, a list keeps those robots' cameras."""
    if robots in ('all', '', None):
        return specs
    keep = set() if robots == 'none' else {r.strip() for r in str(robots).split(',') if r.strip()}
    return [s for s in specs if s.kind != 'sim_onboard' or s.robot_id in keep]


WORKER_STALL_S = 90.                    # camera worker alive but not connected this long → replaced


class Catalogue:
    """Keeps the service's catalogue in step with the Gateway (Phase 15, Bug 05).

    Every SYNC_PERIOD_S, without ever blocking the service: the Gateway's source catalogue (operational database:
    labels, activation, persisted operator settings, sources added by operators) and the world state (which AMRs
    exist now: onboard cameras of robots still initialising are registered but ``unavailable``; an AMR that appears
    later gets its onboard camera registered on the spot). A Gateway that is down or restarting only delays this:
    the cameras stay registered, the next successful sync re-applies everything (idempotent)."""

    SYNC_PERIOD_S = 3.

    def __init__(self, perception, config, token, robots='all'):
        self.p, self.config, self.token, self.robots = perception, config, token, robots
        self.state = {'gateway': 'unknown', 'last_sync': None, 'last_error': None, 'syncs': 0, 'failures': 0,
                      'robots_present': None, 'discovered': [], 'retired': []}

    def robot_allowed(self, robot_id):
        if self.robots in ('all', '', None):
            return True
        return self.robots != 'none' and robot_id in {r.strip() for r in str(self.robots).split(',')}

    def fetch(self, path):
        return gateway_get(self.config['gateway'], path, self.token)

    async def sync_once(self):
        loop = asyncio.get_running_loop()
        try:
            world = await loop.run_in_executor(self.p.io, self.fetch, '/api/v1/world')
            rows = await loop.run_in_executor(self.p.io, self.fetch, '/api/v1/config/sources')
        except Exception as error:               # Gateway down / restarting: keep the catalogue, report it
            self.state.update(gateway='unreachable', last_error=f'{error.__class__.__name__}: {error}'[:200])
            self.state['failures'] += 1
            self.p.set_presence(None)
            return False
        present = sorted(e['id'] for e in world.get('entities', ()) if e.get('type') == 'amr')
        self.state.update(gateway='online', last_error=None, robots_present=present, last_sync=time.time())
        self.state['syncs'] += 1
        defaults = load_catalogue(self.config)[1]
        # 1. fleet discovery: an AMR in the world state without a registered onboard camera
        for r in present:
            if self.robot_allowed(r) and self.p.add_source(onboard_spec(r, defaults), origin='discovered'):
                self.state['discovered'].append(r)
                log.warning('onboard camera of %s registered (discovered in the world state)', r)
        self.p.set_presence(present)
        # 2. the Gateway's catalogue: labels, activation, persisted settings; operator-added physical sources
        listed = set()
        for row in rows:
            sid, kind = row['id'], row.get('kind')
            if kind == 'sim_onboard' and not self.robot_allowed((row.get('config') or {}).get('robot_id') or sid.split(':', 1)[-1]):
                continue
            listed.add(sid)
            if sid not in self.p.specs:
                spec = await loop.run_in_executor(self.p.io, self.spec_from_row, row)
                if spec is None or not self.p.add_source(spec, origin='gateway'):
                    continue
            spec = self.p.specs[sid]
            if row.get('label'):
                spec.label = row['label']
            if self.p.pinned is None:
                self.p.apply_persisted(sid, row.get('settings') or {}, row.get('version'), row.get('active'))
        # 3. reconciliation: a source the Gateway added and later removed leaves the catalogue
        for sid in [sid for sid, rt in self.p.runtime.items() if rt.origin == 'gateway' and sid not in listed]:
            await self.p.retire_source(sid)
            self.state['retired'].append(sid)
        return True

    def spec_from_row(self, row):
        kind, cfg = row.get('kind'), dict(row.get('config') or {})
        try:
            if kind == 'sim_fixed':
                return SourceSpec(id=row['id'], kind=kind, camera_id=cfg.get('camera_id') or row.get('entity_id'), label=row.get('label', ''))
            if kind == 'sim_onboard':
                return onboard_spec(cfg.get('robot_id') or row.get('entity_id'))
            full = self.fetch(f'/api/v1/internal/sources/{row["id"]}')['config']   # credentials: service only, never logged
            raw = {'id': row['id'], 'kind': kind, 'label': row.get('label', '')}
            raw.update({k: full[k] for k in ('path', 'device', 'url', 'width', 'height', 'fps', 'loop') if k in full})
            return SourceSpec.parse(raw)
        except Exception as error:
            log.warning('source %s from the Gateway not registered: %s', row.get('id'), str(error)[:200])
            return None

    async def run(self):
        while True:
            try:
                await self.sync_once()
            except Exception as error:           # never let the sync loop die
                self.state['last_error'] = f'{error.__class__.__name__}: {error}'[:200]
                log.exception('catalogue sync failed')
            await asyncio.sleep(self.SYNC_PERIOD_S)


def create_app(config, specs, token, profile=None, pinned=None, robots='all'):
    perception = Perception(config, specs, token, profile=profile, pinned=pinned)
    catalogue = Catalogue(perception, config, token, robots)
    access = Access(config['gateway'], token, os.environ.get('TWIN_AUTH_MODE', 'required'))
    state = {'browser': None, 'profile': None, 'restarts': 0, 'started': time.time()}

    async def supervise():
        """Start the camera worker once the server listens; restart it if it dies."""
        if not any(s.kind in ('sim_onboard', 'sim_fixed') for s in perception.specs.values()):
            return
        port = config['port']
        while True:
            try:
                with socket.create_connection(('127.0.0.1', port), timeout=1):
                    break
            except OSError:
                await asyncio.sleep(.2)
        params = {'channel': f'ws://127.0.0.1:{port}/ws/render', 'gateway': config['gateway']}
        if token:
            params['token'] = token           # local headless worker only (its URL never leaves this machine)
        query = urlencode(params)
        launched, unconnected_since = None, None
        while True:
            process = state['browser']
            # Watchdog (Phase 15): a worker process that is alive but has not been connected for WORKER_STALL_S (page
            # failed to start, lost its channel) is replaced, so the cameras never stay offline behind a live process.
            if process is not None and process.poll() is None:
                if perception.channel.connected:
                    unconnected_since = None
                else:
                    unconnected_since = unconnected_since or time.monotonic()
                    if time.monotonic()-max(unconnected_since, launched or 0.) > WORKER_STALL_S:
                        log.warning('camera worker not connected for %.0f s: restarting it', WORKER_STALL_S)
                        state['stalls'] = state.get('stalls', 0)+1
                        process.terminate()
                        with suppress(Exception):
                            await asyncio.get_running_loop().run_in_executor(None, process.wait, 10)
                        unconnected_since = None
            if process is None or process.poll() is not None:
                if process is not None:
                    state['restarts'] += 1
                try:
                    log_path = VISION/'runs/perception_worker.log'
                    log_path.parent.mkdir(parents=True, exist_ok=True)
                    state['browser'], state['profile'] = launch_browser(f'http://127.0.0.1:{port}/camera.html?{query}', config['browser'], str(log_path))
                    launched = time.monotonic()
                except Exception as error:      # keep supervising; the status endpoint shows the reason
                    state['error'] = f'camera worker not started: {error}'
                    print(state['error'], flush=True)
            await asyncio.sleep(2.)

    @asynccontextmanager
    async def lifespan(app):
        perception.start()
        tasks = [asyncio.create_task(supervise())]

        async def warm_coverage():                 # the coverage map takes ~10 s of CPU once: not on a request
            from atlas_vision.coverage_map import analysis
            await asyncio.sleep(20.)
            with suppress(Exception):
                await asyncio.get_running_loop().run_in_executor(perception.io, lambda: [analysis().camera_zones(c) for c in analysis().cameras])
        tasks.append(asyncio.create_task(warm_coverage()))
        if config.get('report_to_gateway', True) or token:
            tasks.append(asyncio.create_task(catalogue.run()))
        try:
            yield
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            process = state['browser']
            if process is not None and process.poll() is None:
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, 15)
            await perception.stop()

    app = FastAPI(title='ATLAS perception', version='3.0', lifespan=lifespan)
    app.state.perception, app.state.catalogue = perception, catalogue
    app.add_middleware(CORSMiddleware, allow_origins=list(config['allowed_origins']), allow_methods=['GET', 'POST'],
                       allow_headers=['Content-Type'], allow_credentials=True)
    view, admin = access.require('cameras.read'), access.require('perception.config')

    def source_or_404(source_id):
        if source_id not in perception.specs:
            raise HTTPException(404, f'unknown source {source_id}')
        return perception.specs[source_id]

    @app.get('/api/v1/perception/health')
    async def health():
        """Liveness/readiness: 200 once the model is loaded and (for rendered sources) the worker is connected."""
        rendered = any(s.kind in ('sim_onboard', 'sim_fixed') for s in perception.specs.values())
        ready = perception.detector is not None and (not rendered or perception.channel.connected)
        groups = {}
        for s in perception.specs.values():
            groups[s.group] = groups.get(s.group, 0)+1
        body = {'ready': ready, 'worker': perception.channel.connected, 'inference_error': perception.inference_error,
                'sources': len(perception.specs), 'registered': groups, 'gateway_sync': catalogue.state['gateway'],
                'profile': perception.profile.name if perception.profile else None,
                'inference_sources': {sid: perception.inference_state(sid)[0] for sid in sorted(perception.specs)
                                      if perception.inference_state(sid)[0] != 'disabled'},
                'gateway_sync_error': catalogue.state['last_error'], 'worker_launch_error': state.get('error'),
                'worker_restarts': state['restarts'], 'worker_stalls': state.get('stalls', 0),
                'uptime_s': round(time.time()-state['started'], 1)}
        return Response(json.dumps(body), status_code=200 if ready else 503, media_type='application/json')

    @app.get('/api/v1/perception/status')
    async def status(perms=Depends(view)):
        return {**perception.status(), 'worker_restarts': state['restarts'], 'worker_launch_error': state.get('error'),
                'gateway': config['gateway'], 'catalogue': catalogue.state}

    @app.get('/api/v1/perception/sources')
    async def sources(perms=Depends(view)):
        return perception.sources_status()

    @app.get('/api/v1/perception/sources/{source_id}')
    async def source(source_id: str, perms=Depends(view)):
        source_or_404(source_id)
        return perception.source_public(source_id)

    @app.post('/api/v1/perception/sources/{source_id}/settings')
    async def settings(source_id: str, body: SettingsRequest, perms=Depends(admin)):
        """Apply settings now. ``persisted`` (the Gateway's push after storing them, with their version) replaces
        the stored settings of this source; otherwise the change is a runtime override, lost on restart (operators
        change settings through the Gateway: PUT /api/v1/config/sources/{id}/settings)."""
        source_or_404(source_id)
        try:
            validate_settings(body.settings)
            if body.reset:
                perception.clear_override(source_id)
            if body.version is not None:
                if perception.pinned is None:
                    perception.apply_persisted(source_id, body.settings, body.version, body.active)
            elif body.settings:
                perception.set_override(source_id, body.settings)
        except SettingsError as error:
            raise HTTPException(422, str(error)) from error
        return perception.source_public(source_id)

    @app.post('/api/v1/perception/sources/{source_id}/{action}')
    async def toggle(source_id: str, action: str, perms=Depends(admin)):
        """enable / disable: INFERENCE of the source (runtime override; the camera stays registered and viewable);
        fail / restore (fault injection: the source behaves as a disconnected camera; only in development or
        scenario runs)."""
        if source_id not in perception.specs or action not in ('enable', 'disable', 'fail', 'restore'):
            raise HTTPException(404, 'unknown source or action')
        if action in ('fail', 'restore'):
            if not fault_injection_allowed():
                raise HTTPException(403, 'fault injection is disabled outside development and scenario runs')
            perception.sources[source_id].fault = 'camera disconnected' if action == 'fail' else None
            log.warning('fault injection: source %s %s', source_id, action)
            return {'source_id': source_id, 'fault': perception.sources[source_id].fault}
        perception.set_enabled(source_id, action == 'enable')
        return {'source_id': source_id, 'enabled': action == 'enable', 'inference_enabled': action == 'enable',
                'inference': perception.inference_public(source_id)}

    @app.get('/api/v1/perception/sources/{source_id}/frame.jpg')
    async def frame(source_id: str, perms=Depends(view)):
        data, seq = perception.annotated(source_id)
        if data is None:
            raise HTTPException(404, 'no processed frame yet')
        return Response(data, media_type='image/jpeg', headers={'X-Frame-Seq': str(seq), 'Cache-Control': 'no-store'})

    @app.get('/api/v1/perception/sources/{source_id}/thumbnail.jpg')
    async def thumbnail(source_id: str, perms=Depends(view)):
        """Small raw image of the newest frame of the source (catalogue cards); X-Frame-Age-S says how old it is."""
        source_or_404(source_id)
        item = perception.thumbnails.get(source_id)
        if item is None:
            raise HTTPException(404, 'no frame of this source yet')
        return Response(item[0], media_type='image/jpeg', headers={'X-Frame-Age-S': f'{time.time()-item[1]:.2f}', 'Cache-Control': 'no-store'})

    @app.get('/api/v1/perception/coverage')
    async def coverage(perms=Depends(view)):
        """Ground-plane coverage of the fixed cameras (geometric visibility and the detector's validated range),
        per-zone classification, and the current footprint of each onboard camera with a recent frame."""
        from atlas_vision.coverage_map import coverage_payload
        return await asyncio.get_running_loop().run_in_executor(perception.io, coverage_payload, perception)

    @app.get('/api/v1/perception/profiles')
    async def profiles(perms=Depends(view)):
        return {'active': None if profile is None else profile.name,
                'profiles': {k: {'description': v.description, 'max_inference_fps': v.max_inference_fps, 'min_fps': v.min_fps,
                                 'defaults': v.defaults, 'sources': v.sources} for k, v in config.get('_profiles', {}).items()}}

    @app.post('/api/v1/perception/config')
    async def configure(body: ConfigRequest, perms=Depends(admin)):
        if body.model_path is not None:
            try:
                async with perception.model_lock:
                    await asyncio.get_running_loop().run_in_executor(perception.executor, perception.detector.load, body.model_path)
            except (FileNotFoundError, ValueError) as error:
                raise HTTPException(409, f'model not loaded: {error}') from error
        if body.confidence_threshold is not None:
            perception.detector.confidence = body.confidence_threshold
        if body.max_inference_fps_per_robot is not None:
            for sid, s in perception.specs.items():
                if s.kind == 'sim_onboard':
                    perception.set_override(sid, {'inference_fps': body.max_inference_fps_per_robot})
        if body.enabled is not None:
            perception.enabled = body.enabled
            perception.reschedule()
        return perception.status()

    @app.post('/api/v1/perception/model')
    async def activate(body: ModelRequest, perms=Depends(admin)):
        """Load a registered checkpoint (checksum verified); the previous model stays for rollback.
        A failed load keeps the current model running."""
        try:
            async with perception.model_lock:
                await asyncio.get_running_loop().run_in_executor(perception.executor, perception.detector.load, body.checkpoint_path, body.sha256)
        except (FileNotFoundError, ValueError) as error:
            raise HTTPException(409, f'model not activated (current model kept): {error}') from error
        return {'active': perception.detector.identity, 'model_id': body.model_id}

    @app.post('/api/v1/perception/model/rollback')
    async def rollback(perms=Depends(admin)):
        try:
            async with perception.model_lock:
                perception.detector.rollback()
        except ValueError as error:
            raise HTTPException(409, str(error)) from error
        return {'active': perception.detector.identity}

    @app.get('/api/v1/perception/models')
    async def models(perms=Depends(view)):
        root = VISION/'runs/results'
        runs = sorted(root.glob('*/checkpoints/*.pt')) if root.is_dir() else []
        return {'current': perception.detector.identity, 'available': [str(p.relative_to(VISION)) for p in runs]}

    @app.get('/api/v1/perception/metrics')
    async def metrics():
        from prometheus_client import CollectorRegistry, Gauge, generate_latest, CONTENT_TYPE_LATEST
        r = CollectorRegistry()
        g = {k: Gauge(f'atlas_perception_{k}', d, ['source'], registry=r) for k, d in (
            ('fps', 'Processed frames per second'), ('latency_p95_ms', 'Capture→published p95 (ms)'),
            ('inference_p95_ms', 'Model inference p95 (ms)'), ('frames', 'Frames processed'), ('dropped_stale', 'Stale frames dropped'),
            ('online', 'Source online (1)'), ('state_age_p95_ms', 'World state → detection p95 (ms)'),
            ('inference_running', 'Inference running on the source (1)'), ('scheduled_fps', 'Inference rate granted by the scheduler'),
            ('viewers', 'Browser viewers of the source'))}
        for s in perception.sources_status():
            p = s['processing']
            g['fps'].labels(s['id']).set(p['fps'])
            g['frames'].labels(s['id']).set(p['frames'])
            g['dropped_stale'].labels(s['id']).set(p['dropped_stale'])
            g['online'].labels(s['id']).set(1 if s['status'] == 'online' else 0)
            g['inference_running'].labels(s['id']).set(1 if s['inference_running'] else 0)
            g['scheduled_fps'].labels(s['id']).set(s['inference']['scheduled_fps'])
            g['viewers'].labels(s['id']).set(s['clients'])
            for k, key in (('latency_p95_ms', 'latency_ms_p95'), ('inference_p95_ms', 'inference_ms_p95'), ('state_age_p95_ms', 'state_to_detection_ms_p95')):
                if p.get(key) is not None:
                    g[k].labels(s['id']).set(p[key])
        Gauge('atlas_perception_inference_available', 'Model inference available', registry=r).set(0 if perception.inference_error else 1)
        Gauge('atlas_perception_registered_sources', 'Registered sources', registry=r).set(len(perception.specs))
        Gauge('atlas_perception_model_queue', 'Frames waiting for the model', registry=r).set(perception.model_waiting)
        return Response(generate_latest(r), media_type=CONTENT_TYPE_LATEST)

    @app.websocket('/ws/v1/perception')
    async def stream(socket: WebSocket, source_id: str | None = None, robot_id: str | None = None, quality: str = 'auto',
                     fps: float | None = None, inference: str | None = None):
        """Frames of one source (``source_id``, or ``robot_id`` = that AMR's onboard camera: the Phase 7 contract).
        ``quality`` low|medium|high|auto, ``fps`` cap for this viewer, ``inference=on``: run the model while this
        viewer watches (no configuration change; ends with the connection)."""
        perms = access.permissions(socket.headers, socket.cookies, socket.query_params)
        if '*' not in perms and 'cameras.read' not in perms:
            await socket.close(code=4401)
            return
        sid = source_id or (f'onboard:{robot_id}' if robot_id else None)
        await perception.serve_client(socket, sid, quality, fps, inference in ('on', '1', 'true'))

    mount_worker(app, perception.channel)
    return app


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=str(VISION/'configs/inference.yaml'))
    p.add_argument('--model', help='checkpoint (overrides model_path)')
    p.add_argument('--port', type=int)
    p.add_argument('--gateway')
    p.add_argument('--sources', help="pin the INFERENCE set (development, scenarios, experiments): comma-separated catalogue ids, "
                                     "'onboard', 'onboard:<robot>', 'none'. Every camera stays registered either way; "
                                     "without --sources the inference set comes from the profile and the operators' persisted settings.")
    p.add_argument('--profile', help='performance profile of configs/inference.yaml (low | standard | full)')
    p.add_argument('--robots', help="'all' | 'none' | comma-separated AMR ids (onboard cameras in the catalogue)")
    p.add_argument('--browser', choices=['auto', 'nvidia', 'gpu', 'headless'])
    p.add_argument('--no-ros', action='store_true')
    p.add_argument('--device', help="detector device: auto | cpu | cuda:0 (overrides the config)")
    a = p.parse_args()
    import uvicorn
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(name)s: %(message)s')
    config = yaml.safe_load(Path(a.config).read_text())
    config['sources_file'] = str(VISION/config.get('sources_file', 'configs/sources.yaml'))
    for key in ('port', 'gateway', 'browser', 'device'):
        if getattr(a, key):
            config[key] = getattr(a, key)
    if a.model:
        config['model_path'] = a.model
    if a.robots:
        config['robots'] = a.robots
    if a.no_ros:
        config['ros'] = {'enabled': False}
    profiles = load_profiles(config.get('profiles', {}))
    config['_profiles'] = profiles
    name = a.profile or os.environ.get('ATLAS_PERCEPTION_PROFILE') or config.get('profile', 'standard')
    if profiles and name not in profiles:
        sys.exit(f'unknown profile {name!r} (configs/inference.yaml: {", ".join(profiles)})')
    profile = profiles.get(name)
    token = os.environ.get('TWIN_SERVICE_TOKEN', '')
    niceness = int(config.get('nice', 10))
    if niceness:
        os.nice(niceness)
    robots = config.get('robots', 'all')
    # Registration never waits for the fleet (Bug 05: started together with the runtime, the service once read a
    # world state without AMRs and ran without onboard cameras for its whole life). The configured catalogue is
    # registered now; the Catalogue sync adds what the Gateway knows and the AMRs it discovers later.
    if a.sources:
        specs, pinned = select_specs(config, a.sources, [])
    else:
        specs, pinned = load_catalogue(config)[0], None
    specs = restrict_robots(specs, robots)
    if pinned is not None:
        pinned = [s for s in pinned if any(x.id == s for x in specs)]
    groups = {}
    for s in specs:
        groups.setdefault(s.group, []).append(s.id)
    print(f'perception catalogue {groups}; inference set: {"pinned " + str(pinned) if pinned is not None else "profile " + repr(name) + " + persisted settings"}; '
          f'http://{config["host"]}:{config["port"]} (gateway {config["gateway"]})', flush=True)
    uvicorn.run(create_app(config, specs, token, profile, pinned, robots), host=config['host'], port=config['port'],
                log_level='warning', ws_max_size=64*2**20)


if __name__ == '__main__':
    main()
