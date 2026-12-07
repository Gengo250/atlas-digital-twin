#!/usr/bin/env python3
"""Live perception service: onboard and fixed industrial cameras of the lite twin, and physical sources.

    source /opt/ros/jazzy/setup.bash && source ../install/setup.bash     # optional: ROS topics
    .venv/bin/python scripts/serve_perception.py [--sources fixed:cam_06,onboard] [--model runs/results/<id>/checkpoints/best.pt]
        [--gateway http://127.0.0.1:8000] [--port 8100] [--robots all|none|amr_01,...]

Needs the Gateway (lite_twin / lite_navigation launch) and the built web bundle (camera.html). Starts its own
camera render worker (Chromium) and supervises it. The service token (TWIN_SERVICE_TOKEN) authenticates it to
the Gateway (observation batches, source status, the render worker's world-state subscription).
HTTP/WS on 127.0.0.1:8100 (browser requests carry the Gateway session cookie and are checked against the Gateway;
local services use the service token):
  WS   /ws/v1/perception?source_id=fixed:cam_06 (or ?robot_id=amr_02)   processed frames + detections + tracks
  GET  /api/v1/perception/status | /health | /sources | /metrics
  GET  /api/v1/perception/sources/{id}/frame.jpg     newest processed frame, annotated (alert evidence)
  POST /api/v1/perception/sources/{id}/enable|disable  (ADMIN or service: operations; a disabled source is not a failure)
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


def select_specs(config, selection, robots):
    """Source specs for --sources: ids from configs/sources.yaml, 'onboard' (every AMR), 'none'."""
    catalogue = {s.id: s for s in load_specs(yaml.safe_load(Path(config['sources_file']).read_text()).get('sources', []))}
    defaults = yaml.safe_load(Path(config['sources_file']).read_text()).get('defaults', {})
    out = []
    for item in [x.strip() for x in selection.split(',') if x.strip()]:
        if item == 'none':
            continue
        if item == 'onboard':
            out += [SourceSpec(id=f'onboard:{r}', kind='sim_onboard', robot_id=r, label=f'Câmera embarcada {r.upper()}',
                               fps=float(config.get('max_inference_fps_per_robot', defaults.get('onboard_fps', 3)))) for r in robots]
        elif item.startswith('onboard:'):
            r = item.split(':', 1)[1]
            out.append(SourceSpec(id=item, kind='sim_onboard', robot_id=r, label=f'Câmera embarcada {r.upper()}',
                                  fps=float(config.get('max_inference_fps_per_robot', 3))))
        elif item in catalogue:
            spec = catalogue[item]
            spec.enabled = True
            out.append(spec)
        else:
            raise SystemExit(f'unknown source {item!r} (configs/sources.yaml: {", ".join(catalogue)})')
    ids = [s.id for s in out]
    if len(ids) != len(set(ids)):
        raise SystemExit('duplicate sources selected')
    return out


def create_app(config, specs, token):
    perception = Perception(config, specs, token)
    access = Access(config['gateway'], token, os.environ.get('TWIN_AUTH_MODE', 'required'))
    state = {'browser': None, 'profile': None, 'restarts': 0, 'started': time.time()}

    async def supervise():
        """Start the camera worker once the server listens; restart it if it dies."""
        if not any(s.kind in ('sim_onboard', 'sim_fixed') for s in specs):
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
        while True:
            process = state['browser']
            if process is None or process.poll() is not None:
                if process is not None:
                    state['restarts'] += 1
                try:
                    log = VISION/'runs/perception_worker.log'
                    log.parent.mkdir(parents=True, exist_ok=True)
                    state['browser'], state['profile'] = launch_browser(f'http://127.0.0.1:{port}/camera.html?{query}', config['browser'], str(log))
                except Exception as error:      # keep supervising; the status endpoint shows the reason
                    state['error'] = f'camera worker not started: {error}'
                    print(state['error'], flush=True)
            await asyncio.sleep(2.)

    @asynccontextmanager
    async def lifespan(app):
        perception.start()
        supervisor = asyncio.create_task(supervise())
        try:
            yield
        finally:
            supervisor.cancel()
            with suppress(asyncio.CancelledError):
                await supervisor
            process = state['browser']
            if process is not None and process.poll() is None:
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, 15)
            await perception.stop()

    app = FastAPI(title='ATLAS perception', version='2.0', lifespan=lifespan)
    app.add_middleware(CORSMiddleware, allow_origins=list(config['allowed_origins']), allow_methods=['GET', 'POST'],
                       allow_headers=['Content-Type'], allow_credentials=True)
    view, admin = access.require('cameras.read'), access.require('perception.config')

    @app.get('/api/v1/perception/health')
    async def health():
        """Liveness/readiness: 200 once the model is loaded and (for rendered sources) the worker is connected."""
        rendered = any(s.kind in ('sim_onboard', 'sim_fixed') for s in specs)
        ready = perception.detector is not None and (not rendered or perception.channel.connected)
        body = {'ready': ready, 'worker': perception.channel.connected, 'inference_error': perception.inference_error,
                'sources': len(specs), 'uptime_s': round(time.time()-state['started'], 1)}
        return Response(json.dumps(body), status_code=200 if ready else 503, media_type='application/json')

    @app.get('/api/v1/perception/status')
    async def status(perms=Depends(view)):
        return {**perception.status(), 'worker_restarts': state['restarts'], 'worker_launch_error': state.get('error'),
                'gateway': config['gateway']}

    @app.get('/api/v1/perception/sources')
    async def sources(perms=Depends(view)):
        return perception.sources_status()

    @app.post('/api/v1/perception/sources/{source_id}/{action}')
    async def toggle(source_id: str, action: str, perms=Depends(admin)):
        """enable / disable (operator: a disabled source is not a failure), fail / restore (fault injection: the source
        behaves as a disconnected camera; only in development or scenario runs)."""
        if source_id not in perception.specs or action not in ('enable', 'disable', 'fail', 'restore'):
            raise HTTPException(404, 'unknown source or action')
        if action in ('fail', 'restore'):
            if not fault_injection_allowed():
                raise HTTPException(403, 'fault injection is disabled outside development and scenario runs')
            perception.sources[source_id].fault = 'camera disconnected' if action == 'fail' else None
            log.warning('fault injection: source %s %s', source_id, action)
            return {'source_id': source_id, 'fault': perception.sources[source_id].fault}
        perception.set_enabled(source_id, action == 'enable')
        return {'source_id': source_id, 'enabled': action == 'enable'}

    @app.get('/api/v1/perception/sources/{source_id}/frame.jpg')
    async def frame(source_id: str, perms=Depends(view)):
        data, seq = perception.annotated(source_id)
        if data is None:
            raise HTTPException(404, 'no processed frame yet')
        return Response(data, media_type='image/jpeg', headers={'X-Frame-Seq': str(seq), 'Cache-Control': 'no-store'})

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
            for s in perception.specs.values():
                if s.kind == 'sim_onboard':
                    s.fps = body.max_inference_fps_per_robot
        if body.enabled is not None:
            perception.enabled = body.enabled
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
            ('online', 'Source online (1)'), ('state_age_p95_ms', 'World state → detection p95 (ms)'))}
        for s in perception.sources_status():
            p = s['processing']
            g['fps'].labels(s['id']).set(p['fps'])
            g['frames'].labels(s['id']).set(p['frames'])
            g['dropped_stale'].labels(s['id']).set(p['dropped_stale'])
            g['online'].labels(s['id']).set(1 if s['status'] == 'online' else 0)
            for k, key in (('latency_p95_ms', 'latency_ms_p95'), ('inference_p95_ms', 'inference_ms_p95'), ('state_age_p95_ms', 'state_to_detection_ms_p95')):
                if p.get(key) is not None:
                    g[k].labels(s['id']).set(p[key])
        Gauge('atlas_perception_inference_available', 'Model inference available', registry=r).set(0 if perception.inference_error else 1)
        return Response(generate_latest(r), media_type=CONTENT_TYPE_LATEST)

    @app.websocket('/ws/v1/perception')
    async def stream(socket: WebSocket, source_id: str | None = None, robot_id: str | None = None):
        perms = access.permissions(socket.headers, socket.cookies, socket.query_params)
        if '*' not in perms and 'cameras.read' not in perms:
            await socket.close(code=4401)
            return
        await perception.serve_client(socket, source_id or f'onboard:{robot_id}')

    mount_worker(app, perception.channel)
    return app


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default=str(VISION/'configs/inference.yaml'))
    p.add_argument('--model', help='checkpoint (overrides model_path)')
    p.add_argument('--port', type=int)
    p.add_argument('--gateway')
    p.add_argument('--sources', help="comma-separated: ids of configs/sources.yaml, 'onboard', 'onboard:<robot>', 'none'")
    p.add_argument('--robots', help="'all' | 'none' | comma-separated AMR ids (onboard cameras)")
    p.add_argument('--browser', choices=['auto', 'nvidia', 'gpu', 'headless'])
    p.add_argument('--no-ros', action='store_true')
    p.add_argument('--device', help="detector device: auto | cpu | cuda:0 (overrides the config)")
    a = p.parse_args()
    import uvicorn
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
    token = os.environ.get('TWIN_SERVICE_TOKEN', '')
    niceness = int(config.get('nice', 10))
    if niceness:
        os.nice(niceness)
    deadline = time.monotonic()+60
    while True:
        try:
            world = gateway_get(config['gateway'], '/api/v1/world', token)
            break
        except OSError:
            if time.monotonic() > deadline:
                sys.exit(f"Gateway {config['gateway']} unreachable: start the lite twin first")
            time.sleep(1)
    available = [e['id'] for e in world['entities'] if e['type'] == 'amr']
    robots = [] if config['robots'] in ('none',) else available if config['robots'] in ('all', '', None) else \
        [r.strip() for r in str(config['robots']).split(',')]
    missing = set(robots)-set(available)
    if missing:
        sys.exit(f'robots {sorted(missing)} are not in the world state ({available})')
    selection = a.sources or config.get('sources', 'onboard')
    if not robots:
        selection = ','.join(x for x in selection.split(',') if not x.strip().startswith('onboard')) or 'none'
    specs = select_specs(config, selection, robots)
    print(f'perception for {[s.id for s in specs]} on http://{config["host"]}:{config["port"]} (gateway {config["gateway"]})', flush=True)
    uvicorn.run(create_app(config, specs, token), host=config['host'], port=config['port'], log_level='warning', ws_max_size=64*2**20)


if __name__ == '__main__':
    main()
