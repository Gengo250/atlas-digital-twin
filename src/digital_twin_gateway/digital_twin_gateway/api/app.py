"""FastAPI lifespan owns ROS, snapshot publication and client cleanup."""
import asyncio
import logging
import json
from contextlib import asynccontextmanager, suppress
from pathlib import Path
from time import monotonic
from fastapi import FastAPI, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.middleware.gzip import GZipMiddleware
from ..config import Settings
from ..state.state_manager import StateManager
from ..world import registration as world_registration
from ..world.store import WorldStore
from .routes import router
from ..ops.api import router as ops_router
from ..ops.logging_setup import configure_logging
from ..ops.runtime import OpsRuntime
from ..ops.settings import OpsSettings
from .websocket import BroadcastHub


def default_path(package, relative):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        return Path(get_package_share_directory(package))/relative
    except PackageNotFoundError:
        return None


def scene_stations(path):
    """Station goal poses (world frame) from the campus scene file, keyed by id."""
    if path is None or not Path(path).is_file():
        return {}
    return {s['id']: s for s in json.loads(Path(path).read_text()).get('stations', ())}


def scene_corridors(path):
    """Navigation corridors with their capacity (fleet coordination of narrow passages)."""
    from ..world.traffic import Corridor
    if path is None or not Path(path).is_file():
        return ()
    return tuple(Corridor.from_scene(c) for c in json.loads(Path(path).read_text()).get('navigation', {}).get('corridors', ()))


def scene_vehicles(path):
    """Forklift collision boxes (length, width, centre offset) by id (fleet coordination)."""
    if path is None or not Path(path).is_file():
        return {}
    agents = json.loads(Path(path).read_text()).get('agents', {})
    return {f['id']: (float(f['length']), float(f['width']), float(f['centre_offset'])) for f in agents.get('forklifts', ())}


def mission_routing(scene_path, registration):
    """Graph routing for missions (campus graph verified against scene, map and registration), or
    (None, reason): graph missions are then refused with that reason; direct missions still work."""
    from ..world.routing import MissionRouting, RoutingUnavailable
    try:
        return MissionRouting(scene_path, registration), None
    except RoutingUnavailable as error:
        logging.warning(f'Graph mission routing unavailable: {error}')
        return None, str(error)


def create_app(settings=None, runtime_factory=None, manager=None, world=None, ops_settings=None, ops_runtime=None):
    settings = settings or Settings.from_env()
    ops_settings = ops_settings or OpsSettings.from_env()
    configure_logging()
    manager = manager or StateManager(settings)
    scene_path = Path(settings.world_scene_path) if settings.world_scene_path else \
        default_path('atlas_scene', 'config/atlas_campus.scene.json')
    if world is None:
        registration_path = settings.world_registration_path or \
            default_path('amr_navigation', 'maps/campus_registration.json')
        world = WorldStore(settings, world_registration.load(registration_path))
    world.stations = scene_stations(scene_path)
    world.corridors = scene_corridors(scene_path)
    world.vehicles = scene_vehicles(scene_path)
    world.routing, world.routing_error = mission_routing(scene_path, world.registration)
    ops = ops_runtime or OpsRuntime(settings, ops_settings, world, scene_path)
    if runtime_factory is None:
        from ..ros.node import RosRuntime
        runtime_factory = RosRuntime
    hub = BroadcastHub(settings)
    hub_v2 = BroadcastHub(settings, '2.0')
    hub_world = BroadcastHub(settings, '1.0')

    @asynccontextmanager
    async def lifespan(app):
        runtime = runtime_factory(manager, settings, world)
        tasks = []
        try:
            await asyncio.to_thread(ops.start)
            scenarios = getattr(app.state, 'scenarios', None)
            if scenarios is not None:
                await asyncio.to_thread(scenarios.startup)
            runtime.start()
            hub.publish(manager.publish().model_dump_json())
            hub_v2.publish(manager.snapshot(2).model_dump_json())
            app.state.world_latest = world.snapshot()
            hub_world.publish(app.state.world_latest.model_dump_json())

            async def publish():
                last = monotonic()
                period = 1 / settings.publication_hz
                while True:
                    await asyncio.sleep(period)
                    now = monotonic()
                    clients = len(hub.clients)+len(hub_v2.clients)+len(hub_world.clients)
                    snapshot = manager.publish(clients, 1 / (now-last))
                    hub.publish(snapshot.model_dump_json())
                    hub_v2.publish(manager.snapshot(2).model_dump_json())
                    last = now

            async def publish_world():
                # One snapshot and one serialization per tick, shared by every client.
                period = 1 / settings.world_publication_hz
                deadline = monotonic()
                while True:
                    deadline += period
                    await asyncio.sleep(max(0., deadline-monotonic()))
                    if monotonic()-deadline > period:
                        deadline = monotonic()
                    app.state.world_latest = world.snapshot()
                    hub_world.publish(app.state.world_latest.model_dump_json())
                    try:
                        ops.world_tick(app.state.world_latest)
                    except Exception:
                        logging.exception('operational world tick failed')

            async def coordinate():
                # Fleet coordination (stations, narrow corridors, conflicts): 2 Hz on the API loop,
                # decisions on simulation time; it only sends and cancels Nav2 goals.
                commands = getattr(runtime, 'commands', None)
                while True:
                    await asyncio.sleep(settings.coordination_period)
                    try:
                        if commands is not None and hasattr(commands, 'coordinate'):
                            await commands.coordinate()      # evaluates occupancy and restrictions too
                        else:
                            view = world.coordination_view()
                            if view is not None:
                                ops.evaluate(view[0], {e.id: (e.x, e.y) for e in view[1] if e.type == 'amr'})
                    except Exception:
                        logging.exception('fleet coordination step failed')

            async def maintenance():
                # Retention of media objects and old high-rate records (hourly, off the event loop).
                while True:
                    await asyncio.sleep(3600)
                    try:
                        await asyncio.to_thread(ops.maintenance)
                    except Exception:
                        logging.exception('operational maintenance failed')

            tasks = [asyncio.create_task(publish(), name='twin-publisher'),
                     asyncio.create_task(publish_world(), name='world-publisher'),
                     asyncio.create_task(coordinate(), name='fleet-coordination'),
                     asyncio.create_task(maintenance(), name='ops-maintenance')]
            app.state.runtime = runtime
            yield
        finally:
            for task in tasks:
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task
            await hub.close()
            await hub_v2.close()
            await hub_world.close()
            runtime.stop()
            scenarios = getattr(app.state, 'scenarios', None)
            if scenarios is not None:
                scenarios.shutdown()
            await asyncio.to_thread(ops.stop)

    app = FastAPI(title='Digital Twin Gateway', version='1.0', lifespan=lifespan)
    app.state.manager, app.state.hub = manager, hub
    app.state.hub_v2, app.state.hub_world, app.state.world = hub_v2, hub_world, world
    app.state.scene_path = scene_path
    app.state.ops, app.state.auth = ops, ops.auth
    if ops.db is not None and ops_settings.session_kind == 'live':
        from ..ops.scenarios import ScenarioService
        app.state.scenarios = ScenarioService(ops, settings)

    @app.middleware('http')
    async def observe(request: Request, call_next):
        started = monotonic()
        response = await call_next(request)
        route = request.scope.get('route')
        template = getattr(route, 'path', None) or 'unmatched'       # low-cardinality label: the route template
        ops.metrics.http_requests.labels(template, request.method, str(response.status_code)).inc()
        ops.metrics.http_latency.labels(template, request.method).observe(monotonic()-started)
        response.headers.setdefault('X-Content-Type-Options', 'nosniff')
        response.headers.setdefault('Referrer-Policy', 'same-origin')
        return response

    app.add_middleware(GZipMiddleware, minimum_size=4096)
    # Credentials (the HttpOnly session cookie) only for the explicitly configured origins; never '*'.
    app.add_middleware(CORSMiddleware, allow_origins=list(settings.allowed_origins),
                       allow_methods=['GET', 'POST', 'PUT', 'PATCH', 'DELETE'],
                       allow_headers=['Accept', 'Content-Type', 'Authorization'], allow_credentials=True)
    app.include_router(router)
    app.include_router(ops_router)
    return app
