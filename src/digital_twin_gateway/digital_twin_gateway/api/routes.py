"""Versioned endpoints: read-only telemetry, plus validated world commands (obstacles, missions)."""
from fastapi import APIRouter, Depends, Request, Response, WebSocket, HTTPException
from fastapi.responses import FileResponse
from ..scene.models import WarehouseScene
from ..scene.adapter import load_scene
from ..state.models import Scenario
from ..state.models import ConnectionStatus, TwinState, TwinStateV2
from ..state.models import NavigationStatus, RouteGraph, RouteStatus
from ..routes import graph_path, load_route_graph
from ..world.models import CommandResult, MissionRequest, ObstacleRequest, WorldState
from ..ops.auth import Principal, client_ip, require, websocket_principal

# Every route declares its permission (ops/auth.py); /api/v1/health stays public (liveness).
router = APIRouter()
VIEW = [Depends(require('view'))]


async def guarded(socket, hub):
    principal = await websocket_principal(socket, 'view')
    if principal is None:
        await socket.close(code=4401)
        return
    await hub.serve(socket)


def audit(request, principal, action, target, result, detail=None):
    ops = getattr(request.app.state, 'ops', None)
    if ops is not None:
        ops.audit.record(principal.id, principal.username, action, 'command', target, 'success' if result.accepted else 'rejected',
                         {**(detail or {}), 'reason': result.reason}, ip=client_ip(request))


@router.get('/api/v1/navigation', response_model=NavigationStatus, dependencies=VIEW)
async def navigation(request: Request):
    return request.app.state.manager.navigation_snapshot()


@router.get('/api/v1/routes/graph', response_model=RouteGraph, dependencies=VIEW)
def route_graph(request: Request):
    try:
        return load_route_graph(graph_path(request.app.state.manager.settings.route_graph_path))
    except (ValueError, OSError, KeyError) as exc:
        raise HTTPException(503, 'Route graph unavailable; build and install amr_route_planner') from exc


@router.get('/api/v1/routes/status', response_model=RouteStatus, dependencies=VIEW)
async def route_status(request: Request):
    return request.app.state.manager.route_snapshot()


@router.get('/api/v1/health')
async def health():
    return {'gateway': 'online', 'protocol_version': '1.0'}


@router.get('/api/v1/status', response_model=ConnectionStatus, dependencies=VIEW)
async def status(request: Request):
    snapshot = request.app.state.manager.snapshot()
    hubs = (request.app.state.hub, request.app.state.hub_v2, request.app.state.hub_world)
    return snapshot.connection.model_copy(update={'active_websocket_clients': sum(len(h.clients) for h in hubs)})


@router.get('/api/v1/state', response_model=TwinState, dependencies=VIEW)
async def state(request: Request):
    return request.app.state.manager.snapshot()


@router.websocket('/ws/v1/twin')
async def twin(socket: WebSocket):
    await guarded(socket, socket.app.state.hub)


@router.get('/api/v1/scene', response_model=WarehouseScene, dependencies=VIEW)
def scene(request: Request, scenario: Scenario | None = None):
    configured = request.app.state.manager.snapshot().world.scenario
    try:
        return load_scene(scenario or configured or 'normal', configured)
    except (ValueError, OSError, KeyError) as exc:
        raise HTTPException(503, 'Scene sources invalid; regenerate warehouse assets') from exc


@router.get('/api/v2/state', response_model=TwinStateV2, dependencies=VIEW)
async def state_v2(request: Request):
    return request.app.state.manager.snapshot(2)


@router.websocket('/ws/v2/twin')
async def twin_v2(socket: WebSocket):
    await guarded(socket, socket.app.state.hub_v2)


# ---------------------------------------------------------------- world-state v1 (LIVE frontend)
@router.get('/api/v1/world', response_model=WorldState, dependencies=VIEW)
async def world(request: Request):
    return request.app.state.world_latest


@router.websocket('/ws/v1/world')
async def world_socket(socket: WebSocket):
    await guarded(socket, socket.app.state.hub_world)


@router.get('/api/v1/world/scene', dependencies=VIEW)
def world_scene(request: Request):
    """The compiled campus scene, byte-identical to what the engine loaded (hash inside)."""
    path = request.app.state.scene_path
    if path is None or not path.is_file():
        raise HTTPException(503, 'Campus scene not installed; build atlas_scene')
    return FileResponse(path, media_type='application/json')


def commands(request: Request):
    runtime = getattr(request.app.state, 'runtime', None)
    command = getattr(runtime, 'commands', None)
    if command is None:
        raise HTTPException(503, 'Commands unavailable: ROS or the lite engine interfaces are not running')
    return command


def result(response: Response, value: CommandResult, created=False):
    # A rejection is a valid answer from the backend, not a transport error.
    response.status_code = (201 if created else 200) if value.accepted else 409
    return value


@router.post('/api/v1/obstacles', response_model=CommandResult)
async def add_obstacle(body: ObstacleRequest, request: Request, response: Response,
                       principal: Principal = Depends(require('obstacle.write'))):
    value = await commands(request).add_obstacle(body)
    audit(request, principal, 'obstacle_add', body.kind, value, {'x': body.x, 'y': body.y})
    return result(response, value, created=True)


@router.delete('/api/v1/obstacles/{identifier}', response_model=CommandResult)
async def remove_obstacle(identifier: str, request: Request, response: Response,
                          principal: Principal = Depends(require('obstacle.write'))):
    if not identifier or len(identifier) > 64:
        raise HTTPException(422, 'invalid obstacle id')
    value = await commands(request).remove_obstacle(identifier)
    audit(request, principal, 'obstacle_remove', identifier, value)
    return result(response, value)


@router.delete('/api/v1/obstacles', response_model=CommandResult)
async def clear_obstacles(request: Request, response: Response, principal: Principal = Depends(require('obstacle.write'))):
    value = await commands(request).remove_obstacle('')
    audit(request, principal, 'obstacle_clear', '*', value)
    return result(response, value)


@router.post('/api/v1/missions', response_model=CommandResult)
async def start_mission(body: MissionRequest, request: Request, response: Response,
                        principal: Principal = Depends(require('mission.write'))):
    value = await commands(request).start_mission(body)
    audit(request, principal, 'mission_start', body.robot_id, value, {'destination': body.destination})
    return result(response, value, created=True)


@router.delete('/api/v1/missions/{robot_id}', response_model=CommandResult)
async def cancel_mission(robot_id: str, request: Request, response: Response,
                         principal: Principal = Depends(require('mission.write'))):
    value = await commands(request).cancel_mission(robot_id)
    audit(request, principal, 'mission_cancel', robot_id, value)
    return result(response, value)
