"""world-state v1.0: the backend-authoritative world for the LIVE ROS frontend.

Independent, explicitly versioned contract (JSON Schema and browser types are generated
from these models). Twin v1/v2 and the route contracts are unchanged. Every pose is in the
world frame (x east, y north, z up, metres, radians); map-frame data is converted through
the verified world → map registration or omitted.
"""
from typing import Annotated, Literal
from pydantic import AwareDatetime, Field
from ..state.models import Availability, Model, Number

Short = Annotated[str, Field(max_length=64)]
Point2 = tuple[Number, Number]
FieldState = Literal['free', 'warning', 'protective']
ObstacleKind = Literal['cone', 'box', 'pallet']


class Battery(Model):
    """Simulated battery of an AMR (lite engine model, simulation time; not a physical specification)."""
    percent: Number = Field(ge=0, le=100)
    charging: bool
    energy_wh: Number = Field(ge=0)
    capacity_wh: Number = Field(gt=0)
    remaining_s: Number | None = Field(default=None, ge=0)
    level: Literal['ok', 'low', 'critical']
    sim_time: Number


class WorldEntity(Model):
    id: Short
    type: Literal['amr', 'human', 'forklift']
    x: Number
    y: Number
    z: Number
    yaw: Number
    vx: Number
    vy: Number
    wz: Number
    speed: Number
    state: Short
    activity: Short | None
    activity_progress: Number = Field(ge=0, le=1)
    carrying: bool
    look: Number
    field_state: FieldState
    field_length: Number = Field(ge=0)
    reason: Annotated[str, Field(max_length=128)] | None
    battery: Battery | None = None


class WorldObstacle(Model):
    id: Short
    kind: ObstacleKind
    origin: Literal['user']
    x: Number
    y: Number
    yaw: Number
    length: Number = Field(gt=0)
    width: Number = Field(gt=0)
    height: Number = Field(gt=0)


class WorldEvent(Model):
    seq: int = Field(ge=1)
    sim_time: Number
    kind: Short
    entity: Short
    other: Short
    detail: Annotated[str, Field(max_length=256)]
    x: Number
    y: Number


class Simulation(Model):
    backend: Literal['lite', 'gazebo', 'none']
    status: Literal['unknown', 'running', 'paused', 'stalled', 'offline']
    availability: Availability
    engine_session_id: Short | None
    sim_time: Number | None
    real_time_factor: Number | None
    target_real_time_factor: Number | None
    overruns: int = Field(ge=0)
    scene_sha256: Short | None
    age_seconds: Number | None


MissionStatus = Literal['pending', 'waiting', 'active', 'recovering', 'succeeded', 'failed', 'canceled', 'rejected', 'blocked']


class MissionRoute(Model):
    """Operational route of a graph mission (world frame), chosen on the campus graph and executed by
    Nav2 NavigateThroughPoses. ``revision`` grows with every different route of the mission;
    ``reason`` says why the current one was planned (initial dispatch, resume after a hold, a known
    obstacle closing a lane, a Nav2 failure); ``closed_connections`` / ``blocking_obstacles`` are the
    lanes excluded because known obstacles leave them too narrow."""
    id: Short
    revision: int = Field(ge=1)
    algorithm: Literal['astar', 'dijkstra']
    graph_version: Short
    reason: Literal['initial', 'resume', 'obstacle', 'navigation_failed', 'visual_occupancy', 'manual']
    corridors: tuple[Short, ...] = Field(max_length=64)
    narrow_corridors: tuple[Short, ...] = Field(max_length=64)
    path: tuple[Point2, ...] = Field(max_length=256)
    waypoints: tuple[tuple[Number, Number, Number], ...] = Field(max_length=64)
    distance_m: Number = Field(ge=0)
    planning_ms: Number = Field(ge=0)
    waypoints_remaining: int | None = Field(default=None, ge=0)
    replans: int = Field(default=0, ge=0)
    closed_connections: tuple[Short, ...] = Field(default=(), max_length=64)
    blocking_obstacles: tuple[Short, ...] = Field(default=(), max_length=64)
    restriction_sources: tuple[Literal['SIMULATION_OBSTACLE', 'VISUAL_OCCUPANCY', 'MANUAL_RESTRICTION'], ...] = Field(default=(), max_length=3)
    previous_path: tuple[Point2, ...] = Field(default=(), max_length=256)


class Mission(Model):
    """One robot's mission. ``waiting``: accepted but held by fleet coordination (no Nav2 goal running):
    queued for its station, before a narrow corridor another AMR is using, yielding to another AMR or
    forklift, or held while a person stops it and makes room (``waiting_for`` / ``waiting_on`` /
    ``blocking_robot`` / ``queue_position`` say which).
    ``recovering``: Nav2 recovery behaviours under way. ``blocked``: stopped by the coordinator after a
    persistent conflict it could not resolve safely (intervention needed; the robot did not arrive), or
    no safe operational route exists (``detail`` says why). ``strategy``: ``graph`` (default) routes
    through the campus graph (``route``); ``direct`` sends the destination to Nav2 NavigateToPose."""
    id: Short
    robot_id: Short
    destination: Short
    strategy: Literal['direct', 'graph']
    status: MissionStatus
    detail: Annotated[str, Field(max_length=256)] | None
    goal: tuple[Number, Number, Number]
    distance_remaining_m: Number | None
    recoveries: int = Field(ge=0)
    created_at: AwareDatetime
    updated_at: AwareDatetime
    waiting_for: Literal['station', 'corridor', 'robot', 'person'] | None = None
    waiting_on: Short | None = None
    blocking_robot: Short | None = None
    queue_position: int | None = Field(default=None, ge=1)
    yields: int = Field(default=0, ge=0)
    route: MissionRoute | None = None


class StationReservation(Model):
    """A station as a single-capacity resource: the robot whose mission to it is under way, robots
    physically inside its occupancy disc, and the FIFO queue of waiting missions."""
    id: Short
    owner: Short | None
    occupants: tuple[Short, ...] = Field(max_length=16)
    queue: tuple[Short, ...] = Field(max_length=16)


class CorridorReservation(Model):
    """A capacity-1 corridor: the robot cleared to drive through it, robots inside, robots held before it."""
    id: Short
    claimed_by: Short | None
    occupants: tuple[Short, ...] = Field(max_length=16)
    waiting: tuple[Short, ...] = Field(max_length=16)


class RobotNavigation(Model):
    id: Short
    interlock: Annotated[str, Field(max_length=256)] | None
    interlock_ready: bool
    interlock_availability: Availability
    path: tuple[Point2, ...] = Field(max_length=256)
    path_age_seconds: Number | None
    path_frame: Literal['world']
    path_omitted_reason: Annotated[str, Field(max_length=128)] | None
    mission: Mission | None
    navigation_stack: Literal['active', 'starting', 'recovering', 'failed'] | None = None   # nav_watchdog (lite runtime)
    navigation_stack_detail: Annotated[str, Field(max_length=200)] | None = None


class Connection(Model):
    gateway: Literal['online']
    ros: Availability
    simulation: Availability
    navigation: Availability
    registration: Literal['verified', 'missing']


ZoneStateName = Literal['UNKNOWN', 'FREE', 'OCCUPIED', 'TEMPORARILY_BLOCKED', 'BLOCKED', 'STALE']


class ZoneOccupancy(Model):
    """Occupancy of a monitored zone (corridor segment or station disc) from camera observations; zones never
    observed (UNKNOWN) are omitted and counted in ``OccupancyView.unknown_zones``."""
    id: Short
    state: ZoneStateName
    reason: Annotated[str, Field(max_length=128)] | None
    objects: tuple[Short, ...] = Field(max_length=16)
    sources: tuple[Short, ...] = Field(max_length=8)
    confidence: Number | None
    since: Number | None
    age_s: Number | None
    available_width_m: Number | None
    occupied_s: Number | None
    # Largest fraction of the zone one current source sees (lower bound of all sources together); partial_coverage:
    # below the full-coverage threshold, so FREE describes only the visible part of the zone (blind spots).
    coverage: Number | None = Field(default=None, ge=0, le=1)
    partial_coverage: bool = False


class ObservedObject(Model):
    """A world object fused from camera tracks: estimated floor position (not ground truth) with its uncertainty."""
    id: Short
    class_name: Literal['person', 'forklift', 'amr', 'pallet', 'box', 'cone']
    x: Number
    y: Number
    sigma_m: Number = Field(ge=0)
    confidence: Number = Field(ge=0, le=1)
    sources: tuple[Short, ...] = Field(max_length=8)
    tracks: int = Field(ge=0)
    association: Literal['single_source', 'multi_source']
    stationary_s: Number | None
    age_s: Number | None
    zones: tuple[Short, ...] = Field(max_length=4)
    blocking: bool
    telemetry_robot: Short | None
    footprint: tuple[Number, Number]
    # Capture wall time (Unix s, perception host clock) of the newest observation fused into this object; with the
    # receiving client's clock it measures observation → frontend latency (same host or NTP-synchronised hosts).
    observed_wall: Number | None = None


class PerceptionSourceView(Model):
    id: Short
    kind: Short
    status: Literal['online', 'stale', 'offline', 'error', 'unknown']
    fps: Number | None
    age_s: Number | None
    calibration: Literal['valid', 'invalid', 'missing']
    calibration_version: Short | None
    model_version: Annotated[str, Field(max_length=128)] | None


class OccupancyView(Model):
    mode: Literal['telemetry', 'visual', 'combined']
    clock: Literal['sim', 'wall']
    zones: tuple[ZoneOccupancy, ...] = Field(max_length=256)
    objects: tuple[ObservedObject, ...] = Field(max_length=64)
    unknown_zones: int = Field(ge=0)
    sources: tuple[PerceptionSourceView, ...] = Field(max_length=32)
    perception: Availability


class RestrictionView(Model):
    id: Annotated[str, Field(max_length=128)]
    connection: Annotated[str, Field(max_length=96)]
    source: Literal['STATIC_MAP', 'SIMULATION_OBSTACLE', 'VISUAL_OCCUPANCY', 'MANUAL_RESTRICTION', 'TEMPORARY_TRAFFIC']
    reason: Annotated[str, Field(max_length=256)]
    confidence: Number | None
    status: Literal['ACTIVE', 'EXPIRED', 'CLEARED']
    created_wall: Number
    confirmed_wall: Number
    expires_wall: Number | None
    blocking: tuple[Short, ...] = Field(max_length=8)
    zones: tuple[Short, ...] = Field(max_length=8)
    path: tuple[Point2, ...] = Field(default=(), max_length=64)


class AlertSummary(Model):
    open: int = Field(ge=0)
    acknowledged: int = Field(ge=0)
    critical: int = Field(ge=0)
    latest: tuple[tuple[Short, Literal['INFO', 'WARNING', 'CRITICAL'], Annotated[str, Field(max_length=160)]], ...] = Field(max_length=5)


class Storage(Model):
    database: Availability
    object_store: Availability
    dropped_writes: int = Field(ge=0)


class WorldState(Model):
    protocol_version: Literal['1.0'] = '1.0'
    message_type: Literal['world_state'] = 'world_state'
    session_id: Short
    sequence: int = Field(ge=1)
    timestamp: AwareDatetime
    server_wall_time: Number
    simulation: Simulation
    connection: Connection
    entities: tuple[WorldEntity, ...] = Field(max_length=256)
    robots: tuple[RobotNavigation, ...] = Field(max_length=16)
    obstacles: tuple[WorldObstacle, ...] = Field(max_length=256)
    events: tuple[WorldEvent, ...] = Field(max_length=50)
    stations: tuple[StationReservation, ...] = Field(default=(), max_length=64)
    corridors: tuple[CorridorReservation, ...] = Field(default=(), max_length=128)
    occupancy: OccupancyView | None = None
    restrictions: tuple[RestrictionView, ...] = Field(default=(), max_length=128)
    alerts: AlertSummary | None = None
    storage: Storage | None = None
    mode: Literal['LIVE', 'SCENARIO'] = 'LIVE'


class ObstacleRequest(Model):
    kind: ObstacleKind
    x: Number
    y: Number
    yaw: Number = 0.


class CommandResult(Model):
    protocol_version: Literal['1.0'] = '1.0'
    message_type: Literal['command_result'] = 'command_result'
    accepted: bool
    reason: Annotated[str, Field(max_length=256)] | None
    obstacle: WorldObstacle | None = None
    removed: int | None = None
    mission: Mission | None = None


class MissionRequest(Model):
    robot_id: Short = 'amr_01'
    destination: Short
    strategy: Literal['direct', 'graph'] = 'graph'
