/* Generated from shared/schemas. Run npm run generate:types. */

export type ProtocolVersion = "1.0";
export type MessageType = "world_state";
export type SessionId = string;
export type Sequence = number;
export type Timestamp = string;
export type ServerWallTime = number;
export type Backend = "lite" | "gazebo" | "none";
export type Status = "unknown" | "running" | "paused" | "stalled" | "offline";
export type Availability = "unknown" | "offline" | "stale" | "online";
export type EngineSessionId = string | null;
export type SimTime = number | null;
export type RealTimeFactor = number | null;
export type TargetRealTimeFactor = number | null;
export type Overruns = number;
export type SceneSha256 = string | null;
export type AgeSeconds = number | null;
export type Gateway = "online";
export type Ros = "unknown" | "offline" | "stale" | "online";
export type Simulation1 = "unknown" | "offline" | "stale" | "online";
export type Navigation = "unknown" | "offline" | "stale" | "online";
export type Registration = "verified" | "missing";
export type Id = string;
export type Type = "amr" | "human" | "forklift";
export type X = number;
export type Y = number;
export type Z = number;
export type Yaw = number;
export type Vx = number;
export type Vy = number;
export type Wz = number;
export type Speed = number;
export type State = string;
export type Activity = string | null;
export type ActivityProgress = number;
export type Carrying = boolean;
export type Look = number;
export type FieldState = "free" | "warning" | "protective";
export type FieldLength = number;
export type Reason = string | null;
export type Percent = number;
export type Charging = boolean;
export type EnergyWh = number;
export type CapacityWh = number;
export type RemainingS = number | null;
export type Level = "ok" | "low" | "critical";
export type SimTime1 = number;
/**
 * @maxItems 256
 */
export type Entities = WorldEntity[];
/**
 * @maxItems 16
 */
export type Robots =
  | []
  | [RobotNavigation]
  | [RobotNavigation, RobotNavigation]
  | [RobotNavigation, RobotNavigation, RobotNavigation]
  | [RobotNavigation, RobotNavigation, RobotNavigation, RobotNavigation]
  | [RobotNavigation, RobotNavigation, RobotNavigation, RobotNavigation, RobotNavigation]
  | [RobotNavigation, RobotNavigation, RobotNavigation, RobotNavigation, RobotNavigation, RobotNavigation]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ]
  | [
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation,
      RobotNavigation
    ];
export type Id1 = string;
export type Interlock = string | null;
export type InterlockReady = boolean;
export type InterlockAvailability = "unknown" | "offline" | "stale" | "online";
/**
 * @maxItems 256
 */
export type Path = [number, number][];
export type PathAgeSeconds = number | null;
export type PathFrame = "world";
export type PathOmittedReason = string | null;
export type Id2 = string;
export type RobotId = string;
export type Destination = string;
export type Strategy = "direct" | "graph";
export type Status1 =
  "pending" | "waiting" | "active" | "recovering" | "succeeded" | "failed" | "canceled" | "rejected" | "blocked";
export type Detail = string | null;
/**
 * @minItems 3
 * @maxItems 3
 */
export type Goal = [number, number, number];
export type DistanceRemainingM = number | null;
export type Recoveries = number;
export type CreatedAt = string;
export type UpdatedAt = string;
export type WaitingFor = ("station" | "corridor" | "robot" | "person") | null;
export type WaitingOn = string | null;
export type BlockingRobot = string | null;
export type QueuePosition = number | null;
export type Yields = number;
export type Id3 = string;
export type Revision = number;
export type Algorithm = "astar" | "dijkstra";
export type GraphVersion = string;
export type Reason1 = "initial" | "resume" | "obstacle" | "navigation_failed" | "visual_occupancy" | "manual";
/**
 * @maxItems 64
 */
export type Corridors = string[];
/**
 * @maxItems 64
 */
export type NarrowCorridors = string[];
/**
 * @maxItems 256
 */
export type Path1 = [number, number][];
/**
 * @maxItems 64
 */
export type Waypoints = [number, number, number][];
export type DistanceM = number;
export type PlanningMs = number;
export type WaypointsRemaining = number | null;
export type Replans = number;
/**
 * @maxItems 64
 */
export type ClosedConnections = string[];
/**
 * @maxItems 64
 */
export type BlockingObstacles = string[];
/**
 * @maxItems 3
 */
export type RestrictionSources =
  | []
  | ["SIMULATION_OBSTACLE" | "VISUAL_OCCUPANCY" | "MANUAL_RESTRICTION"]
  | [
      "SIMULATION_OBSTACLE" | "VISUAL_OCCUPANCY" | "MANUAL_RESTRICTION",
      "SIMULATION_OBSTACLE" | "VISUAL_OCCUPANCY" | "MANUAL_RESTRICTION"
    ]
  | [
      "SIMULATION_OBSTACLE" | "VISUAL_OCCUPANCY" | "MANUAL_RESTRICTION",
      "SIMULATION_OBSTACLE" | "VISUAL_OCCUPANCY" | "MANUAL_RESTRICTION",
      "SIMULATION_OBSTACLE" | "VISUAL_OCCUPANCY" | "MANUAL_RESTRICTION"
    ];
/**
 * @maxItems 256
 */
export type PreviousPath = [number, number][];
export type NavigationStack = ("active" | "starting" | "recovering" | "failed") | null;
export type NavigationStackDetail = string | null;
export type Id4 = string;
export type Kind = "cone" | "box" | "pallet";
export type Origin = "user";
export type X1 = number;
export type Y1 = number;
export type Yaw1 = number;
export type Length = number;
export type Width = number;
export type Height = number;
/**
 * @maxItems 256
 */
export type Obstacles = WorldObstacle[];
export type Seq = number;
export type SimTime2 = number;
export type Kind1 = string;
export type Entity = string;
export type Other = string;
export type Detail1 = string;
export type X2 = number;
export type Y2 = number;
/**
 * @maxItems 50
 */
export type Events = WorldEvent[];
export type Id5 = string;
export type Owner = string | null;
/**
 * @maxItems 16
 */
export type Occupants =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ];
/**
 * @maxItems 16
 */
export type Queue =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ];
/**
 * @maxItems 64
 */
export type Stations = StationReservation[];
export type Id6 = string;
export type ClaimedBy = string | null;
/**
 * @maxItems 16
 */
export type Occupants1 =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ];
/**
 * @maxItems 16
 */
export type Waiting =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ];
/**
 * @maxItems 128
 */
export type Corridors1 = CorridorReservation[];
export type Mode = "telemetry" | "visual" | "combined";
export type Clock = "sim" | "wall";
export type Id7 = string;
export type State1 = "UNKNOWN" | "FREE" | "OCCUPIED" | "TEMPORARILY_BLOCKED" | "BLOCKED" | "STALE";
export type Reason2 = string | null;
/**
 * @maxItems 16
 */
export type Objects =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string, string, string, string, string, string, string]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ]
  | [
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string,
      string
    ];
/**
 * @maxItems 8
 */
export type Sources =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string];
export type Confidence = number | null;
export type Since = number | null;
export type AgeS = number | null;
export type AvailableWidthM = number | null;
export type OccupiedS = number | null;
export type Coverage = number | null;
export type PartialCoverage = boolean;
/**
 * @maxItems 256
 */
export type Zones = ZoneOccupancy[];
export type Id8 = string;
export type ClassName = "person" | "forklift" | "amr" | "pallet" | "box" | "cone";
export type X3 = number;
export type Y3 = number;
export type SigmaM = number;
export type Confidence1 = number;
/**
 * @maxItems 8
 */
export type Sources1 =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string];
export type Tracks = number;
export type Association = "single_source" | "multi_source";
export type StationaryS = number | null;
export type AgeS1 = number | null;
/**
 * @maxItems 4
 */
export type Zones1 = [] | [string] | [string, string] | [string, string, string] | [string, string, string, string];
export type Blocking = boolean;
export type TelemetryRobot = string | null;
/**
 * @minItems 2
 * @maxItems 2
 */
export type Footprint = [number, number];
export type ObservedWall = number | null;
/**
 * @maxItems 64
 */
export type Objects1 = ObservedObject[];
export type UnknownZones = number;
export type Id9 = string;
export type Kind2 = string;
export type Status2 = "online" | "stale" | "offline" | "error" | "unknown";
export type Fps = number | null;
export type AgeS2 = number | null;
export type Calibration = "valid" | "invalid" | "missing";
export type CalibrationVersion = string | null;
export type ModelVersion = string | null;
/**
 * @maxItems 32
 */
export type Sources2 = PerceptionSourceView[];
export type Perception = "unknown" | "offline" | "stale" | "online";
export type Id10 = string;
export type Connection1 = string;
export type Source =
  "STATIC_MAP" | "SIMULATION_OBSTACLE" | "VISUAL_OCCUPANCY" | "MANUAL_RESTRICTION" | "TEMPORARY_TRAFFIC";
export type Reason3 = string;
export type Confidence2 = number | null;
export type Status3 = "ACTIVE" | "EXPIRED" | "CLEARED";
export type CreatedWall = number;
export type ConfirmedWall = number;
export type ExpiresWall = number | null;
/**
 * @maxItems 8
 */
export type Blocking1 =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string];
/**
 * @maxItems 8
 */
export type Zones2 =
  | []
  | [string]
  | [string, string]
  | [string, string, string]
  | [string, string, string, string]
  | [string, string, string, string, string]
  | [string, string, string, string, string, string]
  | [string, string, string, string, string, string, string]
  | [string, string, string, string, string, string, string, string];
/**
 * @maxItems 64
 */
export type Path2 = [number, number][];
/**
 * @maxItems 128
 */
export type Restrictions = RestrictionView[];
export type Open = number;
export type Acknowledged = number;
export type Critical = number;
/**
 * @maxItems 5
 */
export type Latest =
  | []
  | [[string, "INFO" | "WARNING" | "CRITICAL", string]]
  | [[string, "INFO" | "WARNING" | "CRITICAL", string], [string, "INFO" | "WARNING" | "CRITICAL", string]]
  | [
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string]
    ]
  | [
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string]
    ]
  | [
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string],
      [string, "INFO" | "WARNING" | "CRITICAL", string]
    ];
export type Database = "unknown" | "offline" | "stale" | "online";
export type ObjectStore = "unknown" | "offline" | "stale" | "online";
export type DroppedWrites = number;
export type Mode1 = "LIVE" | "SCENARIO";

export interface WorldState {
  protocol_version?: ProtocolVersion;
  message_type?: MessageType;
  session_id: SessionId;
  sequence: Sequence;
  timestamp: Timestamp;
  server_wall_time: ServerWallTime;
  simulation: Simulation;
  connection: Connection;
  entities: Entities;
  robots: Robots;
  obstacles: Obstacles;
  events: Events;
  stations?: Stations;
  corridors?: Corridors1;
  occupancy?: OccupancyView | null;
  restrictions?: Restrictions;
  alerts?: AlertSummary | null;
  storage?: Storage | null;
  mode?: Mode1;
}
export interface Simulation {
  backend: Backend;
  status: Status;
  availability: Availability;
  engine_session_id: EngineSessionId;
  sim_time: SimTime;
  real_time_factor: RealTimeFactor;
  target_real_time_factor: TargetRealTimeFactor;
  overruns: Overruns;
  scene_sha256: SceneSha256;
  age_seconds: AgeSeconds;
}
export interface Connection {
  gateway: Gateway;
  ros: Ros;
  simulation: Simulation1;
  navigation: Navigation;
  registration: Registration;
}
export interface WorldEntity {
  id: Id;
  type: Type;
  x: X;
  y: Y;
  z: Z;
  yaw: Yaw;
  vx: Vx;
  vy: Vy;
  wz: Wz;
  speed: Speed;
  state: State;
  activity: Activity;
  activity_progress: ActivityProgress;
  carrying: Carrying;
  look: Look;
  field_state: FieldState;
  field_length: FieldLength;
  reason: Reason;
  battery?: Battery | null;
}
/**
 * Simulated battery of an AMR (lite engine model, simulation time; not a physical specification).
 */
export interface Battery {
  percent: Percent;
  charging: Charging;
  energy_wh: EnergyWh;
  capacity_wh: CapacityWh;
  remaining_s?: RemainingS;
  level: Level;
  sim_time: SimTime1;
}
export interface RobotNavigation {
  id: Id1;
  interlock: Interlock;
  interlock_ready: InterlockReady;
  interlock_availability: InterlockAvailability;
  path: Path;
  path_age_seconds: PathAgeSeconds;
  path_frame: PathFrame;
  path_omitted_reason: PathOmittedReason;
  mission: Mission | null;
  navigation_stack?: NavigationStack;
  navigation_stack_detail?: NavigationStackDetail;
}
/**
 * One robot's mission. ``waiting``: accepted but held by fleet coordination (no Nav2 goal running):
 * queued for its station, before a narrow corridor another AMR is using, yielding to another AMR or
 * forklift, or held while a person stops it and makes room (``waiting_for`` / ``waiting_on`` /
 * ``blocking_robot`` / ``queue_position`` say which).
 * ``recovering``: Nav2 recovery behaviours under way. ``blocked``: stopped by the coordinator after a
 * persistent conflict it could not resolve safely (intervention needed; the robot did not arrive), or
 * no safe operational route exists (``detail`` says why). ``strategy``: ``graph`` (default) routes
 * through the campus graph (``route``); ``direct`` sends the destination to Nav2 NavigateToPose.
 */
export interface Mission {
  id: Id2;
  robot_id: RobotId;
  destination: Destination;
  strategy: Strategy;
  status: Status1;
  detail: Detail;
  goal: Goal;
  distance_remaining_m: DistanceRemainingM;
  recoveries: Recoveries;
  created_at: CreatedAt;
  updated_at: UpdatedAt;
  waiting_for?: WaitingFor;
  waiting_on?: WaitingOn;
  blocking_robot?: BlockingRobot;
  queue_position?: QueuePosition;
  yields?: Yields;
  route?: MissionRoute | null;
}
/**
 * Operational route of a graph mission (world frame), chosen on the campus graph and executed by
 * Nav2 NavigateThroughPoses. ``revision`` grows with every different route of the mission;
 * ``reason`` says why the current one was planned (initial dispatch, resume after a hold, a known
 * obstacle closing a lane, a Nav2 failure); ``closed_connections`` / ``blocking_obstacles`` are the
 * lanes excluded because known obstacles leave them too narrow.
 */
export interface MissionRoute {
  id: Id3;
  revision: Revision;
  algorithm: Algorithm;
  graph_version: GraphVersion;
  reason: Reason1;
  corridors: Corridors;
  narrow_corridors: NarrowCorridors;
  path: Path1;
  waypoints: Waypoints;
  distance_m: DistanceM;
  planning_ms: PlanningMs;
  waypoints_remaining?: WaypointsRemaining;
  replans?: Replans;
  closed_connections?: ClosedConnections;
  blocking_obstacles?: BlockingObstacles;
  restriction_sources?: RestrictionSources;
  previous_path?: PreviousPath;
}
export interface WorldObstacle {
  id: Id4;
  kind: Kind;
  origin: Origin;
  x: X1;
  y: Y1;
  yaw: Yaw1;
  length: Length;
  width: Width;
  height: Height;
}
export interface WorldEvent {
  seq: Seq;
  sim_time: SimTime2;
  kind: Kind1;
  entity: Entity;
  other: Other;
  detail: Detail1;
  x: X2;
  y: Y2;
}
/**
 * A station as a single-capacity resource: the robot whose mission to it is under way, robots
 * physically inside its occupancy disc, and the FIFO queue of waiting missions.
 */
export interface StationReservation {
  id: Id5;
  owner: Owner;
  occupants: Occupants;
  queue: Queue;
}
/**
 * A capacity-1 corridor: the robot cleared to drive through it, robots inside, robots held before it.
 */
export interface CorridorReservation {
  id: Id6;
  claimed_by: ClaimedBy;
  occupants: Occupants1;
  waiting: Waiting;
}
export interface OccupancyView {
  mode: Mode;
  clock: Clock;
  zones: Zones;
  objects: Objects1;
  unknown_zones: UnknownZones;
  sources: Sources2;
  perception: Perception;
}
/**
 * Occupancy of a monitored zone (corridor segment or station disc) from camera observations; zones never
 * observed (UNKNOWN) are omitted and counted in ``OccupancyView.unknown_zones``.
 */
export interface ZoneOccupancy {
  id: Id7;
  state: State1;
  reason: Reason2;
  objects: Objects;
  sources: Sources;
  confidence: Confidence;
  since: Since;
  age_s: AgeS;
  available_width_m: AvailableWidthM;
  occupied_s: OccupiedS;
  coverage?: Coverage;
  partial_coverage?: PartialCoverage;
}
/**
 * A world object fused from camera tracks: estimated floor position (not ground truth) with its uncertainty.
 */
export interface ObservedObject {
  id: Id8;
  class_name: ClassName;
  x: X3;
  y: Y3;
  sigma_m: SigmaM;
  confidence: Confidence1;
  sources: Sources1;
  tracks: Tracks;
  association: Association;
  stationary_s: StationaryS;
  age_s: AgeS1;
  zones: Zones1;
  blocking: Blocking;
  telemetry_robot: TelemetryRobot;
  footprint: Footprint;
  observed_wall?: ObservedWall;
}
export interface PerceptionSourceView {
  id: Id9;
  kind: Kind2;
  status: Status2;
  fps: Fps;
  age_s: AgeS2;
  calibration: Calibration;
  calibration_version: CalibrationVersion;
  model_version: ModelVersion;
}
export interface RestrictionView {
  id: Id10;
  connection: Connection1;
  source: Source;
  reason: Reason3;
  confidence: Confidence2;
  status: Status3;
  created_wall: CreatedWall;
  confirmed_wall: ConfirmedWall;
  expires_wall: ExpiresWall;
  blocking: Blocking1;
  zones: Zones2;
  path?: Path2;
}
export interface AlertSummary {
  open: Open;
  acknowledged: Acknowledged;
  critical: Critical;
  latest: Latest;
}
export interface Storage {
  database: Database;
  object_store: ObjectStore;
  dropped_writes: DroppedWrites;
}
