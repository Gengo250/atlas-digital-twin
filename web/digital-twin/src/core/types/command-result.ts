/* Generated from shared/schemas. Run npm run generate:types. */

export type ProtocolVersion = "1.0";
export type MessageType = "command_result";
export type Accepted = boolean;
export type Reason = string | null;
export type Id = string;
export type Kind = "cone" | "box" | "pallet";
export type Origin = "user";
export type X = number;
export type Y = number;
export type Yaw = number;
export type Length = number;
export type Width = number;
export type Height = number;
export type Removed = number | null;
export type Id1 = string;
export type RobotId = string;
export type Destination = string;
export type Strategy = "direct" | "graph";
export type Status =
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
export type Id2 = string;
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
export type Path = [number, number][];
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

export interface CommandResult {
  protocol_version?: ProtocolVersion;
  message_type?: MessageType;
  accepted: Accepted;
  reason: Reason;
  obstacle?: WorldObstacle | null;
  removed?: Removed;
  mission?: Mission | null;
}
export interface WorldObstacle {
  id: Id;
  kind: Kind;
  origin: Origin;
  x: X;
  y: Y;
  yaw: Yaw;
  length: Length;
  width: Width;
  height: Height;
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
  id: Id1;
  robot_id: RobotId;
  destination: Destination;
  strategy: Strategy;
  status: Status;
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
  id: Id2;
  revision: Revision;
  algorithm: Algorithm;
  graph_version: GraphVersion;
  reason: Reason1;
  corridors: Corridors;
  narrow_corridors: NarrowCorridors;
  path: Path;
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
