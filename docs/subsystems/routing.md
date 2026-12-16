# Route planning and graph missions

Graph routing decides the **operational** route a robot takes between named campus locations: which
corridors it uses, in what order, and which ones it must avoid. It does not decide the physical
path. Each robot's Nav2 stack still plans the collision-aware geometry between route objectives,
avoids obstacles locally and drives through the command guard. The planner lives in
[`src/amr_route_planner`](../../src/amr_route_planner). The Gateway's mission side lives in
[`world/routing.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/routing.py) and the
`Commands` class in [`ros/world.py`](../../src/digital_twin_gateway/digital_twin_gateway/ros/world.py).
Corridor reservations are covered in [fleet-traffic.md](fleet-traffic.md). Perception-driven closures
come from the occupancy layer in [perception.md](perception.md).

```mermaid
flowchart LR
  SCENE["Compiled campus scene<br/>(atlas_scene)"] --> BUILD["campus_graph.build"]
  MAP["campus.yaml / .pgm<br/>(SLAM map)"] --> ART
  REG["campus_registration.json<br/>(world to map)"] --> ART
  NAV2P["nav2_params.yaml<br/>(footprint)"] --> ART
  BUILD --> ART["campus_graph.json<br/>(versioned artifact)"]
  ART --> MR["MissionRouting<br/>(Gateway world/routing.py)"]
  RESTR["RestrictionRegistry<br/>(obstacles, vision, manual)"] -->|closed connections| CMD
  MR --> ROUTER["CampusRouter<br/>route_planner.plan (A*)"]
  CMD["Commands<br/>(ros/world.py)"] -->|pose, destination, closures| MR
  ROUTER -->|Route| CMD
  CMD -->|objectives, map frame| NAV["ns/navigate_through_poses<br/>(Nav2 per robot)"]
  CMD -->|remaining route| TRAF["Traffic.step<br/>(corridor claims)"]
  CMD -->|Mission.route| WS["/ws/v1/world<br/>(ATLAS overlay)"]
```

## The campus route graph

### Generation from the scene

[`campus_graph.build`](../../src/amr_route_planner/amr_route_planner/campus_graph.py) reads the
`navigation.corridors` and `stations` sections of the compiled campus scene. The engine, the
Gateway and the browser load the same scene. Graph elements come from it as follows:

| Element | Rule |
|---|---|
| Corridor centreline | Long axis of each corridor rectangle. |
| `INTERSECTION` node | Two perpendicular centrelines cross, or one ends within 6 m (`JUNCTION_REACH`) of the other (T-junction). Parallel corridors are never joined. |
| `CORRIDOR_POINT` node | Corridor ends that are not junctions, and the access point of a station on its nearest centreline. |
| `STATION` node | The station's scene pose. The station id is the node id, and the node keeps the station yaw. When the pose is more than 0.3 m off a centreline, a separate access node and a `station_access` edge are added. |
| Merging | Points closer than 0.3 m are one node. |
| Edges | One edge between consecutive nodes along each centreline, plus the station accesses. Every connection has two directed edges with a shared `connection` id (`a--b`). |

Every candidate edge is swept with the robot's collision box plus the Nav2 footprint padding and a
0.30 m clearance on each side, checked against the scene's static geometry. Edges that collide are
dropped and recorded in `rejected_connections`. Three are rejected: the mezzanine stairs in aisle
e51, the production aisle extension into a rack, and a north wall aisle segment. Node ids such as
`n063` are assigned in generation order, so generation is deterministic: the same inputs give a
byte-identical file.

The current artifact has 158 nodes (58 intersections, 84 corridor points, 16 stations) and 372
directed edges. Edge `width` is the corridor's short side, or 1.38 m (padded width 0.78 m plus
2 × 0.30 m) for a station access.

### Map validation

The scene proposes connections. Only the real SLAM map can validate them.
[`map_validation.py`](../../src/amr_route_planner/amr_route_planner/map_validation.py) loads the
map with nav2_map_server's trinary rules. It then classifies every node and edge in the map frame,
using the padded Nav2 footprint read from `nav2_params.yaml` (front 0.54 m, back 0.52 m, half-width
0.39 m). The edge sweep includes in-place rotation discs at both ends, because the route may turn or
reverse at any node.

| Status | Meaning |
|---|---|
| `validated` | No occupied cell under the footprint or in the 0.30 m clearance band, and the robot can pass (see the campus rule below). |
| `blocked` | Occupied cells under the footprint or inside the clearance band. |
| `unmapped` | Unknown cells that the campus rule does not accept, or the sweep leaves the map. |
| `invalid` | Defined by the classifier; not produced by the campus build. |

The campus adds one rule, based on Nav2's own configuration. The global planner does not plan
through unknown cells (`allow_unknown: false`) and does not inflate them. The campus map also has
isolated unknown cells inside surveyed aisles. An element with unknown cells is therefore accepted
when the robot-centre corridor (±0.20 m, `CENTRE_TOLERANCE`) has a known free cell in every
cross-section. Unknown cells are never treated as free in general, and no occupancy is generated
from scene geometry.

With the current map, 154 of 158 nodes and 368 of 372 edges are validated, and so are all 16
stations. The excluded elements are `n063` (occupied) and `n069`, `n131` and `n135` with their
edges. These are the north ends of the east wall aisle and of aisle e57, which were never surveyed.
Validation is static: it does not prove that a lane is clear *now*. Live obstacles are handled by
the restriction layer and by Nav2's costmaps.

### Costs

Costs are in metres-equivalent of travel
([`cost_model.py`](../../src/amr_route_planner/amr_route_planner/cost_model.py)):

```text
edge cost = base_cost = length × (1.5 if the corridor has capacity 1 else 1.0)
turn cost = 1.2857 m/rad × |Δheading|   at every node, from the start heading and into the station yaw
```

- **Narrow-corridor penalty (`NARROW_PENALTY` = 1.5).** Rack aisles, the charger aisle, wall aisles
  and production access have capacity 1. They are exclusive fleet resources: a robot may have to
  wait for a reservation there, and people work in them. A route uses one only when the detour
  through shared aisles is longer than half the aisle's length.
- **Turn weight.** It comes from Nav2 speeds (0.45 m/s desired linear / 0.35 rad/s rotate-to-heading).
  A corridor grid has many equal-length staircase routes, and the turn term picks the one with the
  least stop-and-rotate. The value was kept when cruise speed became 0.60 m/s, so validated route
  choices did not change.
- **Hard restrictions are never costs.** A closed connection is removed from the search, not priced
  high. Corridor `capacity` is design metadata, not live occupancy.

### Search: A* and Dijkstra

[`route_planner.search`](../../src/amr_route_planner/amr_route_planner/route_planner.py) is a single
best-first search over `(node, incoming edge)` states. Keeping the incoming edge in the state makes
turn costs exact. Dijkstra is the same search with a zero heuristic. The A* heuristic is the
straight-line distance, which is admissible and consistent. Two things make that true:
`validate_structure` rejects any edge with `base_cost < distance`, and turn costs are nonnegative.
Ties break on (f, g, node id, edge id), so results are deterministic. Both algorithms return routes
of equal cost. A* expands about a third of the states, so it is the default (`campus.algorithm:
astar`).

NetworkX was not used. The operations needed (directed adjacency, union-find components and a heap
search with turn-aware states) are short and fully tested.

## World→map registration

Scene and graph geometry are in the `world` frame. Nav2 works in `map`. The two are related by an
explicit SE(2) transform `map = R(yaw)·world + (x, y)`, stored in
[`amr_navigation/maps/campus_registration.json`](../../src/amr_navigation/maps/campus_registration.json).
SLAM anchors its map at the first scan, so the candidate transform is the inverse of the spawn pose
of `amr_01`. [`register_campus_map.py`](../../src/amr_lite_sim/scripts/register_campus_map.py)
accepts it only if the map agrees with the scene at the scanner plane:

| Check | Limit | Current |
|---|---|---|
| Median distance of occupied cells to scene geometry | ≤ 0.05 m | 0.02 m |
| Occupied cells within 0.10 m | ≥ 95 % | 100 % |
| Map free cells inside solids | ≤ 0.5 % | 0 % |
| Scene walls/solids in the surveyed region that are observed | ≥ 80 % | 99 % |
| Each enclosure wall mapped along its inner face | ≥ 80 % | ≥ 95.6 % |

The record has `verified: true` and a content id (`89768ddd2c7518fe`). The Gateway's
[`world/registration.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/registration.py)
treats an unverified record as missing. In that case no mission is accepted and no map data is
drawn. The registration is used only for route geometry and display. It is never published as TF
and never used to initialize AMCL.

The standalone warehouse tooling has its own registration, `amr_route_planner/config/map_registration.json`.
`calibrate_registration` produces it with a robust chamfer fit of SLAM occupied cells to the layout's
static geometry, and the record is bound to the map content hash and the layout hash.
`coordinate_registration.active()` is the only way evaluation tools obtain it. It raises an error
instead of falling back to a fixed offset (an earlier version hard-coded `+11 m` in several tools).

## The graph artifact and staleness checks

[`config/campus_graph.json`](../../src/amr_route_planner/config/campus_graph.json) (schema
`campus-graph.v1`) holds the nodes, edges, stations with their dock node and yaw, corridor capacities
and bounds, rejected connections, map version, registration and a validation summary. It also
records its sources:

| Source field | Origin | Checked when |
|---|---|---|
| `graph_version` | First 16 hex characters of a SHA-256 over the canonical JSON body | On every load: an edited or corrupted file is rejected |
| `scene_sha256` | Compiled scene | Gateway load: must equal the running scene |
| `map_version` | Hash of map geometry plus cell states (identical from YAML/PGM or a live `/map`) | Gateway load: must equal the installed map |
| `registration_id` | Campus registration id | Gateway load: must equal the Gateway's registration, and the transforms must agree to 1e-9 |
| `footprint`, `clearance_m`, `narrow_penalty`, `centre_tolerance_m` | `nav2_params.yaml` and module constants | Only by `build_campus_graph --check` (full rebuild and byte comparison) |

When any runtime check fails, `MissionRouting` raises `RoutingUnavailable`. The Gateway still
starts, and graph missions are refused with that reason (`graph routing unavailable: …`). Direct
missions keep working. If you change the footprint in `nav2_params.yaml`, the runtime load does not
notice. Run `build_campus_graph --check` and rebuild the artifact.

The warehouse artifact (`warehouse_graph.json`, schema 1) is stricter. It stores the SHA-256 of
every input file, including `nav2_params.yaml`, the layout, the compiler and the planner config.
`load_artifact` rejects it as soon as any of them changes. This is why a change to
`nav2_params.yaml` must be followed by `build_graph --check`.

## Route selection for a mission

A mission is `POST /api/v1/missions {robot_id, destination, strategy}`, with strategy `graph` by
default. With `direct`, the station pose is sent to Nav2 `NavigateToPose`. This is kept for
comparison and as a fallback. The station reservation and queueing come first (see
[fleet-traffic.md](fleet-traffic.md)). The route is planned when the mission is dispatched, on every
resume after a hold, and on every replan.

```mermaid
sequenceDiagram
  participant C as Commands (ros/world.py)
  participant R as MissionRouting / CampusRouter
  participant N as Nav2 (robot namespace)
  participant S as WorldStore / WebSocket
  C->>R: plan(engine pose, destination, closed connections)
  R-->>C: Route (nodes, connections, objectives, path)
  C->>C: revision += 1 if the node sequence changed
  C->>N: NavigateThroughPoses(objectives in map frame)
  N-->>C: goal accepted
  C->>S: Mission.route (revision, reason, path)
  loop feedback
    N-->>C: distance_remaining, recoveries, poses remaining
    C->>S: waypoints_remaining
  end
  Note over C: coordinate() every 0.5 s: closures changed and a closed lane lies ahead
  C->>R: plan(current pose, destination, closures)
  C->>N: new goal (preempts the running one)
```

**Start attachment.** The origin is the robot's current pose from the engine, converted to the map
frame and back through the registration. `attach_start` tries three things in order:

1. Attach to a validated node within 0.5 m.
2. Project the robot onto the lane of an edge it stands in, keeping the edge's direction.
3. Use a straight connector to a validated node within `max_connector_m`. The campus override sets
   this to 12 m, because robots park on the spawn row and on open floor away from centrelines.

If none of these works, `CampusRouter` projects the robot onto the nearest point of any open lane
within 12 m. Every connector must pass the Gateway's `connector_ok` check: the padded footprint,
swept every 0.1 m, may not touch scene structure (5 cm margin). Nav2 plans the connector leg itself.

**Objectives.** [`route_planner.objectives`](../../src/amr_route_planner/amr_route_planner/route_planner.py)
keeps only the nodes where the route turns more than 0.35 rad or changes corridor or edge kind.
The station is added as the last objective, with its yaw. Each objective carries world and map
poses.

**Errors.** `RoutingError` has these codes: `unknown_location`, `location_unavailable` (the station
is not validated), `robot_off_graph`, `trivial_route` and `no_route`. If closures make the search
fail but the destination is reachable without them, the mission ends `blocked` with the closing
obstacles named. Otherwise it ends `failed` with the planner's reason.

**Mission contract.** The mission's `route` field is a `MissionRoute`
([`world/models.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/models.py)) built by
`MissionRouting.describe`:

| Field | Content |
|---|---|
| `id`, `algorithm`, `graph_version` | Route identity and the artifact it came from |
| `revision` | Starts at 1. Grows only when the node sequence (`Route.signature()`) differs, so resending the same route does not create a revision |
| `reason` | `initial`, `resume`, `obstacle`, `visual_occupancy`, `manual` or `navigation_failed` |
| `corridors`, `narrow_corridors` | Corridors in travel order, and the capacity-1 ones among them |
| `path`, `waypoints` | World-frame polyline (≤ 256 points) and objective poses |
| `distance_m`, `planning_ms`, `waypoints_remaining`, `replans` | Route size, search time, progress from Nav2 feedback (set to 0 on success), and replans used |
| `closed_connections`, `blocking_obstacles`, `restriction_sources` | Closures that were active when the route was planned |
| `previous_path` | The route before a restriction-driven replan, so the change can be displayed |

No new mission status exists for replanning. A Nav2-failure replan shows as `recovering`. A
closure replan keeps the mission's current status, with a new revision and reason.

## Execution through Nav2

The Gateway keeps one `NavigateThroughPoses` action client per robot (`<ns>/navigate_through_poses`).
`_through_goal` sends all objectives as `map`-frame poses in a single goal. The robot's
`bt_navigator` loads `NavigateThroughPosesNavigator` with
[`navigate_through_poses.xml`](../../src/amr_navigation/config/navigate_through_poses.xml). This tree
is the Jazzy replanning tree with three retries and 1 Hz replanning, and without `BackUp` (the 180°
laser cannot see behind the robot). `RemovePassedGoals` drops objectives within 0.7 m, so the robot
does not stop at each corridor change. Nav2's `ComputePathThroughPoses` and the controller produce
`nav_cmd_vel`, and the command guard remains the only writer of `cmd_vel`.

Nav2 feedback (`distance_remaining`, `number_of_recoveries`, `number_of_poses_remaining`) updates
the mission. A replan sends a new goal that **preempts** the running one, so there is no
cancel-and-resend gap. Nav2 counts that transition as one recovery.

## Restrictions and bounded replanning

Closures are connection ids passed to the planner as `Restrictions.blocked_connections`. On every
coordination step (`coordination_period` 0.5 s), `Commands.coordinate()` recomputes the effective
closed set:

- **Known obstacles.** `campus_router.blocked_connections` walks each lane every 0.25 m and closes it
  when some cross-section leaves no free gap of `lane_min_free_width_m` (1.08 m: padded width
  0.78 m plus 0.15 m on each side). People, forklifts and robots never close lanes. They are
  temporary and handled by waiting (see [fleet-traffic.md](fleet-traffic.md)).
- **Restriction registry.** With the operations runtime,
  [`world/restrictions.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/restrictions.py)
  keeps one record per (source, connection). It covers simulation obstacles, objects confirmed by
  perception (applied as enlarged virtual obstacles, using the same width rule) and manual operator
  closures (`POST`/`DELETE /api/v1/restrictions`). The perception evaluation mode selects which
  sources close lanes: `telemetry`, `visual` or `combined`. Visual occupancy and the modes are
  described in [perception.md](perception.md).

Replanning is event-driven, not periodic. When the closed set changes, every driving graph mission
is marked dirty. A dirty mission is replanned only if a closed connection lies on its **remaining**
route (`remaining_connections` from the segment nearest the robot). A still-valid route is never
recomputed.

| Trigger | Reason | Guard |
|---|---|---|
| Closed connection ahead (simulation obstacle) | `obstacle` | `replan_cooldown_s` (5 s) per mission |
| Closed connection ahead (visual occupancy) | `visual_occupancy` | Same cooldown |
| Closed connection ahead (manual) | `manual` | Same cooldown |
| Nav2 goal failed | `navigation_failed` | If a person is at the robot, a person hold is used instead (no replan spent) |

All triggers share `max_replans` = 3 per mission. When the budget is exhausted, the mission is
stopped as `blocked` ("replan budget exhausted …"). If no route remains, the running goal is
cancelled and the mission ends `blocked`, naming the closing obstacles. Local obstacles that leave
the lane passable are Nav2's job and do not cause a replan.

Each restriction-driven replan emits a `replan_timing` event that splits the latency into stages:
observation → confirmation → restriction → decision → planning → goal accepted. It also feeds the
`replan_latency` metric. Measured values are in the table below.

## How route state reaches the browser

- **Mission routes.** `Mission.route` is part of world state on `/ws/v1/world`. ATLAS draws each
  open graph mission's route as a dashed amber floor band, with a post at every objective still
  ahead, under the teal Nav2 plan. The mission panel names the revision, reason, corridors and
  remaining objectives. Only the backend route is drawn; the browser never plans. See
  [protocol.md](../reference/protocol.md) for the schema.
- **Restrictions.** Active restrictions, with their lane polylines, are in the operations
  world-state fields and in `GET /api/v1/restrictions`. Route revisions are stored in mission
  history ([operations.md](operations.md)).
- **REST routes API.** `GET /api/v1/routes/graph` projects the **warehouse** artifact onto the
  `RouteGraph` contract (world frame, one entry per connection, registration). `GET
  /api/v1/routes/status` returns the latest `/route_planner/status` message published by the
  standalone executor. The current ATLAS web app does not call either endpoint. They serve the
  warehouse tooling, not campus missions.

## Standalone warehouse tooling

The package also contains the original single-robot toolchain for the Gazebo warehouse
(`amr_simulation`). It has the same graph model, cost model and search, plus three tools:

- `graph_builder.py` builds the graph from the warehouse compiler, with configured restricted zones
  and scenario-specific temporary blocks.
- `cli.py` provides `build_graph`, `calibrate_registration` and `plan_route`.
- [`route_executor.py`](../../src/amr_route_planner/amr_route_planner/route_executor.py) is a
  bounded process that checks preconditions (artifact, `/map` version, AMCL covariance, sole
  `cmd_vel` publisher) and sends `NavigateThroughPoses`. It checks each Nav2 plan against the route
  lanes (1.0 m deviation tolerance), and closes a corridor only on global-costmap evidence (closure
  TTL 120 s). It replans within `max_replans` and accepts closures on `/route_planner/block_connection`.

The executor's `--timeout` (600 s) counts **simulation** time, and `--wall-guard` (3000 s) bounds a
stalled simulator. A wall-clock budget once expired after only 216 simulated seconds at a real-time
factor of 0.36. How long a robot may wait for a person must not depend on host speed. Exit codes: 0
completed, 1 failed, 2 invalid request, 3 blocked/no route, 4 incompatible
graph/map/registration, 5 Nav2/localization unavailable, 6 cancelled, 7 timeout. The Gateway does not
use this executor. Its preconditions and costmap logic assume one root-namespace robot, while the
Gateway already owns a per-robot action client.

## Design decisions

- **Own planner rather than the Nav2 Route Server.** `nav2_route` 1.3.13 was evaluated on an export
  of the campus graph. It answered 240 of 240 station pairs with costs equal to an independent
  Dijkstra, with a median planning time of 0.41 ms. It was not adopted for three reasons: its
  planner is Dijkstra-only with no expansion metrics; following its dense path with `FollowPath`
  would replace NavFn's replanning around observed obstacles; and running it next to this planner
  would create two routing authorities. The Route Server evaluation (`build_campus_graph.py`,
  `evaluate_route_server.py` in `amr_lite_sim/scripts`) now uses the same generator.
- **Objectives, not a dense path.** Nav2 keeps the geometry, costmaps and local avoidance. The graph
  only fixes the corridor sequence, so routing never adds a second controller or velocity source.
- **Closures as removed edges.** A large cost can still be chosen. A removed edge cannot.
- **Planning in the Gateway.** Reservations, holds and replans need the fleet view the Gateway
  already has. The route the coordinator claims corridors for is the route Nav2 drives.
- **Fail closed on stale inputs.** A graph validated against another map or registration could
  route through unmapped space, so it is refused rather than used.

## Configuration and commands

| Parameter | Default | File |
|---|---|---|
| `campus.algorithm` | `astar` | [`config/campus_routing.yaml`](../../src/amr_route_planner/config/campus_routing.yaml) |
| `campus.max_replans` | 3 | same |
| `campus.lane_min_free_width_m` | 1.08 m | same |
| `overrides.executor.max_connector_m` | 12.0 m | same |
| `cost.turn_weight_m_per_rad` | 1.2857 | [`config/route_planner.yaml`](../../src/amr_route_planner/config/route_planner.yaml) |
| `waypoints.turn_threshold_rad` | 0.35 | same |
| `executor.attach_radius_m` | 0.50 m | same |
| `NARROW_PENALTY`, `CLEARANCE`, `CENTRE_TOLERANCE` | 1.5, 0.30 m, 0.20 m | `campus_graph.py` constants |
| `replan_cooldown_s` | 5.0 s | [`ops/settings.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/settings.py) |
| `coordination_period` | 0.5 s | [`config.py`](../../src/digital_twin_gateway/digital_twin_gateway/config.py) |

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run amr_route_planner build_campus_graph --check   # artifact matches scene, map, registration, footprint
ros2 run amr_route_planner build_campus_graph           # rebuild after a scene, map or footprint change
python3 src/amr_lite_sim/scripts/register_campus_map.py --map src/amr_navigation/maps/campus.yaml --output /tmp/reg.json
python3 src/amr_lite_sim/scripts/run_fleet_missions.py --scenario graph_single --scenario graph_obstacle --output graph.json
ros2 run amr_route_planner build_graph --check          # warehouse artifact (after nav2_params.yaml changes)
```

Unit tests: `src/amr_route_planner/test/test_campus.py` covers determinism, tamper and staleness
rejection, all station pairs for both algorithms, spawn-row attachment and lane closures. The
runner scenarios are described in [validation.md](../validation.md).

## Measured behaviour

| Measurement | Result |
|---|---|
| All pairs (16 stations + 3 spawns → 16 stations, 288 requests, idle machine) | 288 of 288 found. A* and Dijkstra give identical costs and node sequences |
| A* planning time | median 0.40 ms, p95 0.73 ms, max 1.18 ms; 62 states expanded (median) |
| Dijkstra planning time | median 0.79 ms, p95 1.13 ms, max 1.39 ms; 213 states expanded |
| Under the full stack | A* 0.2–1.2 ms per route (first call of a process ≈ 6 ms) |
| Obstacle on the route (pallet 50 m ahead, simulated) | Revision 2 (`obstacle`) 0.9 s later, 69.4 → 110.4 m, arrived without contact |
| Restriction → new Nav2 goal (visual blockage) | 0.11 s (decision 0.026 s, A* 0.7 ms, goal accepted 0.085 s); first observation → goal ≈ 6.9 s, mostly deliberate confirmation hysteresis |
| Graph vs direct, 5-leg loop, same seed | Graph 503 m / 930 s against direct 401 m / 735 s: 25 % longer, 27 % slower. Executed path within 1 m of route length on undisturbed legs |

The longer graph routes are the expected trade-off. The graph contains only the declared corridors
and prices narrow aisles at 1.5×. Nav2's free-space plan also uses gaps the map allows. What the
graph adds is operational: corridors are known before the robot moves, reservations follow them,
closures re-route deterministically, and the clearance is the same everywhere.

**Known limitations**

- **Coverage is limited to declared corridors.** The dock area has no connection between the south
  cross aisle and the dock aisle east of the front passages, so those legs are long. Adding
  connections is a scene decision.
- **Unsurveyed map elements** (north ends of the east wall aisle and of aisle e57) stay excluded
  until the map covers them.
- **Only obstacles close lanes.** A person who cannot move, or a robot parked in a dead-end narrow
  corridor, is handled by holds and the fleet rules, not by rerouting.
- **People at an aisle mouth.** When a person works where a route enters a rack aisle, Nav2 can
  spend about 11 recoveries before the person hold asks the person to make room.
- **Footprint changes are not caught at runtime.** Only `build_campus_graph --check` detects a stale
  footprint.

## Source files

| Concept | Path |
|---|---|
| Campus graph generation, artifact, `load` checks | [`amr_route_planner/campus_graph.py`](../../src/amr_route_planner/amr_route_planner/campus_graph.py) |
| Campus router, lane closures by obstacles | [`amr_route_planner/campus_router.py`](../../src/amr_route_planner/amr_route_planner/campus_router.py) |
| Search, start attachment, objectives | [`amr_route_planner/route_planner.py`](../../src/amr_route_planner/amr_route_planner/route_planner.py) |
| Costs and restrictions | [`amr_route_planner/cost_model.py`](../../src/amr_route_planner/amr_route_planner/cost_model.py) |
| Graph model, structure validation, hashing | [`amr_route_planner/graph_model.py`](../../src/amr_route_planner/amr_route_planner/graph_model.py) |
| Map loading and classification | [`amr_route_planner/map_validation.py`](../../src/amr_route_planner/amr_route_planner/map_validation.py) |
| SE(2) registration (warehouse calibration) | [`amr_route_planner/coordinate_registration.py`](../../src/amr_route_planner/amr_route_planner/coordinate_registration.py) |
| Campus registration and verification | [`amr_lite_sim/scripts/register_campus_map.py`](../../src/amr_lite_sim/scripts/register_campus_map.py), [`world/registration.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/registration.py) |
| Settings | [`config/campus_routing.yaml`](../../src/amr_route_planner/config/campus_routing.yaml), [`config/route_planner.yaml`](../../src/amr_route_planner/config/route_planner.yaml) |
| Gateway routing adapter | [`world/routing.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/routing.py) |
| Mission commands, Nav2 goals, replans | [`ros/world.py`](../../src/digital_twin_gateway/digital_twin_gateway/ros/world.py) |
| Restriction registry | [`world/restrictions.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/restrictions.py) |
| `MissionRoute` contract | [`world/models.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/models.py) |
| Nav2 through-poses tree | [`amr_navigation/config/navigate_through_poses.xml`](../../src/amr_navigation/config/navigate_through_poses.xml) |
| Warehouse graph, CLI, executor | [`graph_builder.py`](../../src/amr_route_planner/amr_route_planner/graph_builder.py), [`cli.py`](../../src/amr_route_planner/amr_route_planner/cli.py), [`route_executor.py`](../../src/amr_route_planner/amr_route_planner/route_executor.py) |
| REST routes API (warehouse) | [`api/routes.py`](../../src/digital_twin_gateway/digital_twin_gateway/api/routes.py), [`routes/__init__.py`](../../src/digital_twin_gateway/digital_twin_gateway/routes/__init__.py) |
| Route overlay in ATLAS | [`web/digital-twin/src/atlas/live/LiveScene.ts`](../../web/digital-twin/src/atlas/live/LiveScene.ts) |

*Replaces: PHASE_5_GRAPH_ROUTING.md, PHASE_8_2_GRAPH_MISSIONS.md, and the routing parts of PHASE_5_1_REMEDIATION.md, PHASE_6_LITE_RUNTIME.md and PHASE_9_PERCEPTION_INTEGRATION.md.*
