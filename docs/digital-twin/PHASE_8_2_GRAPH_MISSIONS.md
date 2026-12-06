# Phase 8.2 — Graph-based operational routes in the mission pipeline

Missions sent from ATLAS (`POST /api/v1/missions`) now travel on an operational route chosen on the
campus graph by the existing Phase 5 planner, executed by each robot's own Nav2 `NavigateThroughPoses`,
with corridor reservations that follow the route and bounded replanning. Nav2 keeps planning the
collision-aware geometry between the route objectives and avoiding obstacles locally; the command
guard remains the only `cmd_vel` writer. Built on Phase 8.1 (PHASE_8_1_NAVIGATION_STABILITY.md).

```text
ATLAS (mission panel) ─► POST /api/v1/missions {robot_id, destination, strategy: graph (default)}
  ─► Gateway Commands.start_mission: robot, destination, open mission, station reservation (Traffic.request)
       ├─ queued (waiting: station) ─► dispatched later by Traffic.step
       └─ dispatch ─► MissionRouting.plan (robot's engine pose, closed lanes)
                        └─ amr_route_planner.campus_router ─► route_planner.plan (attach, A*, objectives)
  ─► <ns>/navigate_through_poses (objectives, map frame) ─► Nav2 BT: ComputePathThroughPoses + RPP
  ─► <ns>/nav_cmd_vel ─► command guard ─► <ns>/cmd_vel ─► amr_lite_sim
  ─► engine state + Nav2 feedback ─► Mission.route (revision, objectives left) ─► WebSocket ─► ATLAS overlay
Traffic.step (2 Hz): corridor claims from the remaining route (Nav2 plan as fallback), holds/resumes,
  person/robot/forklift conflicts; Commands._replans: lanes closed by known obstacles, Nav2 failures.
```

## 1. Assessment of the existing planner

| Component | Status before | Reused as |
|---|---|---|
| `graph_model` (Graph, Node, Edge, connections, validation, components, hashing) | Phase 5, warehouse | unchanged |
| `route_planner.search` (A*/Dijkstra over (node, incoming edge), turn costs) | Phase 5 | unchanged |
| `route_planner.plan` / `attach_start` / `objectives` / `exclusions` | Phase 5 | unchanged |
| `cost_model` (distance + static penalty, turn weight 1.2857 m/rad) | Phase 5 | unchanged |
| `map_validation` (Footprint from nav2_params, OccupancyMap, classify) | Phase 5 | unchanged, plus a campus rule (below) |
| `coordinate_registration.SE2` | Phase 5 | unchanged (same convention as the campus registration) |
| `graph_builder` | builds the 30×20 Gazebo warehouse from its layout compiler | not applicable to the campus |
| `route_executor` (standalone ROS process, single robot, root topics) | Phase 5 | not used: its preconditions, deviation and blocked-section logic assume one root-namespace robot and the warehouse; the Gateway already owns the per-robot action clients, so execution lives there (same `NavigateThroughPoses` goal construction) |
| `amr_lite_sim/scripts/build_campus_graph.py` | Phase 6 campus graph for the Nav2 Route Server (GeoJSON) | its generator moved into `amr_route_planner.campus_graph.build` (export byte-identical before/after) |

## 2. Campus graph artifact (`amr_route_planner/campus_graph.py`, `config/campus_graph.json`)

* Generated from the compiled scene (corridor centrelines, crossings/T-junctions, corridor ends,
  station accesses), every edge swept with the padded footprint + 0.30 m clearance against the scene
  geometry (3 connections rejected: mezzanine stairs in aisle e51, the production aisle extension, a
  north wall aisle segment).
* Converted to the planner's artifact format: 158 nodes, 372 directed edges (bidirectional
  connections), `corridor_id`, width (corridor short side; station access 1.38 m), stations with their
  dock node and yaw, corridor capacities and bounds.
* **Map validation** through the verified registration (`campus_registration.json`, id
  `89768ddd2c7518fe`), with the Phase 5 classifier (occupied cells under the footprint or clearance →
  `blocked`, outside → `unmapped`) and one campus rule grounded in Nav2's configuration: the global
  planner does not plan through unknown cells (`allow_unknown: false`) and does not inflate them, so an
  element with unknown cells is usable only if the robot-centre corridor (±0.20 m) has a known free cell
  in every cross-section. Result: 154/158 nodes and 368/372 edges validated, all 16 stations; excluded:
  n063 (occupied), n069/n131/n135 and their edges (east wall aisle and aisle e57 north ends, never
  surveyed).
* **Integrity**: `graph_version` = content hash; sources = scene SHA-256, map content version, registration
  id, Nav2 footprint, clearance, narrow penalty. The Gateway refuses a stale or edited artifact
  (graph missions then rejected with the reason; direct missions keep working).
  `ros2 run amr_route_planner build_campus_graph [--check]` rebuilds/verifies it deterministically.
* **Costs**: length; capacity-1 corridors × 1.5 (`NARROW_PENALTY`, the Phase 6 value: an exclusive
  aisle may need a reservation wait and has people working in it, so it is used only when the detour
  through shared aisles is longer than half its length); turns 1.2857 m/rad (Phase 5). No other penalty.

## 3. Route selection (`campus_router.py`, Gateway `world/routing.py`)

* Origin = the robot's current engine pose (world), converted to the map frame by the registration;
  `route_planner.plan(origin='current')` attaches it to a node (≤ 0.5 m) or projects it onto a lane it
  stands in. Robots parked off the lanes (the spawn row between the two spines, open floor) attach by a
  straight connector to the nearest point of a usable lane within 12 m, accepted only if the padded
  footprint swept along it touches no scene structure (Nav2 plans that leg itself).
* Algorithm: A* (default) or Dijkstra; both optimal for this cost model. All-pairs benchmark (16
  stations + 3 spawns × 16 destinations = 288 requests, idle machine): 288/288 found, identical costs and
  node sequences, A* 0.40 ms median / 0.73 ms p95 / 1.18 ms max with 62 states expanded (median),
  Dijkstra 0.79 / 1.13 / 1.39 ms with 213 states → A* is the default (`config/campus_routing.yaml`).
  (Under the running stack: A* 0.57 / 1.29 / 1.85 ms.)
* Objectives (`route_planner.objectives`): only where the route turns or changes corridor, plus the
  destination pose with the station yaw; map frame.
* Known obstacles (user objects from the engine state) close a lane when no gap of 1.08 m (padded
  width 0.78 m + 2 × 0.15 m) remains at some cross-section (`blocked_connections`); closed lanes are
  restrictions, never costs. People, forklifts and robots never close lanes (temporary: waiting, not
  rerouting).

## 4. Execution and fleet integration (`ros/world.py` Commands)

* Strategy `graph` (default) / `direct` (previous NavigateToPose, kept for comparison and fallback).
* Dispatch, resume after a hold, and replans plan the route from the current pose and send its
  objectives to `<ns>/navigate_through_poses` of that robot only (one client per robot and action).
* Nav2 feedback (`distance_remaining`, `number_of_recoveries`, `number_of_poses_remaining`) updates the
  mission; the route keeps `waypoints_remaining`.
* **Corridor reservations follow the route**: `Traffic.step(..., routes)` receives each graph mission's
  remaining route, densified every 0.5 m, and claims the first capacity-1 corridor it enters within 6 m,
  or holds the robot before its entrance; the Nav2 plan is the fallback (direct missions, or a corridor
  the plan enters but the route does not). Reservations are released as before (route changes,
  cancel, end, robot left).
* **Replanning** (bounded, `max_replans: 3`): a known obstacle closing a lane still ahead on the route
  (checked only when the set of closed lanes changes — no periodic recomputation), or Nav2 failing the
  route (replan from where the robot stands). The new goal preempts the running one in Nav2 (no
  cancel/resend gap); the route `revision` increases only when the node sequence differs. No route →
  the running goal is cancelled and the mission ends `blocked` ("lanes closed by obstacle_…"); budget
  exhausted → `blocked`. Local obstacles that leave the lane passable are Nav2's job (no replan).
* Mission contract (additive): `Mission.strategy` ∈ {`direct`, `graph`}; `Mission.route`
  (`MissionRoute`: id, revision, algorithm, graph_version, reason ∈ {initial, resume, obstacle,
  navigation_failed}, corridors, narrow_corridors, path (world, ≤ 256 points), waypoints (world poses),
  distance, planning time, waypoints_remaining, replans, closed_connections, blocking_obstacles);
  `MissionRequest.strategy` default `graph`. No new mission status: replanning shows as `recovering`
  (Nav2 failure) or keeps `active` (obstacle) with a new revision and reason.

## 5. Frontend

* Each robot with an open graph mission shows its **operational route** as a dashed amber floor band with
  a post at every objective still ahead (selected robot wider), under the teal Nav2 plan strip (local
  geometry). Only `Mission.route` from the backend is drawn.
* Mission panel: "Rota operacional A* rev. 2 (nova rota: obstáculo fechou o corredor): 97.4 m ·
  spine_west → north_cross_aisle → charger_aisle · corredores exclusivos: charger_aisle · 2/3 pontos
  restantes · evitando obstacle_0001"; waiting texts (station, corridor, robot, person) unchanged; new
  blocked texts for "sem rota operacional segura" and replan budget. Event log entries on route revisions.

## 6. Validation

Evidence (git-ignored, local): `docs/digital-twin/evidence-phase8/` (runner reports, clearance analysis,
browser screenshots and report, resource samples). Runner scenarios added: `graph_single`,
`graph_obstacle`, `benchmark_loop`; every scenario now records each route revision
(`--strategy graph|direct`; default: the Gateway default, graph).

### 6.1 Defects found and fixed during the runs

| Run | Finding | Fix |
|---|---|---|
| `p82_d0_rtf1` | `amr_01` stuck 5 cm from COL-07 at the aisle x = 39 south mouth: Nav2 does not command motion with a person against the body, so the engine never asked the person; the coordinator held and blocked the robot; every later mission failed there | coordinator room requests (`/lite_sim/request_room`) during person holds; Nav2 failure next to a person → person hold (PHASE_8_1 §3.5) |
| `p82_d1_rtf1` | the person made room (0.4 m beside the robot, out of its disc and lane) but the coordinator waited for 1.0 m and blocked after 60 s | a person hold also ends when the person reports standing at a yield spot (state `waiting`, reason `yield`) |
| `p82_d0/d1` | scenario: the pallet was placed in the dead-end corridor the robot was parked in (no route → correctly `blocked`), then beyond the placement window | runner places it in a narrow corridor ahead that the robot is not in, within 60 m |
| smoke run | remaining objectives showed 1 after success | 0 on success |

### 6.2 Scenarios (final build, 3 AMRs, 3 forklifts, 16 workers)

| ID | Scenario (runner) | RTF | Result | Notes |
|---|---|---|---|---|
| A | `graph_single`: amr_01 → charger_02, pick_north_e1, dock_05, production_w | 1.0 | **passed** | 4 routes (97.4 / 48.4 / 158.5 / 140.7 m, A* 0.3–3.1 ms incl. first call), objectives consumed 3→0, 1 recovery on 2 legs |
| B | `three_missions`: amr_01 → dock_05, amr_02 → pick_south_w2, amr_03 → charger_02 | 1.0 | **passed** | independent routes, each on its own `navigate_through_poses`; 0 recoveries |
| C | `shared_destination` (3 → charger_01) | 1.0 | **passed** | one owner, FIFO queue, queued robots did not move |
| D | `head_on` through charger_aisle (capacity 1) | 1.0 | **passed** | amr_02 held before the entrance from its route, released when amr_01 left |
| E | `graph_obstacle`: pallet on the route at the north mouth of aisle x = 27, 50 m ahead | 1.0 | **passed** | lanes `n014--n117`, `n117--pick_south_e1` closed; revision 2 (reason `obstacle`) 0.9 s later via aisle x = 33 and the south mouth (69.4 → 110.4 m); arrived; no contact |
| E′ | pallet closing the only exit of the charger aisle with the robot inside (`p82_d_rtf1`) | 1.0 | correct `blocked` | "no operational route to pick_south_e1: lanes closed by obstacle_0001"; robot never driven into it |
| F | `forklift_parked_reassign` | 1.0 | forklift checks **passed**; `dock_05` queued | EMP-1 held by the parked robot outside the aisle mouth, 1 restart, gap ≥ 0.3 m; `dock_05` stayed queued because amr_02 was parked on it from the previous scenario (correct reservation). In `p82_d1` the graph route parked amr_01 at y = 27.13 (direct: 26.86–26.88), outside EMP-1's turn: the conflict did not arise |
| G | `worker_aisle` (pick_north_e1 standoff) | 1.0 | **passed** | two 2 s person holds with room requests at the aisle mouth (11 Nav2 recoveries before them), then `dock_07` with 0 recoveries |
| H | `cancellation` | 1.0 | **passed** | queued cancel, owner cancelled at cruise speed: stopped, no drift (no stale goal), waiter dispatched; route no longer drawn |
| — | `reassign`, `occupied_station` | 1.0 | **passed** | fleet regression under graph routing |
| I | RTF 0.5: see §6.4 | 0.5 | | |

Fleet regression under graph routing: no robot–robot, robot–person, robot–forklift or robot–structure
contact in any run; minimum robot footprint gap ≥ 1.8 m in the RTF 1.0 chain; Nav2 recoveries 0–2 per
robot except where a person stood at the robot (worker_aisle, benchmark pick_south_w2: 10–11 before the
person hold took over).

### 6.4 Low real-time factor (target 0.5, `p82_f_rtf05`)

| Scenario | Result | Notes |
|---|---|---|
| `graph_obstacle` | **passed** | closure → revision 2 (obstacle) → arrived; one `yield_no_space` (a person briefly without a spot) resolved by itself |
| `head_on` | **passed** | corridor hold from the route, release, both arrived |
| `cancellation` | cancel checks **passed** (0.6 m/s at cancel, 0.0 m drift, waiter dispatched); the waiter's mission `blocked` | amr_02 was parked at `charger_02` inside the dead-end charger aisle (from the previous scenario): "stuck 30 s behind a parked robot → blocked" (FLEET_COORDINATION.md rule), reported correctly, no contact (closest 0.29 m) |
| `worker_aisle` | **passed** | |

All waits, stalls and holds are decided on simulation time; RTF mean 0.50.

### 6.5 Integrated run (browser, all agents)

Fresh stack: 3 AMRs (3 Nav2 stacks), 3 forklifts, 16 workers, fleet coordination, graph routing, Gateway,
ATLAS (Vite dev server, headless Chromium on the GTX 1650 via ANGLE/EGL). `test/graph_routes.browser.ts`
(`TWIN_ROUTE_EVIDENCE_DIR=…`): three missions sent **from the mission panel** (amr_01 → pick_south_e1,
amr_02 → charger_03, amr_03 → pick_south_w2), a pallet placed on amr_01's route in aisle x = 27, then
amr_03 cancelled from the panel while driving.

* Every mission `strategy: graph`; panel text names the backend route (e.g. "Rota operacional A* rev. 1
  (rota inicial): 73,0 m · spine_west → north_cross_aisle → aisle_s_e27 · corredores exclusivos:
  aisle_s_e27 · 3/3 pontos restantes"); after the pallet: "rev. 2 (nova rota: obstáculo fechou o
  corredor): 96,2 m · spine_west → south_cross_aisle → aisle_s_e27 · … · evitando obstacle_0001", and the
  event log "AMR 01 · pick_south_e1: nova rota: obstáculo fechou o corredor (rev. 2, 96,2 m)".
* Overlay: amber dashed operational route with objective posts, teal Nav2 plan above it
  (`graph_route_amr_01_replanned_follow.png`); after the cancel the panel shows "Missão cancelada" and
  the route is no longer drawn.
* End state: amr_01 and amr_02 arrived (0 recoveries), amr_03 cancelled; no contact; RTF 1.007.
* Responsiveness: 60.0 FPS (cap) throughout, frame p95 16.8 ms, `GET /api/v1/world` 8–33 ms; no page error.
* Resources (8 cores, 60 samples over 300 s): system CPU 56 % mean (79 % max); stack (34 processes:
  engine, 3 Nav2 stacks, fleet tracker, Gateway) 4.7 cores mean, 3.39 GiB RSS; browser 0.13 cores mean,
  0.42 GiB mean RSS. Route planning: 0.4–1.1 ms per route (6.3 ms once, first call of a process).
* Computer vision (YOLO26n perception service) was not started in these runs; the per-robot topics,
  frames and camera poses it uses are unchanged (no interface touched).

Planning overhead in the coordinator: one closure check per 2 Hz step (lanes × known obstacles, empty
when there are no obstacles), route densification for the corridor claims (≤ a few hundred points),
no ROS subscription added. Engine: unchanged by 8.2 except the `request_room` service.

## 7. Limitations

* **Graph coverage = declared corridors.** Routes are 25 % longer than Nav2's free-space paths on this
  campus (§6.3); the dock area has no declared connection between the south cross aisle and the dock
  aisle east of the front passages. Adding operational connections is a scene/graph decision.
* **Unsurveyed map elements** (east wall aisle north end, aisle e57 north end) are excluded until the map
  covers them.
* **People at an aisle mouth.** When a person works right where a route enters a rack aisle, Nav2 spends
  its recoveries (≈ 11) before the coordinator's person hold asks the person for room; the mission then
  completes. A faster person-specific stall threshold would cut the recoveries.
* **Parked robots inside dead-end narrow corridors** still block robots routed past them (pre-existing
  coordinator rule: blocked after 30 s). Routes do not avoid parked robots (they are not closures).
* **Closures only from known obstacles.** A lane blocked by something not in the engine's obstacle list
  (e.g. a person who cannot move) is handled by waiting/holds, not by rerouting; Nav2's own failure then
  triggers a bounded replan from the current pose (same or different route).
* **Replan → preemption.** A replan sends a new `NavigateThroughPoses` goal that preempts the running
  one; Nav2 reports the transition as one recovery in the feedback counter.
* **Forklift parked-robot conflict** (FORKLIFT_AMR_TRAFFIC.md) depends on where the robot parks: arriving
  at `charger_01` from the north on a graph route it parked 0.25 m further from EMP-1's turn, so the
  conflict did not arise in one run; when it did, the existing handling held.
* The initial-pose/AMCL bring-up flake under load (pre-existing) appeared twice in 12 launches here.

## 8. Files

* New: `amr_route_planner/campus_graph.py`, `campus_router.py`, `config/campus_graph.json`,
  `config/campus_routing.yaml`, `test/test_campus.py`; `digital_twin_gateway/world/routing.py`;
  `amr_lite_interfaces/srv/RequestRoom.srv`; `web/digital-twin/test/graph_routes.browser.ts`.
* Modified: `digital_twin_gateway` (`ros/world.py` graph missions, replans, room requests; `world/traffic.py`
  route-based claims, person holds; `world/models.py` contract; `world/store.py`; `api/app.py`;
  `ros/node.py`; tests), schemas + TypeScript types, `web/digital-twin` (`LiveScene.ts` overlay,
  `LiveWorld.ts` strategy, `main.ts` panel/log texts), `amr_lite_sim` (`node.py` service, `world.py` request
  handling; `scripts/build_campus_graph.py` imports the moved generator; `scripts/run_fleet_missions.py`
  scenarios), `amr_route_planner` (`setup.py` console script, `package.xml`).

## 9. Commands

```bash
source /opt/ros/jazzy/setup.bash && source .venv/bin/activate
python -m colcon build --symlink-install --packages-select amr_lite_interfaces amr_route_planner digital_twin_gateway amr_lite_sim
source install/setup.bash
ros2 run amr_route_planner build_campus_graph --check          # artifact matches scene, map, registration
ros2 launch amr_lite_sim lite_navigation.launch.py               # 3 AMRs, graph missions by default
(cd web/digital-twin && npm run dev)                             # ATLAS at http://127.0.0.1:5173 (LIVE ROS)
python3 src/amr_lite_sim/scripts/run_fleet_missions.py --scenario graph_single --scenario graph_obstacle \
    --scenario three_missions --scenario head_on --output graph.json
python3 src/amr_lite_sim/scripts/run_fleet_missions.py --scenario benchmark_loop --strategy direct --output direct.json
```

### 6.3 Direct vs graph (same start pose, sequence, robots, seed; fresh stack each)

`benchmark_loop`, amr_01: pick_north_e1 → dock_07 → receiving_01 → pick_south_w2 → charger_03.

| Leg | Direct: time / travelled / recoveries / min structure clearance | Graph: time / travelled (route) / recoveries / clearance |
|---|---|---|
| → pick_north_e1 | 100.6 s / 57.6 m / 0 / 0.42 m | 133.1 s / 75.0 m (76.0) / 0 / 0.54 m |
| → dock_07 | 152.9 s / 85.7 m / 0 / 0.46 m | 260.4 s / 146.3 m (147.3) / 0 / 0.56 m |
| → receiving_01 | 146.7 s / 85.0 m / 0 / 1.50 m* | 159.0 s / 88.5 m (89.0) / 0 / 1.50 m* |
| → pick_south_w2 | 123.6 s / 53.4 m / 0 / 0.32 m | 149.1 s / 66.7 m / 10 / 0.29 m |
| → charger_03 | 211.1 s / 119.6 m / 0 / 0.48 m | 228.2 s / 126.9 m (127.4) / 0 / 0.69 m |
| **Total** | **735 s / 401 m / 0** | **930 s / 503 m / 10** |

\* clearance capped at 1.5 m by the analysis. Both runs: 5/5 succeeded, RTF 0.998, one person hold
(COL-04 in aisle x = −25 on the pick_south_w2 leg; the graph run's 10 recoveries happened there before the
hold, and that leg's route was re-planned from mid-way after the hold: 13.7 m). Planning time (graph):
0.2–1.2 ms per route.

**Reading.** On this campus the graph routes are 25 % longer and 27 % slower: the graph contains only the
declared operational corridors, while Nav2's free-space plan also uses gaps the map allows (e.g. between
the expedition equipment on the way to `dock_07`: 86 m direct vs 147 m via the east wall aisle) and the
graph prices capacity-1 aisles at 1.5×. The executed path follows the selected route closely (travelled
within 1 m of the route length on every undisturbed leg). What the graph buys is operational, not
geometric: the corridors a robot will use are known before it moves (reservations follow them, ATLAS
shows them), routes stay inside the designated circulation, closures re-route deterministically, and
the same safety clearance is kept. Missing operational connections (dock area) are a scene/graph design
input, not a planner defect; adding them would shorten those legs.

