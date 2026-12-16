# Fleet traffic and safety

Three AMRs (`amr_01..03`), each with its own Nav2 stack, share the campus floor with engine-driven forklifts
(`EMP-*`) and walking workers (`COL-*`). This subsystem keeps them out of each other's way. It has four layers:
the **fleet tracking costmap layer**, which shows each Nav2 stack where the other AMRs are; the **command guard**,
the last gate before each robot's `cmd_vel`; the **engine's traffic rules** for forklifts and workers, including
people stepping aside for robots; and the **Gateway fleet coordinator**, which reserves stations, gates narrow
corridors and resolves conflicts that last. The coordinator only sends, cancels and resends Nav2 goals. It never
commands a velocity, and it never changes the Nav2 parameters, the map, collision checking or the robots'
geometry. Route selection on the campus graph is covered in [routing](routing.md). The engine itself is covered
in [simulation](simulation.md).

```mermaid
flowchart LR
    ENG["Lite engine<br/>(robots, forklifts, workers)"]
    FT["fleet_tracker<br/>(fleet_scan.py)"]
    subgraph NAV["Per-robot Nav2 stack"]
        CM["Costmaps<br/>static + scanners + fleet_layer"]
        CTRL["Controller / behaviours"]
        GUARD["command_guard"]
    end
    GW["Gateway<br/>Commands + Traffic"]
    WEB["Web app<br/>(mission states)"]

    ENG -->|"/lite_sim/world_state"| FT
    FT -->|"ns/fleet/robots"| CM
    ENG -->|"scan, top_scan, odom"| CM
    CM --> CTRL
    CTRL -->|"nav_cmd_vel"| GUARD
    GUARD -->|"cmd_vel"| ENG
    ENG -->|"world_state"| GW
    CTRL -->|"plan"| GW
    GW -->|"Nav2 goal / cancel / resend"| CTRL
    GW -->|"/lite_sim/request_room"| ENG
    GW -->|"world-state v1"| WEB
```

## Who handles what

| Interaction | First line (continuous) | Escalation (persistent) |
|---|---|---|
| AMR – AMR | Fleet layer in both costmaps; station reservation; corridor and junction claims | Coordinator yield → swap → `blocked` |
| AMR – forklift | Forklift traffic rules in the engine (AMR right of way, keep-clear zones, hold hysteresis) | Coordinator yield to a stopped forklift → `blocked` |
| AMR – person | Engine safety scanner (protective/warning fields, rotation stop); the person steps aside | Coordinator person hold + `request_room` → `blocked` |
| Any | Command guard (fresh data, drive limits, single writer) | Emergency pause on clock loss |

## Fleet tracking costmap layer

The robots' own scanners cannot see the other AMRs reliably. The front scanner covers only ±90°. The elevated
360° scanner (0.48 m) passes over the other robots' bodies, which reach only 0.455 m. A robot turning in place
could therefore turn its corner into a neighbour it had no return from. An early three-robot run showed exactly
that at a shared charger.

`fleet_tracker` ([fleet_scan.py](../../src/amr_lite_sim/amr_lite_sim/fleet_scan.py)) fixes this with explicit
shared tracking data. It reads the engine's authoritative state and publishes, for each navigated robot, the
collision boxes of all *other* AMRs (inflated by 0.10 m) as seen from that robot's `base_link`:

| Property | Value |
|---|---|
| Topic | `<ns>/fleet/robots` (`sensor_msgs/LaserScan`) |
| Beams | 720 over 360° (0.5°), range 0.05–30 m |
| Rate | 10 Hz of simulation time; only every third 30 Hz engine state is deserialized |
| Stamp | the engine state's simulation time |
| Excluded | the observer itself; nothing is published while the engine is paused or silent |

LaserScan is used only because Nav2's `ObstacleLayer` both marks and clears a range image. Every beam that hits
no robot clears its layer up to the range limit, so a robot that drives away never leaves a ghost behind, and
the static map is never touched. The scanner topics are not modified either.

[launch_support.py](../../src/amr_navigation/amr_navigation/launch_support.py) (`with_fleet_layer`) inserts
`fleet_layer` before `inflation_layer` in a per-robot temporary copy of the parameters. The local costmap gets an
8 m reach and the global costmap 25 m. The layer uses marking + clearing, `observation_persistence: 0.0` and
`expected_update_rate: 0.5`. That last setting makes freshness fail-closed: if fleet data stops, the costmap
reports a stale source. `lite_navigation.launch.py` starts `fleet_tracker` and passes
`navigation.launch.py fleet_obstacles:=true` only when more than one AMR is simulated. A single-robot launch
uses [nav2_params.yaml](../../src/amr_navigation/config/nav2_params.yaml) unchanged, with plugins
`static_layer, obstacle_layer, top_obstacle_layer, inflation_layer`. That file is never edited, because its hash
is an input of the route graph.

People are seen only by the scanners. Both scanner obstacle layers also mark and clear with zero persistence, so
a person who steps aside is ray-traced out and the next plan goes through the freed space.

## Command guard: the last gate before `cmd_vel`

Nav2's `controller_server` and `behavior_server` are remapped to publish on `nav_cmd_vel`.
[command_guard.py](../../src/amr_navigation/amr_navigation/command_guard.py) is the **only** writer of each
robot's `cmd_vel`. It runs on a 20 Hz wall-clock timer, so a stalled simulation clock cannot freeze it. On each
tick it forwards the latest Nav2 command if every check passes. Otherwise it publishes a zero twist and reports
the reason on `navigation/diagnostics` (`navigation/interlock`).

| Check (in order) | Failure reason |
|---|---|
| Simulation clock advancing (within 1 s wall), never going backwards | `Simulation clock stopped or reset` / `Simulation clock reset` |
| `scan`, `top_scan`, `odom` and the command received within 1 s wall; stamps within −0.1..0.4 s of sim time; correct frames; `top_scan` has at least one return | `Missing or stale …` / `Invalid simulation timestamp: …` |
| Command finite | `Invalid command` |
| AMCL covariance (x, y, yaw) finite and ≤ 1.0 | `Localization unavailable or uncertain` |
| `map→odom` and `odom→base_link` TF age within −0.8..0.5 s; laser frames present | `Stale localization/odometry TF` / `Localization TF unavailable` |
| No other publisher on `cmd_vel` | `Conflicting command publishers: …` |
| `0 ≤ v ≤ 0.70 m/s`, `|ω| ≤ 1.50 rad/s` (reverse is rejected) | `Command outside drive limits` |

An absent command stream is not always a fault. Nav2 ends every command stream with an explicit zero twist: when
a goal is reached, cancelled or failed, and when a behaviour finishes. The guard therefore separates two cases.
Silence after a zero command, with the publisher still present, is reported as **`Standby: no active Nav2
command`**. Examples are a coordinator hold, the 5 s `Wait` recovery and costmap clearing. Silence after a moving
command, or a publisher that has vanished, stays **`Missing or stale command`**. Both cases count as not ready,
and the guard keeps publishing zero, so the fail-safe is the same. The distinction exists so that operators no
longer read legitimate standstills as communication failures.

If the clock is lost or reset while the robot was recently moving, the guard latches an emergency state. With
the lite backend it then requests `/lite_sim/set_paused` and waits for the acknowledgement. It never resumes
automatically. A pause that the operator or a scenario declared is held with zero commands and is not latched.

## Engine traffic: forklifts

Forklifts drive one-way lanes in the engine ([agents.py](../../src/amr_lite_sim/amr_lite_sim/agents.py),
`Traffic`). They look ahead with footprint samples and keep a vehicle margin to other bodies. The rules below
govern how they interact with AMRs.

| Rule | Behaviour | Why |
|---|---|---|
| AMR right of way | A forklift yields to any AMR whose predicted path it would cross, however long it has waited. The 12 s priority boost only orders forklifts among themselves. | Nav2 does not negotiate with forklifts. Earlier, the right of way existed only by accident (`None is None`) and expired after 12 s. |
| Turning robot = swept disc | An AMR rotating in place (`|v| < 0.05`, `|ω| > 0.05`) is its circumscribed disc (0.61 m) in the vehicle views. A stationary robot is its footprint. | A turning robot sweeps more than its rectangle. |
| Keep-clear lane intervals | At start-up each forklift computes the lane intervals where its body overlaps a capacity-1 corridor. Before entering one, it sweeps the whole interval in 0.1 m steps against every vehicle (margin 0.3 m). If the interval is not clear, it waits at the entry (`yield`). | A forklift must never stop with its body across a narrow corridor's mouth (see below). |
| Hold with hysteresis | Enter: stopped (< 0.06 m/s) for a vehicle that is not driving away (`veh`, `yield`). Leave: free lane beyond the stopping point ≥ `resume_room` continuously for `RESUME_DWELL` (1 s). One stable reason while held. | Stops stop-and-go behind hesitating robots. |
| Continuous stopping point | Bisection between the last free and the first touching sample (< 3 mm) | The braking target no longer jumps by one 0.35 m sample. |
| Needed deceleration | Behind vehicles: `v²/(2·free lane)`, clamped between service (0.85) and emergency (2.3 m/s²). People, objects and structure still use emergency braking. | Avoids overbraking and re-acceleration oscillation. |
| `follow` label | Entered above 0.05 m/s, left below 0.01 m/s for the same leader. A leader being followed never holds the forklift. | Stable labels. |
| Persistent-wait report | Event `vehicle_wait` after 30 s held (`FORKLIFT_WAIT_REPORT`), then `vehicle_resumed` | Operator visibility. |

`resume_room = v²/(2·b) + SAMPLE_STEP`. For EMP-1 that is 1.45²/(2·0.85) + 0.35 ≈ 1.59 m. The dwell equals one
Nav2 replanning period (`expected_planner_frequency` 1 Hz), so a single-cycle flicker in an AMR's intent cannot
restart the forklift.

**Why keep-clear zones exist.** EMP-1's north loop makes a U-turn at x = 63.5 that passes through the mouth of
`charger_aisle`. The aisle is 3.23 m wide, a dead end and capacity 1. A robot parked at `charger_01` sits only
0.02–0.41 m from the swept turn, within Nav2's goal tolerance. The old forklift stopped correctly for its vehicle
margin, but only once its look-ahead reached the robot, which was already inside the turn. Its 1.98 m body then
closed the only exit. The robot could leave only through the forklift, and the forklift waited for the robot:
a deadlock. Now EMP-1 waits at lane distance 125.8, before the turn. The robot leaves westwards and the forklift
follows. EMP-3 has the same kind of zones at `front_passage_w` and the two wall aisles.

## Engine traffic: people

Workers walk their lines and pause tasks
([agents.py](../../src/amr_lite_sim/amr_lite_sim/agents.py) `Worker`,
[world.py](../../src/amr_lite_sim/amr_lite_sim/world.py) `YieldContext`). The robot has a simulated
**personnel safety scanner** that works independently of navigation:

| Field | Size | Effect |
|---|---|---|
| Protective field | `v²/(2·0.5) + 0.3` m ahead | Safe stop at 1.5 m/s² (reason `protective_stop:<person>`). It resets only when the standstill warning field (0.3 + 1.0 m) is clear. |
| Warning field | protective + 1.0 m | Speed limited to 0.3 m/s |
| Rotation stop | circumscribed radius 0.61 + 0.15 m (+ person radius 0.25) | An in-place turn is refused with a person inside the disc (reason `rotation_stop:<person>`). |

These rules stay strict. In a 2.26 m rack aisle, though, a passing person is always inside a robot's rotation
reach (1.01 m). RPP rotates to the path heading first and never reverses. An older worker model only waited,
side-stepped (often into a rack) or turned back after 10 s, and nothing made the person leave the disc. Robot
and person then waited for each other until Nav2 failed the goal. The current model is built around **people
giving room**:

- **Who asks.** The safety scanner asks only the people who actually stop the robot. That means every person
  inside the swept disc while a turn is refused (`rotation`), and every person in the standstill warning field
  during a protective stop (`path`). A person head-on in a capacity-1 corridor, with an AMR driving towards them
  (> 0.25 m/s, ≤ 8 m, person inside its lane), yields without being asked (`anticipate`). The coordinator can
  also ask (see person holds below).
- **Need zone.** The rotation disc + `YIELD_MARGIN` 0.2 m. For `path` requests, add the lane ahead: robot
  width + 2 × 0.3 m, 3 m long, or up to the far end of the narrow corridor. A robot entering a capacity-1 aisle
  along its axis needs that aisle wall to wall, so the person leaves the aisle instead of side-stepping inside
  it.
- **Spot search.** The search is deterministic. Candidates lie on rings 0.3–6 m around the person (24
  directions), on the walking line and at both exits of the person's narrow corridor. They are sorted by
  distance, then position. The first spot outside every need zone, free of structure, ≥ 0.35 m from vehicle
  bodies and reachable in 0.1 m steps wins.
- **Episode.** `search → moving (≤ 0.9 m/s) → holding` (state `waiting`, reason `yield`). If no spot exists the
  state is `no_space`: the person stands still and retries every 3 s. A paused task is kept and resumed later,
  and the person walks back along the yield legs.
- **Release with hysteresis.** The space must stay unneeded for 2 s before the person resumes. A robot that has
  been stationary with a zero command for 8 s needs nothing.
- **Anti-flicker.** A person blocked on the way stands 0.6 s. A passing-vehicle wait lasts 0.5 s after the
  vehicle stops qualifying. A published state must persist 0.3 s.
- **No walking into AMRs.** The inherited escape rule ("after 6 s waiting for a vehicle, ignore vehicles for
  3 s") applies to forklifts only. The bounded 10 s turn-back outside yield episodes is kept.

Events: `yield_start`, `yield_end`, `yield_no_space`. The legacy Gazebo world (`amr_simulation`) has its own
`HumanSystem` plugin. It caps a worker's speed from a 3 s path prediction and turns back after 25 s. The lite
runtime does not use it.

## Gateway fleet coordinator

[traffic.py](../../src/digital_twin_gateway/digital_twin_gateway/world/traffic.py) (`Traffic`) is pure decision
logic. `Commands` in [ros/world.py](../../src/digital_twin_gateway/digital_twin_gateway/ros/world.py) executes
its actions with Nav2 actions only: `dispatch`/`resume` send a goal, `hold`/`block` cancel it, and `waiting`
only updates the mission state. A `coordinate()` step runs every `coordination_period` (0.5 s, i.e. 2 Hz) on the
API event loop ([api/app.py](../../src/digital_twin_gateway/digital_twin_gateway/api/app.py)). It uses the latest
engine state, the missions and each robot's `plan` (plus the remaining operational route of graph missions). The
step is skipped when engine data is not online or the engine is paused. All timing uses **simulation time**, so
the decisions do not depend on the real-time factor.

Priority everywhere: older mission first (creation time), then robot id. Every rule is deterministic.

### Stations (single-capacity resources)

`request()` decides atomically before any `await`, so simultaneous API requests are serialized on the event loop.

- **Dispatch** only when nobody owns the station, nobody is queued and no other robot's centre is inside the
  occupancy disc (1.5 m = 0.6 m circumscribed radius + 0.9 m clearance).
- Otherwise the mission is **queued**. It is accepted with `status: waiting`, `waiting_for: station`,
  `queue_position` and `blocking_robot`, and the robot stays where it is. The FIFO queue is bounded at 4, and
  a request beyond that is rejected. There is no barging: a free station with a queue goes to the head.
- The station stays occupied while a robot is physically inside the disc, even after its mission succeeded.
  The head is dispatched only once that robot has left.
- Cancelling a mission, or replacing it (a new mission for a waiting robot), withdraws every reservation. When a
  mission ends, ownership is released, but physical presence still counts.
- **Station cycles** (A waits for B's station while B waits for A's): the highest-priority robot of the cycle is
  dispatched. When it leaves, the next station frees up.

### Narrow corridors and junctions

Gated zones are the scene's `navigation.corridors` with capacity 1. The campus has 34: rack aisles, the charger
aisle, wall aisles, the front passage and the production access/aisle. Six **junctions** are added where two
wide perpendicular corridors meet (`junctions()`, e.g. a spine turning into a cross aisle). Without junctions,
two robots arriving side by side from wide corridors could merge into contact at the turn.

For each driving robot, in priority order:

1. Look `lookahead` (6 m) along the operational route, or the Nav2 plan if it is at most 5 s old, for the first
   gated zone the robot is not already in.
2. If another robot with an open mission is inside it (driving, held there, or sent on in this round), or another
   robot has claimed it, the robot is **held**. Its goal is cancelled before the entrance, and the mission shows
   `waiting_for: corridor`, `waiting_on: <zone>`, `blocking_robot`.
3. Otherwise the robot claims the zone. A held robot is resumed after at least `min_hold` (2 s).

Parked robots (no open mission) hold nobody: waiting for them would never end, and the planner routes around them
through the fleet layer. A hold always tracks its **current** blocker. If the robot it waited for has passed and
another one now blocks, `blocking_robot` is updated. Before that rule, an outdated blocker hid a two-robot hold
cycle at adjacent junctions, and both robots waited for 10 minutes. **Hold cycles** are broken by following the
chain of holds from each blocker. When the chain leads back to the robot, the oldest mission of the cycle goes.
This covers both the two-robot case and a three-robot cycle on a cross aisle (amr_01 → amr_03 → amr_02 → amr_01).

```mermaid
sequenceDiagram
    participant A1 as amr_01 (Nav2)
    participant T as Gateway coordinator
    participant A2 as amr_02 (Nav2)
    participant UI as Web app
    Note over A1: inside charger_aisle,<br/>mission active
    A2->>T: plan enters charger_aisle within 6 m
    T->>T: zone occupied by amr_01 → hold amr_02
    T->>A2: cancel goal
    A2-->>A2: zero twist (guard: Standby)
    T->>UI: waiting · corridor charger_aisle · blocking amr_01
    loop every 0.5 s
        T->>T: amr_01 still inside?
    end
    A1->>T: amr_01 leaves the aisle
    T->>T: amr_02 claims charger_aisle (hold ≥ 2 s)
    T->>A2: send goal again (resume)
    T->>UI: active
    A2->>A2: drives through the aisle
```

### Persistent conflicts

A **stall** means a driving robot has made no progress (0.3 m of motion, or 0.3 m less remaining distance) for
`stall_seconds` (12 s of simulation time). Brief stops never qualify, and a stall with no traffic cause is left to
Nav2's own recoveries. The cause is looked up in this order: contact or an AMR/forklift within `conflict_gap`
(1.0 m) of the footprint, then a person.

| Cause | Action | Release | Escalation |
|---|---|---|---|
| Another **driving** AMR, also stalled ≥ 6 s | Lower-priority robot yields: held, `waiting_for: robot` | Winner > 2 m away (`clear_gap`) or no longer driving | Winner still blocked by the yielded robot after 12 s → roles swapped once; then `blocked` (both). More than `max_yields` (2) per mission → `blocked`. |
| A **parked** AMR | Nav2 keeps trying (fleet layer) | — | Stalled 30 s (`block_seconds`) → `blocked` |
| A **stopped** forklift (≤ 0.06 m/s) | Robot held (`waiting_for: robot`, `waiting_on: EMP-x`): a standing robot is no crossing, so the forklift can pass | Forklift > 2 m away | 30 s, or more than 2 yields per mission → `blocked` |
| A moving forklift | Nothing (it is passing) | — | — |
| A **person** (engine reason `rotation_stop:`/`protective_stop:` names them, or a floor person within 1.0 m) | Held: `waiting_for: person`, `waiting_on: COL-xx`. The Gateway calls `/lite_sim/request_room` every step. | Person > 1.0 m from the footprint, or standing at a yield spot (`waiting`/`yield`) | Hold lasting 60 s, or more than 3 person holds per mission → `blocked` |

`blocked` cancels the goal and ends the mission with `detail: persistent conflict with <id>`. Nothing reverses
the robot, forces motion or teleports it, and collision checking is unchanged. A contact is effectively
permanent for Nav2. The only way out is usually reverse, which is forbidden on purpose
(`allow_reversing: false`, no `BackUp` in the behaviour trees, the guard rejects `v < 0`). That is why the
coordinator's job is to prevent contacts and to stop cleanly, not to recover from them.

**Why the coordinator also asks people.** With a person against the robot's body, Nav2's controller treats the
footprint as in collision and fails without ever commanding motion. Only commanded motion makes the engine's
safety scanner ask for room, so no request reached the person. `request_room` closes that gap. A request is valid
for 3 s and is repeated each step. The robot still needs the room for 10 s after the last request, while Nav2
restarts. A Nav2 failure of a graph route with a person at the robot becomes a bounded person hold instead of a
replan.

## Mission states the operator sees

The world-state v1 contract ([protocol](../reference/protocol.md)) carries the coordinator's view:

| Field | Values / meaning |
|---|---|
| `Mission.status` | `pending`, `active`, `recovering` (Nav2 recovery count increased; back to `active` after 0.5 m of progress), `waiting`, `blocked`, plus the end states `succeeded`, `failed`, `canceled`, `rejected` |
| `waiting_for` | `station`, `corridor`, `robot` (an AMR or a forklift), `person` |
| `waiting_on` | station id, corridor/junction id, robot or forklift id, person id |
| `blocking_robot` | the robot (or forklift/person) responsible; kept on a `blocked` mission |
| `queue_position` | 1-based position in a station queue |
| `yields` | robot/forklift yields counted for the mission |
| `WorldState.stations` | `owner`, `occupants`, `queue` (non-empty entries only) |
| `WorldState.corridors` | `claimed_by`, `occupants`, `waiting` (non-empty entries only) |

The web app ([atlas/main.ts](../../web/digital-twin/src/atlas/main.ts)) turns these into Portuguese texts. Examples:
"Aguardando liberação da estação charger_01 (ocupada pelo AMR 01) · posição 1 na fila", "Aguardando passagem
do AMR 01 no corredor charger_aisle", "Aguardando COL-07 abrir passagem (pessoa no caminho)", "Recalculando
trajetória" and "Bloqueio persistente com o AMR 03. Intervenção necessária.". Nav2 error codes are not the
primary text. Engine events (`vehicle_wait`, `yield_start`, `protective_stop`, …) appear in the event log. See
the [user guide](../guides/user-guide.md).

## Design decisions

| Decision | Reason |
|---|---|
| Coordinate through Nav2 goals only | The command guard stays the single `cmd_vel` writer, and every motion still passes Nav2's collision checking and the guard. |
| Fleet data as its own costmap layer from ground truth | The scanners physically cannot see other AMRs. A separate layer means its clearing never erases what the scanners observed, and the scanner geometry stays honest. |
| Hold robots where they are, with no staging poses | Simple and deterministic. Corridor gating stops a waiting robot before the entrance. |
| Simulation-time thresholds derived from vehicle data | Behaviour is identical at RTF 1.0 and 0.5. Dwell = one replanning period, resume room = braking distance + one sample. |
| Bounded escalation ending in `blocked` | An unresolvable conflict becomes a clear operator alert instead of endless recoveries or unsafe motion. |
| Safety rules never relaxed | Rotation stop, protective fields, contact handling, the guard's localization limit and reverse prohibition are all unchanged. Conflicts are resolved by someone else giving room. |

## Configuration and commands

Coordinator parameters (`Traffic.__init__` defaults; `coordination_period` in
[config.py](../../src/digital_twin_gateway/digital_twin_gateway/config.py)):

| Parameter | Default | Meaning |
|---|---|---|
| `coordination_period` | 0.5 s | Step period (Gateway setting) |
| `occupancy_radius` | 1.5 m | Station occupied while a robot centre is within it |
| `queue_limit` | 4 | Station queue bound |
| `lookahead` | 6 m | Path distance at which a corridor/junction is claimed |
| `plan_max_age` | 5 s | Nav2 plan freshness for corridor claims |
| `min_hold` | 2 s | Minimum hold before a resume |
| `stall_seconds` / `block_seconds` | 12 s / 30 s | Stall detection / block behind parked robot or stuck forklift |
| `conflict_gap` / `clear_gap` | 1.0 m / 2.0 m | Conflict distance / release distance (footprint gaps) |
| `max_yields` | 2 | Robot/forklift yields per mission |
| `person_gap` / `person_clear` | 1.0 m / 1.0 m | Person as cause / release distance |
| `person_block_seconds` / `max_person_holds` | 60 s / 3 | Person hold bounds |
| `junction_gap` | 1.2 m | Junction detection (`None` disables junctions) |

Related Nav2 settings that the design relies on: RPP `use_rotate_to_heading: true`, `allow_reversing: false`,
`desired_linear_vel` 0.60 m/s; progress checker 0.2 m in 20 s; planner replanning at 1 Hz (`RateController`);
recoveries = clear costmaps, `Spin` 1.57 rad, `Wait` 5 s (no `BackUp`).

```bash
ros2 launch amr_lite_sim lite_navigation.launch.py [real_time_factor:=0.5]   # 3 AMRs: fleet layer + coordinator
ros2 launch amr_lite_sim lite_navigation.launch.py robots:=amr_01            # single robot, original parameters
python3 src/amr_lite_sim/scripts/run_fleet_missions.py --scenario shared_destination --scenario head_on \
    --scenario forklift_parked_reassign --scenario worker_aisle --output fleet.json
.venv/bin/python -m pytest src/digital_twin_gateway/test/test_traffic.py src/amr_lite_sim/test/test_fleet_scan.py \
    src/amr_lite_sim/test/test_forklift_traffic.py src/amr_lite_sim/test/test_worker_yield.py src/amr_navigation/test/test_guard.py
```

The runner (`run_fleet_missions.py`) uses the same API path as the browser. It records trajectories, plans,
mission transitions, reservations, minimum footprint and person gaps, contacts, forklift restarts and the RTF,
and it ends each scenario with explicit checks. Scenarios: `shared_destination`, `reassign`, `head_on`,
`three_missions`, `occupied_station`, `cancellation`, `single_mission`, `forklift_parked_reassign`,
`worker_aisle`, `worker_crossing`, `worker_task`, `multiple_workers` (plus graph/benchmark scenarios, see
[validation](../validation.md)).

## Measured behaviour

Full stack, 3 AMRs, forklifts and workers active, RTF 1.0 and 0.5:

| Scenario | Result | Notes |
|---|---|---|
| Shared destination (3 → `charger_01`) | passed | One robot drives; two queued and do not move (< 0.3 m); min footprint gap 3.4 m |
| Reassignment of all three | passed, 0 recoveries | Queued missions replaced; all arrive |
| Head-on through `charger_aisle` | passed | Second robot held ≈ 24 s of sim time before the aisle, then drives through |
| Three simultaneous missions | passed | Robots passed head-on in a 7 m cross aisle 0.44 m apart (fleet layer) |
| Occupied station / cancellation | passed | Waiter dispatched only after the owner left; cancelled owner stops and stays put |
| `forklift_parked_reassign` | passed (RTF 1.0 and 0.5) | EMP-1 waits at the keep-clear entry; 1 restart; robot reaches `dock_05` |
| `worker_aisle` (person beside robot at `pick_north_e1`) | passed, 0 recoveries | One yield per run; min person gap 0.5–0.6 m (it was 0.05 m with up to 10 recoveries and a failed mission before) |

No contact of any kind and no `blocked` mission appeared in the final runs. The 0.05 m person gaps that remain
come from people walking past *parked* robots (their own walking margin).

| Cost | Value |
|---|---|
| Coordinator step | ≈ 1.25 ms (3 robots, 256-point plans) at 2 Hz; no extra ROS subscription |
| `fleet_tracker` | ≈ 4 % of one core; `fleet_ranges` 0.5 ms per robot |
| Engine forklift changes | `World.step` unchanged (≈ 2.0 ms); keep-clear sweeps precomputed |
| Engine people yielding | ≈ 3 % of the step; searches run only when a robot asks |
| RTF | mean 0.99–1.0 at target 1.0, 0.50 at target 0.5 |

## Known limitations

- **Geometry waits remain.** A robot parked at `charger_01` holds EMP-1 before its turn, and one at
  `receiving_01` holds EMP-3. The forklifts wait safely and report `vehicle_wait`. Moving the stations or lane
  turns would be a scene decision.
- **Same-corridor start.** Two robots that both *start* inside the same capacity-1 corridor and drive towards
  each other are not separated by the corridor rule. The conflict monitor yields, swaps and, if the aisle cannot
  fit them, reports `blocked`.
- **Existing contacts** are released only by motion the engine accepts (no reverse). Otherwise the result is
  `blocked`.
- **No free spot for a person** (boxed in by user objects): the person stays still (`no_space`), and the robot is
  held after 12 s and blocked after 60 s. This is unit-tested but has not been observed at runtime.
- **Long aisles.** A person met head-on in a 33 m aisle may have to walk to the aisle end ahead of the robot.
  People do not anticipate a robot that is about to start from standstill, so its protective field asks instead
  (one short stop).
- **AMCL variance in long rack aisles** can exceed the guard's 1.0 limit while the pose is correct. A stopped
  robot gets no AMCL update, so the variance does not shrink. The fail-safe was deliberately not relaxed.
- Waiting robots wait where they were when the request arrived; there are no staging poses.
- Three-stack bring-up under CPU load occasionally hits an `initial_pose`/AMCL activation timeout (relaunch).

## Source files

| Concept | Path |
|---|---|
| Fleet coordinator (decision logic) | [world/traffic.py](../../src/digital_twin_gateway/digital_twin_gateway/world/traffic.py) |
| Coordinator execution, Nav2 actions, `request_room` | [ros/world.py](../../src/digital_twin_gateway/digital_twin_gateway/ros/world.py) (`Commands`) |
| Coordination loop | [api/app.py](../../src/digital_twin_gateway/digital_twin_gateway/api/app.py) |
| Mission / reservation models | [world/models.py](../../src/digital_twin_gateway/digital_twin_gateway/world/models.py) |
| Fleet tracking publisher | [fleet_scan.py](../../src/amr_lite_sim/amr_lite_sim/fleet_scan.py) |
| Fleet layer injection | [launch_support.py](../../src/amr_navigation/amr_navigation/launch_support.py) |
| Launch (fleet tracker, `fleet_obstacles`) | [lite_navigation.launch.py](../../src/amr_lite_sim/launch/lite_navigation.launch.py), [navigation.launch.py](../../src/amr_navigation/launch/navigation.launch.py) |
| Command guard | [command_guard.py](../../src/amr_navigation/amr_navigation/command_guard.py) |
| Nav2 parameters and behaviour trees | [nav2_params.yaml](../../src/amr_navigation/config/nav2_params.yaml), [navigate_through_poses.xml](../../src/amr_navigation/config/navigate_through_poses.xml) |
| Forklift traffic, worker model | [agents.py](../../src/amr_lite_sim/amr_lite_sim/agents.py) |
| Safety scanner, yield requests, `YieldContext` | [world.py](../../src/amr_lite_sim/amr_lite_sim/world.py) |
| `request_room` service | [node.py](../../src/amr_lite_sim/amr_lite_sim/node.py), `amr_lite_interfaces/srv/RequestRoom` |
| Mission texts (web) | [atlas/main.ts](../../web/digital-twin/src/atlas/main.ts) |
| Scenario runner | [run_fleet_missions.py](../../src/amr_lite_sim/scripts/run_fleet_missions.py) |
| Tests | `src/digital_twin_gateway/test/test_traffic.py`, `src/amr_lite_sim/test/{test_fleet_scan,test_forklift_traffic,test_worker_yield}.py`, `src/amr_navigation/test/test_guard.py` |

*Replaces: FLEET_COORDINATION.md, FORKLIFT_AMR_TRAFFIC.md, PHASE_8_1_NAVIGATION_STABILITY.md, PHASE_5_1_REMEDIATION.md (section "Pedestrian yielding (HumanSystem)").*
