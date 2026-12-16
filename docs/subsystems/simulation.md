# Simulation runtime

The simulation runtime is the part of the twin that produces the physical world: three AMRs with
their drives and sensors, 16 workers, 3 forklifts, user-placed obstacles, batteries and simulation
time. It is a single Python process, `lite_sim` in [`src/amr_lite_sim`](../../src/amr_lite_sim). It
renders nothing and uses no physics engine or GPU. All geometry comes from one compiled scene,
[`src/atlas_scene`](../../src/atlas_scene). The engine, the Gateway and the browser load that same
file. The navigation map in [`src/amr_navigation/maps`](../../src/amr_navigation/maps) was surveyed
with SLAM Toolbox on the engine's own scans.

The engine owns ground truth, sensor output, contacts and the simulated personnel safety scanner.
It does not own navigation (AMCL, Nav2 and the command guard; see [routing](routing.md) and
[fleet traffic](fleet-traffic.md)), mission logic or presentation (the Gateway and web app; see
[operations](operations.md) and [the protocol reference](../reference/protocol.md)). The Gazebo
package `src/amr_simulation` is legacy. The default runtime does not use it (see
[Legacy Gazebo package](#legacy-gazebo-package)).

## Components and data flow

```mermaid
flowchart TD
  subgraph build["Scene build (offline)"]
    BUILD["ATLAS builders<br/>atlas_campus.mjs"] --> COMP["compile.mjs"]
    NAVJS["campus_navigation.mjs<br/>shell · spawns · stations"] --> COMP
    COMP --> SCENE["atlas_campus.scene.json<br/>+ byte-identical web copy"]
  end
  ENGINE["lite_sim · one process, 10 ms fixed step<br/>diff drive + collisions · 2D LiDAR<br/>workers + forklifts · batteries"]
  NAV["Nav2 stacks (one per AMR)<br/>+ robot_state_publisher"]
  GW["Gateway (FastAPI)"]
  WEB["Browser (Three.js)"]
  SCENE --> ENGINE
  SCENE --> GW
  SCENE --> WEB
  ENGINE -->|"/clock · odom · tf · scans · imu"| NAV
  NAV -->|"cmd_vel via command guard"| ENGINE
  ENGINE -->|"world_state · events"| GW
  GW -->|"add / remove obstacle"| ENGINE
  GW -->|"world-state WebSocket"| WEB
```

## How it works

### Main loop and simulation time

[`node.py`](../../src/amr_lite_sim/amr_lite_sim/node.py) runs the simulation in its own thread;
the ROS executor thread only receives commands and serves services, and both share the world under
one lock. Neither the Gateway, the browser nor a slow subscriber can slow the loop down.

- **Step and pacing.** Each step advances the world by 10 ms (`step`); the wall-clock period is
  `step / real_time_factor`. A late loop catches up with back-to-back steps; beyond 25 steps
  behind (`max_catch_up_steps`) it drops the backlog and counts it as `overruns`, so the measured
  RTF falls instead of spiralling.
- **Time base.** Simulation time is integer nanoseconds (`elapsed_ns`) and stamps are split from
  it, never rounded. An earlier float stamp occasionally made `/clock` jump back ~1 s, which
  cleared every TF buffer (`test_time.py`).
- **Health and pause.** Once per wall-clock second `lite_sim/loop` on `/diagnostics` reports the
  measured RTF, overruns, step CPU time and scene hash (WARN below 0.95 × target).
  `/lite_sim/set_paused` freezes the world (`/clock` then repeats the frozen time at 10 Hz); the
  command guard uses it as its emergency pause in lite mode.

| Output | Topic | QoS / rate |
|---|---|---|
| Simulation time | `/clock` | best effort, 100 Hz |
| Odometry, `odom → base_link`, wheel joints, IMU | `<ns>/odom`, `/tf`, `<ns>/joint_states`, `<ns>/imu/data` | 50 Hz |
| Front / 360° LiDAR | `<ns>/scan`, `<ns>/top_scan` | sensor-data QoS, 15 / 10 Hz |
| Engine state for the Gateway | `/lite_sim/world_state` (`amr_lite_interfaces/WorldState`) | best effort, 30 Hz |
| Events (contact, protective stop, obstacle, charging, …) | `/lite_sim/events` | reliable, depth 50 |
| User obstacles | `/lite_sim/obstacles` | latched (transient local) |
| Ground truth (evaluation only, never on `/tf`) | `/digital_twin/simulation/poses` | 20 Hz |
| Services | `/lite_sim/add_obstacle`, `remove_obstacle`, `set_paused`, `request_room` | — |

### Fleet naming

The engine creates one robot per *active spawn* in the scene. The `robots` parameter (`all` or,
for example, `amr_01`) selects a subset, and unknown or duplicate ids are rejected.
[`fleet.py`](../../src/amr_lite_sim/amr_lite_sim/fleet.py) defines all naming:

| | `amr_01` (root robot) | `amr_02`, `amr_03` |
|---|---|---|
| Topics | `/odom`, `/cmd_vel`, `/scan`, `/top_scan`, `/imu/data`, `/joint_states` | `/amr_02/odom`, `/amr_02/cmd_vel`, … |
| TF frames | `odom → base_link → …` | `amr_02/odom → amr_02/base_link → …` |
| Spawn (world x, y, yaw) | (2.0, 0.0, π/2) | (−5.0, 0.0, π/2) and (9.0, 0.0, π/2) |

`amr_01` keeps the un-namespaced names of the original single-robot twin, so single-robot tools
keep working. All robots share `/tf`, `/tf_static`, `/clock` and the `map` frame. Each robot has its
own publishers and its own `cmd_vel` subscription, so no node can move another robot.
`lite.launch.py` starts one `robot_state_publisher` per robot (same URDF, robot namespace and
`frame_prefix`). The `amr_01` spawn anchors the map (see [the map](#campus-slam-map)); `amr_02`
and `amr_03` stand 7 m to either side, outside the forklift lanes on the central spine, and a scene
test enforces ≥ 3 m between robots, ≥ 2.5 m from lanes and ≥ 3 m from worker paths.

### Robot model and drive

[`robot_model.py`](../../src/amr_lite_sim/amr_lite_sim/robot_model.py) restates no robot facts by
hand. It reads sizes, limits and sensor settings from
[`amr_dimensions.json`](../../src/amr_description/config/amr_dimensions.json). It reads sensor
mounts by composing the URDF's fixed joints (xacro with `gazebo:=false`). The collision envelope is
the chassis plus the front bumper (0.975 × 0.70 m), the same as the Nav2 footprint.

[`drive.py`](../../src/amr_lite_sim/amr_lite_sim/drive.py) is a unicycle model: commands are
clamped to 0.7 m/s and 1.5 rad/s, accelerations to 0.5 m/s² and 1.5 rad/s², a command older than
0.5 s (the controller's timeout) counts as zero, and the pose is integrated along the exact arc.
Odometry is the exact pose relative to the spawn, the same convention `diff_drive_controller` uses
(odom starts at the spawn pose). It has no noise and no drift. Wheel joint rates use the calibrated
`odometry_wheel_separation` (0.5258 m), the same value the Gazebo controller uses.

### Collisions and contacts

Contacts are 2D convex-polygon tests (separating axes,
[`geometry.py`](../../src/amr_lite_sim/amr_lite_sim/geometry.py)) of a moving robot's footprint
against structure in the body band (ground clearance to robot top), user obstacles, workers (discs
of 0.25 m), forklifts and other AMRs. On contact the engine bisects the step to the last
collision-free fraction, moves the robot there and stops it: state `blocked`, reason
`contact:<id>`, one `contact` event, and one `released` event when it backs away. This is a
geometric stop: no pushing, slip or tipping.

### LiDAR

Both scanners use the beam layout of the Gazebo `gpu_lidar` sensors they replace:

| Scanner | Frame (in `base_link`) | Beams | Range | Rate |
|---|---|---|---|---|
| Front | `laser_frame` (0.44, 0, 0.213) | 361 over 180° | 0.08–20 m | 15 Hz |
| 360° on the mast | `top_laser_frame` (−0.38, 0, 0.48) | 720 over 360°, no duplicated ±π beam | 0.12–20 m | 10 Hz |

[`lidar.py`](../../src/amr_lite_sim/amr_lite_sim/lidar.py) is a 2D ray cast by polar
rasterisation, with no rendering. At start-up the scene is sliced into segments at each scanner's
mount height. Per scan, segments out of range or facing away are culled, each remaining segment is
converted into the interval of beam indices it subtends, and only those (segment, beam) pairs are
intersected, so the cost follows depth complexity rather than beams × segments (about 0.4 ms per
720-beam scan; equal to a brute-force ray cast within 1 µm,
`test_lidar_matches_brute_force_with_dynamic_objects`). Moving bodies are added per scan: workers,
forklifts, obstacles taller than the scan plane, and other AMRs for the front scanner only (the
mast scanner at 0.48 m looks over robot bodies, sensed up to 0.455 m). Output follows Gazebo and
REP 117: `+inf` for no return, `-inf` below minimum range. Gaussian range noise is optional
(`lidar_noise_stddev`, default 0; the mapping launch turns it on).

### Workers, forklifts and the safety scanner

With `profile:=operations` (the default), the scene's agent section supplies 16 workers and
3 forklifts (EMP-1..3), ported from the ATLAS prototype
([`agents.py`](../../src/amr_lite_sim/amr_lite_sim/agents.py)) and stepped at 50 Hz. Workers walk
their routes with task stops (scan, pick, inspect, …), wait for vehicles, side-step objects and
never step into structure or a body; forklifts drive one-way lane loops with the prototype's
protective field, following and yielding. `mapping` and `empty` create no agents. With a fixed
`seed` (default 7) the world is deterministic for a given command log. How people make room for
AMRs and forklifts yield to them is in [fleet traffic](fleet-traffic.md).

The engine also provides each AMR's simulated personnel safety scanner
([`world.py`](../../src/amr_lite_sim/amr_lite_sim/world.py)), for people only and independent of
Nav2:

| Field | Size | Effect |
|---|---|---|
| Protective | v²/(2 · 0.5 m/s²) + 0.3 m ahead of the bumper (0.66 m at 0.6 m/s) | person inside → safe stop at 1.5 m/s² (`protective_stop:<id>`); the stop resets only when the standstill warning field (1.3 m) is clear |
| Warning | protective + 1.0 m | person inside → speed limited to 0.3 m/s |
| Rotation | circumscribed radius + 0.15 m | in-place turn refused while a person is inside (`rotation_stop:<id>`) |

The field is evaluated for every object and reported in world state (`field_state`,
`field_length`). Only people trigger the stop. User obstacles and forklifts are left to Nav2 and to
the contact stop.

### User obstacles

`/lite_sim/add_obstacle` accepts the kinds of the scene's `obstacle_catalogue`: cone
(0.42 × 0.42 × 0.70 m), box (0.62 × 0.52 × 0.50 m) and pallet (1.22 × 1.02 × 1.10 m). It refuses,
with a reason, positions outside the building interior (0.3 m margin) or overlapping structure,
another obstacle, a robot, a forklift or a person. Accepted obstacles get ids `obstacle_0001`, …
and appear in the latched `/lite_sim/obstacles` and in world state; `remove_obstacle` with an empty
id clears all. The engine generates no temporary objects of its own. The Gateway exposes both
services as REST commands.

### Battery

[`battery.py`](../../src/amr_lite_sim/amr_lite_sim/battery.py) integrates a deliberately simple
energy model on simulation time, so a paused or slowed engine drains nothing extra. Discharge is
35 W + 175 W per m/s + 40 W per rad/s (about 140 W cruising at 0.6 m/s). A robot stationary for 2 s
within 0.8 m of a `charging` station charges at 500 W up to 80 %, tapering linearly to 10 % of that
at 100 %. The 1 kWh pack starts at 90 % (`battery_initial` overrides per robot, e.g.
`amr_01:80,amr_02:15`). World state carries percent, energy, charging flag, station and remaining
time (from a 120 s moving average of the draw); `charging_started`/`charging_stopped` are events.
The battery never stops a robot; the Gateway raises low and critical alerts (see
[operations](operations.md)). The values are configuration, not a measured vehicle.

## Compiled scene

### One scene for every consumer

[`compile.mjs`](../../src/atlas_scene/compiler/compile.mjs) combines
[`atlas_campus.mjs`](../../src/atlas_scene/compiler/atlas_campus.mjs), the ATLAS prototype's
builder code (seed 42930) with only its DOM writes removed, so the geometry matches the prototype
instance for instance, and
[`campus_navigation.mjs`](../../src/atlas_scene/compiler/campus_navigation.mjs), what the live twin
adds: building shell, spawns, 16 stations, industrial cameras, navigation corridors and capacity-1
aisles. It writes [`config/atlas_campus.scene.json`](../../src/atlas_scene/config/atlas_campus.scene.json)
and a byte-identical copy in
[`web/digital-twin/public/scene/`](../../web/digital-twin/public/scene/atlas_campus.scene.json);
`--check` fails if either differs from a fresh compile.

The file carries `geometry_sha256` (layers and solids) and `scene_sha256` (whole file), computed
identically in JavaScript and Python. [`scene.py`](../../src/atlas_scene/atlas_scene/scene.py)
refuses a file whose hashes do not match, so a hand-edited or stale scene fails loudly. The engine
reports its scene hash in world state and diagnostics, and the browser refuses live geometry whose
hash differs from the engine's.

| Section | Content |
|---|---|
| `layers` | instanced primitives (cube, cylinder, sphere) per layer: `ground`, `architecture`, `roof`, `racks`, `cargo`, `equipment`, `markings`, `routes`, `deco`, `enclosure`, `walls_west/east/north/south` |
| `solids` | the prototype's object envelopes (racks, floor pallets, conveyor, production cells, tables, stairs, fence, chargers, pillars, extinguishers) |
| `building` | interior bounds (x ±72.65, y −53.5…53.65), shell description, dock doors |
| `agents`, `lanes` | worker definitions and task acts; forklifts and their one-way lane loops |
| `spawns`, `stations`, `cameras` | robot spawns (`active` flag), mission stations (charging, pickup, dropoff), industrial camera mounts |
| `navigation`, `obstacle_catalogue` | corridors with capacity, keep-out tags; placeable obstacle kinds |
| `coordinates`, `zones`, `views` | axis convention, zone labels, camera presets |

### What is physical

`scene.py` provides `slice_polygons(height)` (outlines at one height: the scanner slices) and
`band_polygons(z_low, z_high)` (everything in a height band: collision for bodies and people). The
layers `ground`, `markings`, `routes` and `roof` are never solid. Each prototype solid is the
object's full envelope, which stops bodies and is seen by floor scanners, as in the prototype's own
traffic code: a rack block is one closed outline, not a set of thin uprights.

The building shell has the physical `enclosure` (0–3 m; west, east and north walls 0.7 m thick,
dock wall 0.25 m between eight dock doors) and the upper walls `walls_<side>` (3 m to the 14 m roof
line, lintels over the doors). The upper walls lie above every simulated band (bodies ≤ ~0.5 m,
people 1.8 m, forklifts 2.0 m, scanners 0.21/0.48 m), so they change no collision, scan or map
(`test_upper_walls_change_no_simulated_band`), and the browser may cut them away per view.

### Coordinates

| Frame | Convention |
|---|---|
| ROS `world` (scene, engine, Gateway) | x east, y north, z up; metres, radians |
| WebGL / Three.js | X = x, Y = z, Z = −y; yaw is the same number (`web/digital-twin/src/atlas/coords.ts`) |
| `map` (SLAM, AMCL, Nav2) | `map = R(yaw) · world + (x, y)` from [`campus_registration.json`](../../src/amr_navigation/maps/campus_registration.json): yaw −π/2, offset (0, 2) |

The map frame is anchored at the `amr_01` spawn, where SLAM took its first scan. `amr_01`
therefore starts at map (0, 0, 0). Map +x points to world north and map +y to world west. The
registration is used only for Nav2 plans, mission goals and initial poses. It is never published
as TF.

## Campus SLAM map

```mermaid
flowchart TD
  SURVEY["lite_survey<br/>58-waypoint plan"] -->|"/cmd_vel"| ENG["lite_sim, mapping profile<br/>amr_01 only · noise 1 cm · RTF 3"]
  ENG -->|"/top_scan"| RELAY["free_space_relay<br/>+inf → 19.99 m"]
  RELAY -->|"/top_scan_mapping"| SLAM["SLAM Toolbox<br/>odometry poses"]
  ENG -->|"/odom, /tf"| SLAM
  SLAM --> SAVE["save_map.sh"]
  SAVE --> REG["register_campus_map.py<br/>checks against the scene"]
  REG --> MAP["campus.yaml / .pgm<br/>+ registration + provenance"]
```

### How it was produced

`lite_mapping.launch.py` starts the engine with `amr_01` only (other robots would be mapped as
walls), no agents and 1 cm range noise; `free_space_relay`; SLAM Toolbox with
[`slam_params_campus.yaml`](../../src/amr_lite_sim/config/slam_params_campus.yaml); and, with
`survey:=true`, the survey driver [`survey.py`](../../src/amr_lite_sim/amr_lite_sim/survey.py). The
driver follows [`campus_survey.json`](../../src/amr_lite_sim/config/campus_survey.json) (58
world-frame waypoints at 0.6 m/s through every corridor and middle-block rack aisle, back to the
start) in rotate-then-drive legs on wheel odometry. It stops while the front scanner sees something
within 0.6 m and refuses to turn while the 360° scanner shows anything within 0.66 m.

The installed map came from a ~1.7 km survey at 3× real time on an otherwise idle machine.
[`campus_provenance.json`](../../src/amr_navigation/maps/campus_provenance.json) records the
survey, file hashes, SLAM error against ground truth (max 2.9 cm) and the superseded candidates.
The map (0.05 m cells) is SLAM output only, with no occupancy derived from the scene geometry.

### Why these SLAM settings

| Setting | Value | Reason |
|---|---|---|
| `use_scan_matching`, `do_loop_closing` | false | With exact lite odometry, scan matching made the pose worse in this mirrored campus of identical rack ends. On a short plan it drifted 1.9–3.7 m, against 0.000 m with matching off. Loop closing snapped onto the wrong aisle (an 8.7 m jump). Each scan is placed at its odometric pose. |
| `scan_topic` | `/top_scan_mapping` (360° scanner via the relay) | The 360° scanner sees every solid. AMCL therefore uses `/top_scan` too (`amcl_scan_topic` in `lite_navigation.launch.py`), because it must use the sensor the map was built from. |
| Free-space relay + `max_laser_range` 19 m | relay writes 19.99 m | Karto ignores `+inf` readings, so open floor beyond range was never cleared and the north rack aisles stayed unknown. A relayed beam just under maximum clears free space up to 19 m and never marks an endpoint. Navigation and costmaps keep the unmodified scans. |
| `lidar_noise_stddev` | 0.01 m during the survey (mapping launch default) | Exact ranges land exactly on wall faces. Karto sizes its grid as round(extent / resolution), so returns on the two maximum faces fell one cell outside the grid and the north and west walls were missing. AMCL then diverged by 5.5 m in the north corridor. With noise, returns straddle the faces. |
| `loop_search_maximum_distance` / `loop_search_space_dimension` | 1.5 m / 3.0 m | Inherited from the warehouse profile, where 3 m / 8 m closed loops onto an identical aisle 4.2 m away. Inactive here while loop closing is off. |
| `map_update_interval` | 5 s | 150 × 115 m grid. |

A survey must run on an otherwise idle machine. Asynchronous SLAM skips scans under CPU load, and
one candidate map was rejected because about 13 % of its scans were skipped and a station fell on
an unknown cell.

### Verification gate

[`register_campus_map.py`](../../src/amr_lite_sim/scripts/register_campus_map.py) takes the
inverse spawn pose as the candidate transform. It accepts the transform only if the map agrees with
the scene at the 0.48 m scan plane:

| Check | Limit | Installed map |
|---|---|---|
| Occupied cells: median distance to scene geometry | ≤ 0.05 m | 0.02 m (p90 0.04 m) |
| Occupied cells within 0.10 m | ≥ 95 % | 100 % |
| Free cells inside solids | ≤ 0.5 % | 0 % |
| Coverage of the scene's walls and solids | ≥ 80 % | 99.2 % |
| Each enclosure wall mapped along its inner face (minimum over walls) | ≥ 80 % | 95.6 % (N 98.8, S 100, W 100, E 95.6) |

The per-wall enclosure check was added after a map that passed the other checks was missing two
whole walls (faces outside the image count as missing). The Gateway and
`lite_navigation.launch.py` refuse an unverified registration.

### Findings carried over from the Gazebo warehouse

- **Rendering defect.** Gazebo's `gpu_lidar` on Mesa zink-over-NVK rendered only the forward
  camera face of a wide scanner: the front scanner was blind beyond ±45°, the 360° scanner in
  52–68 % of its beams, and wrong-depth returns drew phantom walls across the aisles. Most SLAM
  drift then blamed on odometry and the matcher came from this defect.
  `amr_description/launch/sim.launch.py` now sets `NOUVEAU_USE_ZINK=0`; the lite scanners render
  nothing and are unaffected.
- **Odometry calibration.** Gazebo's wheels bear on their inner rims, so odometry under-reported
  in-place rotation by 9.35 %. `amr_dimensions.json` carries `odometry_wheel_separation` = 0.5258 m
  (0.58 × 0.9065) for the controller; the lite engine uses it for wheel joint rates.
- **Second scanner.** The front scanner sees at most about ±98° before the chassis occludes it, so
  people approaching from the side or rear were invisible. An elevated 360° scanner on a mast (scan
  plane 0.48 m, above every robot part) was preferred to a rear scanner, which would still leave a
  blind wedge beside the chassis. Each scanner has its own Nav2 obstacle layer, so the mast
  scanner's clearing rays cannot erase low obstacles only the front scanner sees.

## Design decisions

- **Gazebo was replaced by a kinematic engine.** With the full stack and a browser open, Gazebo ran
  at RTF 0.24, so an AMR commanded to 0.45 m/s moved 0.13 m/s of wall-clock speed. The lite engine
  holds RTF 1.0 at a fraction of the CPU and leaves the GPU idle. The twin needs correct geometry,
  sensor geometry and timing, not contact dynamics.
- **There is one scene and nothing is restated.** The engine, the Gateway, the browser, the
  campus graph and the optional Gazebo validation world all derive from the same compiled file, and
  hashes are checked at every boundary. Robot facts come from the URDF and `amr_dimensions.json`.
- **Timing is set by the wall clock, never by consumers.** Overload shows up as a lower measured
  RTF, never as an irregular step or sensor rate.
- **The root robot keeps the root names.** Single-robot tools and the validated `nav2_params.yaml`
  run unchanged on `amr_01`. The other robots get rewritten copies (see [routing](routing.md)).
- **The safety scanner lives in the engine and covers people only.** A real safety scanner acts
  independently of navigation. Without it, people stepping in front of an AMR faster than Nav2
  could react caused contacts. Objects and forklifts stay with Nav2 and the contact stop, so the
  engine does not mask navigation defects.
- **SLAM runs on odometry poses.** This is a property of the simulator: exact odometry in a
  repetitive layout. It is not a recommendation for a real robot, which would need scan matching
  and more distinctive features.

## Configuration and commands

`lite_sim` parameters (set by `lite.launch.py`):

| Parameter | Default | Meaning |
|---|---|---|
| `profile` | `operations` | `operations` (16 workers, 3 forklifts), `mapping` or `empty` (no agents) |
| `real_time_factor` | 1.0 | target RTF; the loop period is `step / real_time_factor` |
| `step`, `max_catch_up_steps` | 0.01 s, 25 | fixed step; backlog beyond 25 steps is dropped as overruns |
| `robots`, `root_robot` | `all`, `amr_01` | active spawns to instantiate (or a comma-separated subset); robot on root names |
| `scene_file`, `seed` | installed scene, 7 | alternative compiled scene; random seed of agents and noise |
| `lidar_noise_stddev` | 0.0 (0.01 in `lite_mapping`) | Gaussian range noise, m |
| `battery_capacity_wh`, `battery_initial_pct`, `battery_charge_w`, `battery_initial` | 1000, 90, 500, empty | battery model |
| `odom_rate`, `imu_rate`, `clock_rate`, `world_state_rate`, `ground_truth_rate` | 50, 50, 100, 30, 20 Hz | output rates |
| `start_paused` | false | start with the world frozen |

| Launch file | Starts | Main arguments |
|---|---|---|
| `lite.launch.py` | engine + one `robot_state_publisher` per robot | `profile`, `real_time_factor`, `robots`, `lidar_noise_stddev`, `battery_initial` |
| `lite_twin.launch.py` | `lite` + Gateway | as above |
| `lite_navigation.launch.py` | `lite_twin` + one Nav2 stack per robot, `fleet_tracker`, `nav_watchdog` | `navigation_robots`, `map`, `registration`, `amcl_scan_topic` (`/top_scan`), `stack_stagger` (10 s) |
| `lite_mapping.launch.py` | engine (`amr_01`, mapping) + relay + SLAM Toolbox (+ survey) | `survey`, `plan`, `real_time_factor`, `lidar_noise_stddev` (0.01) |

`infrastructure/atlas.sh start` runs `lite_navigation.launch.py` with `ATLAS_LAUNCH_ARGS`; build
with the project `.venv` as described in the [development guide](../guides/development.md).

```bash
ros2 launch amr_lite_sim lite_navigation.launch.py            # full twin; robots:=amr_01 for one AMR
ros2 launch amr_lite_sim lite_twin.launch.py profile:=empty   # engine + Gateway, no Nav2, no agents
ros2 launch amr_lite_sim lite_mapping.launch.py survey:=true real_time_factor:=3.0   # idle machine only
bash src/amr_navigation/scripts/save_map.sh /absolute/path/campus_candidate          # while SLAM runs
python3 src/amr_lite_sim/scripts/register_campus_map.py --map /absolute/path/campus_candidate.yaml --output /tmp/reg.json
node src/atlas_scene/compiler/compile.mjs && node src/atlas_scene/compiler/compile.mjs --check
python3 src/amr_lite_sim/scripts/check_scan_geometry.py --output /tmp/scan.json      # live scans vs scene
python3 src/amr_lite_sim/scripts/validate_fleet.py --output /tmp/fleet.json          # topic/TF/command isolation
python3 src/amr_lite_sim/scripts/export_robot_cameras.py --check                     # onboard camera mount vs URDF
```

After editing the ATLAS builders or `campus_navigation.mjs`, recompile the scene and re-verify
the registration (a building change may need a new survey); the campus graph records the scene hash
and is checked separately (see [routing](routing.md)).

## Measured behaviour

Measured on a 4-core / 8-thread laptop (i5-10300H); full numbers are in
[validation](../validation.md).

| Measure | Result |
|---|---|
| RTF, one AMR navigating, browser open | 1.000 (Gazebo stack before: 0.24); largest `/clock` gap 22 ms |
| Topic rates under load | `/scan` 15.00, `/top_scan` 10.00, `/odom` 50.00, `/imu/data` 50.00 Hz |
| Engine cost | 1.3 ms per step mean (p99 3.0 ms) with 16 workers, 3 forklifts and safety checks; 0.17–0.20 GiB |
| Straight cruise (Nav2 `desired_linear_vel` 0.60 m/s) | 0.600 m/s in engine state |
| Published scans vs scene (`check_scan_geometry.py`, robot moving) | median and p90 point distance 0.02 m (one grid cell) |
| Lite vs Gazebo `gpu_lidar`, same scene, 6 poses (`compare_gazebo_lidar.py`) | median \|Δr\| 1–8 mm; \|Δr\| ≤ 5 cm on 79–100 % of beams (the rest at grazing incidence) |
| Lite vs Gazebo drive | 0 → 0.49 m/s in 0.95 s vs 0.97 s; steady 0.500 m/s in both |
| Map: SLAM vs ground truth over the survey | max 2.9 cm |
| Three robots, isolation (`validate_fleet.py`) | independent topics and TF, idle robots moved 0.0 m while another drove, AMCL within 0.25 m |
| Three Nav2 stacks + browser on the same laptop | RTF about 0.6 when introduced (CPU-bound in Nav2, not the engine); see [operations](operations.md) for current tuning |

### Known limitations

- Kinematic physics: no slip, tipping or pushing; contacts are geometric stops. In combined arcs
  Gazebo's odometry shows a 13 % lower yaw rate (wheel contact); physical studies belong in the
  Gazebo validation world.
- Ideal 2D LiDAR: no divergence, reflectivity or motion distortion; noise is off outside mapping.
- No camera images from the engine; onboard and industrial images come from the browser-based
  render worker (see [perception](perception.md)).
- The campus map relies on perfect odometry and does not represent a real robot's SLAM here. AMCL
  can sit about 0.5 m off along the long, repetitive rack aisles.
- Idealised safety scanner (rectangular fields, perfect person detection, no response time);
  scripted workers and forklifts.
- The registration records the scene hash it was verified against but nothing re-checks it at run
  time: re-run `register_campus_map.py` after scene changes.

## Legacy Gazebo package

[`src/amr_simulation`](../../src/amr_simulation) holds the original Gazebo Harmonic warehouse (a
procedural 30 × 20 m world from `config/warehouse_layout.json`, four scenario worlds, the
`HumanSystem` pedestrian plugin and its validation scripts) and `gazebo_validation.launch.py`,
which builds a simplified campus world from the compiled scene with a LiDAR-only AMR for comparison
with the lite scanners. No default entry point starts it: `infrastructure/atlas.sh start` and every
`amr_lite_sim` launch file start no Gazebo process, and `lite_navigation.launch.py` passes
`simulation_backend:=lite` to the command guard (whose own default is still `gazebo`).

The package still has to be built. `digital_twin_gateway`, `amr_navigation` and `amr_route_planner`
declare it as a dependency. The Gateway reads `warehouse_layout.json` for its `world_id` and world
frame, and the warehouse route graph records its files as sources. Building it requires the
Gazebo Sim 8 development packages (`gz_sim_vendor`). Treat it as optional tooling, not part of the
runtime.

## Source files

| Concept | Path |
|---|---|
| Engine node: loop, time, topics, services, diagnostics | [`src/amr_lite_sim/amr_lite_sim/node.py`](../../src/amr_lite_sim/amr_lite_sim/node.py) |
| World: robots, contacts, safety scanner, obstacles, sensing | [`src/amr_lite_sim/amr_lite_sim/world.py`](../../src/amr_lite_sim/amr_lite_sim/world.py) |
| Drive, robot model, LiDAR, 2D geometry | [`drive.py`](../../src/amr_lite_sim/amr_lite_sim/drive.py), [`robot_model.py`](../../src/amr_lite_sim/amr_lite_sim/robot_model.py), [`lidar.py`](../../src/amr_lite_sim/amr_lite_sim/lidar.py), [`geometry.py`](../../src/amr_lite_sim/amr_lite_sim/geometry.py) |
| Workers and forklifts, battery, fleet naming | [`agents.py`](../../src/amr_lite_sim/amr_lite_sim/agents.py), [`battery.py`](../../src/amr_lite_sim/amr_lite_sim/battery.py), [`fleet.py`](../../src/amr_lite_sim/amr_lite_sim/fleet.py) |
| Fleet tracking for costmaps, Nav2 bringup watchdog | [`fleet_scan.py`](../../src/amr_lite_sim/amr_lite_sim/fleet_scan.py), [`nav_watchdog.py`](../../src/amr_lite_sim/amr_lite_sim/nav_watchdog.py) |
| Survey driver, free-space relay | [`survey.py`](../../src/amr_lite_sim/amr_lite_sim/survey.py), [`free_space_relay.py`](../../src/amr_lite_sim/amr_lite_sim/free_space_relay.py) |
| Launch files; campus SLAM profile and survey plan | [`src/amr_lite_sim/launch/`](../../src/amr_lite_sim/launch), [`src/amr_lite_sim/config/`](../../src/amr_lite_sim/config) |
| Tools (scan geometry, Gazebo comparison, registration, fleet checks, perf probes); tests | [`src/amr_lite_sim/scripts/`](../../src/amr_lite_sim/scripts), [`src/amr_lite_sim/test/`](../../src/amr_lite_sim/test) |
| Engine messages and services | [`src/amr_lite_interfaces`](../../src/amr_lite_interfaces) |
| Scene compiler and sources; compiled scene | [`src/atlas_scene/compiler/`](../../src/atlas_scene/compiler), [`atlas_campus.scene.json`](../../src/atlas_scene/config/atlas_campus.scene.json) |
| Scene loader, slicing, hashes | [`src/atlas_scene/atlas_scene/scene.py`](../../src/atlas_scene/atlas_scene/scene.py) |
| Scene tests, wall audit | [`src/atlas_scene/test/test_scene.py`](../../src/atlas_scene/test/test_scene.py), [`src/atlas_scene/scripts/audit_walls.py`](../../src/atlas_scene/scripts/audit_walls.py) |
| Campus map, registration, provenance | [`src/amr_navigation/maps/`](../../src/amr_navigation/maps) |
| Robot dimensions and sensor settings | [`src/amr_description/config/amr_dimensions.json`](../../src/amr_description/config/amr_dimensions.json) |
| Legacy Gazebo package | [`src/amr_simulation`](../../src/amr_simulation) |

*Replaces: PHASE_6_LITE_RUNTIME.md (engine, scene, sensor validation, campus SLAM), PHASE_5_1_REMEDIATION.md (LiDAR rendering, odometry, mapping, sensor architecture), PHASE_7_MULTI_AMR_VISION.md (section "Multi-AMR").*
