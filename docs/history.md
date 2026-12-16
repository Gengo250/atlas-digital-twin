# Project history

How the ATLAS digital twin was built, one entry per development phase, and where each subject is documented now.
The design documents used to be organised by phase; they were consolidated into topic documents in December 2026
(see the table at the end). Commit hashes refer to this repository's history, which was filtered out of the
original workspace repository in the repository split (older notes may cite pre-split hashes).

## Timeline

### Before Phase 1 — robot model and Gazebo warehouse (2026-09 to 2026-10)

The AMR model (`amr_description`: URDF/Xacro, STL meshes, Blender source, ros2_control) and a procedurally
generated Gazebo warehouse with scenarios (`amr_simulation`) came first (`fa32806`, `34682da`, `5b3a3a2`). Both
packages are still in the repository; Gazebo survives only as an optional headless validation mode.

### Phase 1 — digital-twin foundation (2026-10-13)

First read-only path from Gazebo to the browser: ROS bridges and ros2_control → an rclpy Gateway with
synchronised Pydantic state → FastAPI HTTP and bounded WebSocket snapshots → JSON-Schema-validated TypeScript in
Chromium (`4561909`). The architecture, protocol and development documents started here. Now:
[architecture.md](architecture.md), [reference/protocol.md](reference/protocol.md).

### Phase 2 — 3D visualisation and telemetry storage (2026-10-17)

A Three.js viewer rendered the warehouse and the AMR from the same compiled scene as Gazebo, through a scene API.
An independent Recorder stored `/odom` and `/imu/data` in Mosaico and read them back after restarts (`dc998c3`,
`cc7e103`). The Recorder was later extended to the lite runtime and Docker Compose storage. Now:
[subsystems/recording.md](subsystems/recording.md).

### Phase 3 — real-time synchronisation (2026-10-23)

The 3D scene followed Gazebo world ground truth (robot and three workers), with versioned state, simulation epochs
and odometry kept as a separate diagnostic (`e882d58`). Little of this design remains: the lite runtime's world
state replaced it. Now: [architecture.md](architecture.md).

### Phase 4 — autonomous navigation (2026-10-23/24)

`amr_navigation` added SLAM Toolbox mapping, saved-map AMCL, Nav2 and the `navigation_command_guard`, the only
writer of the robot's velocity command (`48302b1`, `2613923`). The guard and the Nav2 configuration are still the
core of navigation. Now: [subsystems/simulation.md](subsystems/simulation.md),
[subsystems/fleet-traffic.md](subsystems/fleet-traffic.md).

### Phase 5 — graph route planning (2026-10-29)

`amr_route_planner` introduced the operational route: a deterministic graph generated from the layout, A* with
turn costs and restrictions, validated against the map and footprint, executed through Nav2
`NavigateThroughPoses` (`4b5470a`). Nav2 still plans the geometry between objectives. Now:
[subsystems/routing.md](subsystems/routing.md).

### Phase 5.1 — SLAM and dynamic-safety remediation (2026-10-30)

Incomplete, drifting SLAM maps and worker contacts outside the sensor field of view. The decisive cause was a
simulated LiDAR rendering defect, not the SLAM tuning; with it fixed (plus an odometry correction, a 360° top
scanner and pedestrian yielding) a candidate map met every registration target and was approved (`666bab3`).
Now: [subsystems/simulation.md](subsystems/simulation.md) (sensors, SLAM),
[subsystems/routing.md](subsystems/routing.md) (registration, simulation-time deadlines).

### Phase 6 — Gazebo-free lite runtime (2026-11-01 to 2026-11-06)

Gazebo ran the full stack at a real-time factor of 0.24, too slow to operate. `amr_lite_sim` replaced it with a
kinematic engine, 2D ray-cast LiDARs, simulated workers and forklifts, and the compiled ATLAS campus: RTF 1.0 with
the browser open and a 12-mission soak with people without contact (`831f6eb`). A follow-up closed the building
walls, raised cruise speed to 0.60 m/s and recorded lite telemetry in Mosaico (`9c3345c`). Now:
[subsystems/simulation.md](subsystems/simulation.md).

### Phase 7 — three AMRs and onboard vision (2026-11-14)

Three robots (`amr_01..03`) with isolated namespaces and Nav2 stacks, and a YOLO26n detector fine-tuned only on
synthetic frames rendered from the twin, annotated from an instance-ID pass. The browser showed real boxes per
robot (`754c92a`, camera switching fix `a360de7`). Now: [subsystems/perception.md](subsystems/perception.md),
[architecture.md](architecture.md).

### Phase 8 — fleet coordination and forklift traffic (2026-11-15)

Three robots sent to one charger collided and stayed in contact, because nothing coordinated shared destinations
and robots were partly invisible to each other's scanners. A fleet costmap layer and a Gateway coordinator with
station and corridor reservations fixed it (`b406fb8`); forklift–AMR deadlocks and stop-and-go were fixed with
hysteresis, keep-clear intervals and AMR right of way (`f7a34e4`). Now:
[subsystems/fleet-traffic.md](subsystems/fleet-traffic.md).

### Phase 8.1 — navigation stability with people (validated 2026-12-04)

A robot and a worker in a 2.26 m rack aisle could block each other until Nav2 failed the mission. Workers now
yield with hysteresis and leave the space a robot needs; the coordinator handles person conflicts too, with no
safety mechanism weakened. Landed with Phase 8.2 (`0d3ede6`). Now:
[subsystems/fleet-traffic.md](subsystems/fleet-traffic.md).

### Phase 8.2 — graph routes in missions (validated 2026-12-04)

Missions sent from the console travel on a campus-graph route, with corridor reservations that follow the route
and bounded replanning when known obstacles close lanes; with no route left the mission is `blocked` with a
reason (`0d3ede6`). Now: [subsystems/routing.md](subsystems/routing.md).

### Phases 9–14 — MVP completion (2026-12-06/07)

Delivered in one commit (`b78da1e`), validated against the MVP requirements:

| Phase | Goal and outcome | Documented in |
|---|---|---|
| 9 Perception in operations | 8 fixed + 3 onboard cameras, ByteTrack, ground projection with uncertainty, coverage, zone occupancy, visual restrictions driving replans | [subsystems/perception.md](subsystems/perception.md) |
| 10 Persistence, replay, alerts | operational PostgreSQL, event contract, history and read-only replay, alert lifecycle, S3 media | [subsystems/operations.md](subsystems/operations.md) |
| 11 Application management | argon2id sessions, RBAC, audit, versioned configuration, simulated battery, Portuguese console | [subsystems/operations.md](subsystems/operations.md) |
| 12 Scenarios and observability | isolated scenario runner with failure injection and A/B/C variants, Prometheus/Grafana, nav watchdog | [subsystems/operations.md](subsystems/operations.md) |
| 13 Stability and validation | acceptance A–J, performance profiling (5 FPS met under three-AMR load), dataset and model experiments, model registry | [validation.md](validation.md), [subsystems/perception.md](subsystems/perception.md) |
| 14 Reproducible deployment | `infrastructure/atlas.sh`, Compose with pinned images, 30-step browser E2E | [guides/deployment.md](guides/deployment.md) |

Outcome: 18 of 22 requirements validated on the simulated campus, 4 implemented but not fully validated, the
blockage-event recall target (≥ 90 %) not yet met (0.79).

### Phase 15 — camera management and AMR vision fix (2026-12-07)

Only one camera appeared in the console and onboard detections vanished, because perception read the robot list
once at start and treated its command-line selection as the camera catalogue. All eleven cameras are now always
registered, inference is separate from registration, settings persist in the Gateway, and four fixed cameras were
re-aimed, which brought blockage-event recall to 0.92 / 1.00 (`8224511` … `7452bc4`). A hold-cycle defect of the
fleet coordinator found by the start-order tests was fixed (`a0c9b0d`). Now:
[subsystems/perception.md](subsystems/perception.md), [subsystems/fleet-traffic.md](subsystems/fleet-traffic.md).

### Repository split, UI palette and documentation consolidation (2026-12-12 to 2026-12-15)

The digital twin was filtered out of the original ROS 2 workspace repository into this one (`a10f8a4`), and
`atlas.sh` learned to bootstrap a fresh clone (`cbda462`). The web interface moved to graphite and signal-blue
design tokens while the 3D world kept its colours, since the detector was trained on renders of it (`cb05e0b`).
Legacy Gazebo outputs, the diagnostics page and superseded reports were removed (`459c5ad`), and the README was
rewritten around a trailer (`c4c62f0`). Finally the phase documents were consolidated into the topic documents
under `docs/`.

## Former document → where its content lives now

Every file that was in `docs/digital-twin/` and where its content went. The originals stay in git history, for
example:

```bash
git show c4c62f0:docs/digital-twin/PHASE_6_LITE_RUNTIME.md
git show cb05e0b:docs/digital-twin/PHASE_4_NAVIGATION.md   # reports removed earlier (Phases 1–6)
```

| Former document | Now |
|---|---|
| `ARCHITECTURE.md` | [architecture.md](architecture.md) |
| `COMMUNICATION_PROTOCOL.md` | [reference/protocol.md](reference/protocol.md) |
| `DEVELOPMENT.md` | [guides/development.md](guides/development.md) |
| `USER_GUIDE.md` | [guides/user-guide.md](guides/user-guide.md) |
| `DEMONSTRATION_GUIDE.md` | [guides/demo.md](guides/demo.md) |
| `TROUBLESHOOTING.md` | [guides/troubleshooting.md](guides/troubleshooting.md) |
| `PHASE_14_DEPLOYMENT.md` | [guides/deployment.md](guides/deployment.md) |
| `PHASE_6_LITE_RUNTIME.md` | [subsystems/simulation.md](subsystems/simulation.md) |
| `PHASE_5_1_REMEDIATION.md` | SLAM and LiDAR: [subsystems/simulation.md](subsystems/simulation.md); routing parts: [subsystems/routing.md](subsystems/routing.md) |
| `PHASE_5_GRAPH_ROUTING.md` | [subsystems/routing.md](subsystems/routing.md) |
| `PHASE_8_2_GRAPH_MISSIONS.md` | [subsystems/routing.md](subsystems/routing.md) |
| `FLEET_COORDINATION.md` | [subsystems/fleet-traffic.md](subsystems/fleet-traffic.md) |
| `FORKLIFT_AMR_TRAFFIC.md` | [subsystems/fleet-traffic.md](subsystems/fleet-traffic.md) |
| `PHASE_8_1_NAVIGATION_STABILITY.md` | [subsystems/fleet-traffic.md](subsystems/fleet-traffic.md) |
| `PHASE_7_MULTI_AMR_VISION.md` | [subsystems/perception.md](subsystems/perception.md) |
| `PHASE_9_PERCEPTION_INTEGRATION.md` | [subsystems/perception.md](subsystems/perception.md) |
| `PHASE_15_CAMERA_MANAGEMENT_AND_AMR_VISION_FIX.md` | [subsystems/perception.md](subsystems/perception.md) |
| `PHASE_10_PERSISTENCE_REPLAY_ALERTS.md` | [subsystems/operations.md](subsystems/operations.md) |
| `PHASE_11_APPLICATION_MANAGEMENT.md` | [subsystems/operations.md](subsystems/operations.md) |
| `PHASE_12_SIMULATION_OBSERVABILITY.md` | [subsystems/operations.md](subsystems/operations.md) |
| `PHASE_2_STORAGE.md` | [subsystems/recording.md](subsystems/recording.md) |
| `MVP_FINAL_VALIDATION.md` | [validation.md](validation.md) |
| `MVP_REQUIREMENTS_MATRIX.md` | [validation.md](validation.md) |
| `PHASE_13_STABILITY_VALIDATION.md` | [validation.md](validation.md) (dataset and model experiments: [subsystems/perception.md](subsystems/perception.md)) |
| `MVP_PROGRESS.md` | [validation.md](validation.md): findings summarised; the full working log stays in git history |

The `evidence*` directories next to those documents were local outputs (git-ignored) and were never part of the
repository. The Phase 1–4 reports, the Phase 5 and 5.1 validation reports and the Phase 6 plan and Gazebo
diagnostic had already been removed (`459c5ad`); they are in git history at `cb05e0b`.
