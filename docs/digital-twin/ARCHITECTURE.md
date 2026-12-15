# ATLAS digital twin architecture

The twin simulates a 146 × 108 m warehouse campus with three AMRs, forklifts, workers and eleven cameras. A
lightweight engine replaces Gazebo, one Nav2 stack drives each robot, a FastAPI Gateway owns missions, traffic and
restrictions, a perception service runs YOLO26n on rendered camera frames, and two browser applications (the 3D twin
and the operations console) show and command it.

```text
 lite engine (amr_lite_sim) ──ROS──► Nav2 ×3 ◄──goals── Gateway (FastAPI, one process, one ROS context)
        │ world state (sim time)                         │  WorldStore · Traffic/fleet coordinator · MissionRouting
        ▼                                                │  OccupancyManager (zones, hysteresis, fusion)
 perception service (:8100) ── observation batches ─────►│  RestrictionRegistry (STATIC_MAP, SIMULATION_OBSTACLE,
   render worker (headless Chrome, the twin's renderer)  │   VISUAL_OCCUPANCY, MANUAL_RESTRICTION, TEMPORARY_TRAFFIC)
   YOLO26n (GPU) → ByteTrack → ground projection (σ)     │  Ops runtime: events, alerts, missions, auth/RBAC, audit
   → coverage per zone                                   │  async write queue ──► PostgreSQL (operational data)
                                                         │  media ──► S3-compatible object store (evidence frames)
 browser: twin (index.html) + console (ops.html) ◄─WS/REST┘  /metrics ──► Prometheus ──► Grafana
 scenario runner: a second, isolated stack (ROS domain 57, Gateway :8010, perception :8110)
 Mosaico recorder: raw ROS recordings (unchanged, separate from the operational database)
```

Authority stays where it was: the lite engine owns the simulated world (one authoritative state), Nav2 owns motion
and local safety, the Gateway owns missions, reservations and restrictions. Perception only adds evidence: a zone
observed BLOCKED closes graph lanes (virtual obstacles → `MissionRouting.closures`) and triggers a bounded replan;
FREE never authorizes motion, and absence of observation never clears a restriction (STALE / expiry instead). The
operational database is written asynchronously (bounded queue, retry buffer, gap events) so storage failures never
block control. Details: [Phase 9](PHASE_9_PERCEPTION_INTEGRATION.md), [10](PHASE_10_PERSISTENCE_REPLAY_ALERTS.md),
[11](PHASE_11_APPLICATION_MANAGEMENT.md), [12](PHASE_12_SIMULATION_OBSERVABILITY.md),
[13](PHASE_13_STABILITY_VALIDATION.md), [14](PHASE_14_DEPLOYMENT.md); status per requirement in
[MVP_REQUIREMENTS_MATRIX.md](MVP_REQUIREMENTS_MATRIX.md).

Fleet traffic (reservations, yielding, hold-cycle resolution between AMRs and forklifts) is described in
[FLEET_COORDINATION.md](FLEET_COORDINATION.md) and [FORKLIFT_AMR_TRAFFIC.md](FORKLIFT_AMR_TRAFFIC.md); the wire
contracts in [COMMUNICATION_PROTOCOL.md](COMMUNICATION_PROTOCOL.md).

## Lite simulation runtime (Phase 6)

The digital twin runs without Gazebo: `amr_lite_sim` (kinematic engine, 2D ray-cast LiDARs,
ATLAS workers and forklifts, user obstacles) produces `/clock`, odometry, TF and scans for the
unchanged Nav2/AMCL/SLAM stack; the Gateway adds world-state v1 and validated commands; the browser
renders the ATLAS campus (LIVE ROS or DEMO). One compiled scene (`atlas_scene`) feeds all three.
Gazebo remains an optional, headless `gazebo_validation` mode. See
[Phase 6 runtime](PHASE_6_LITE_RUNTIME.md).

## Route planning (Phase 5, 8.2)

`amr_route_planner` sits above Nav2 and never below it. It builds a deterministic
world-frame warehouse graph from the layout. It validates every node and connection
against the approved SLAM map through a verified world → map registration. It plans
with A* or Dijkstra, and it executes routes as `NavigateThroughPoses` objectives. The
existing Nav2 planner/controller and the command guard remain the only path to
`/cmd_vel`. Route state reaches the browser through the existing Gateway
(`/api/v1/routes/*`), never through WebSocket v1/v2. See
[Phase 5 graph routing](PHASE_5_GRAPH_ROUTING.md) and [Phase 8.2 graph missions](PHASE_8_2_GRAPH_MISSIONS.md).

## Three AMRs and onboard-camera vision (Phase 7)

Three operational AMRs (`amr_01` keeps the root topics and frames; `amr_02`, `amr_03` are
namespaced and frame-prefixed), each with its own Nav2 stack and Gateway mission ownership. The
`vision/` workspace renders onboard RGB frames with the twin's own Three.js renderer (headless
Chromium worker, instance-ID pass for ground truth), trains YOLO26n on that synthetic data and
serves live per-robot detections (WebSocket, `sensor_msgs/Image`, `vision_msgs/Detection2DArray`)
to the twin's onboard view. See [Phase 7](PHASE_7_MULTI_AMR_VISION.md).

## Gateway runtime: concurrency and bounded resources

FastAPI lifespan creates one private rclpy Context, one Node and one executor
thread. ROS signal handlers are disabled; Uvicorn owns process signals. ROS
callbacks normalize odometry then replace immutable records under a short lock.
TF, static TF and joint-state subscriptions record receipts and counts only;
they do not forward their arrays or construct a localization transform.

The asyncio publishers wait on timers (telemetry 10 Hz, world state 20 Hz by default), build a snapshot
under the same lock, then serialize it once outside the lock. A capacity-one
asyncio queue belongs to each WebSocket client. A new snapshot replaces an
unsent older snapshot; a blocked send has a 2 s deadline. Each client has its own
sender and receiver task. The API loop never waits for one client's network I/O
while broadcasting to others. Default cap: 64 clients. DDS live queues use depth
1 and best effort; static TF uses reliable/transient-local depth 100, accepting
latched transforms for a Gateway that joins late. No telemetry history is kept.

Shutdown cancels the publisher, closes sockets, stops the executor, joins its
thread, destroys the Node and shuts down its Context. Incoming WebSocket messages
are rejected. Uvicorn receive size/queue are bounded at 4096 bytes/one message.
Duplicate terminal + launch SIGINT signals are coalesced so Uvicorn does not skip
lifespan cleanup. ROS launch retains process termination escalation. Use one
worker, no reload: multiple workers would create multiple independent ROS nodes
and sequences. An executor failure marks ROS offline; API health remains distinct.

## Web applications

`web/digital-twin` is a Vite + TypeScript project with three pages: `index.html` (the 3D twin, LIVE ROS or DEMO,
rendered with Three.js instanced shaders), `ops.html` (the authenticated operations console) and `camera.html` (the
render worker the perception service drives in headless Chromium). The camera worker and the twin share the scene
code (`src/atlas/scene.ts`, `live/LiveScene.ts`, `rig/atlasRig.js`), so the 3D world's colours are fixed: YOLO26n was
trained on those renders. Interface colours live in `src/theme/tokens.css` and `src/theme/palette.ts`.

## Official references consulted

- [rclpy Jazzy executor implementation](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/executors.py)
  and installed Jazzy API signatures for Context/executor shutdown and QoS.
- [ROS 2 Jazzy executors](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html),
  [launch](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Launch-Main.html),
  [tf2](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Tf2.html).
  The documentation host denied automated access to some pages; official source and
  installed launch/rclpy APIs plus real integration tests supplied compatibility checks.
- [Gazebo Harmonic ROS integration](https://gazebosim.org/docs/harmonic/ros2_integration/),
  [ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge).
- [FastAPI lifespan](https://fastapi.tiangolo.com/advanced/events/),
  [WebSockets](https://fastapi.tiangolo.com/advanced/websockets/).
- [Pydantic JSON Schema](https://docs.pydantic.dev/latest/concepts/json_schema/),
  [JSON Schema 2020-12](https://json-schema.org/draft/2020-12).
- [Vite](https://vite.dev/guide/), [TypeScript strict](https://www.typescriptlang.org/tsconfig/strict.html),
  [Three.js installation](https://threejs.org/manual/pages/installation.html),
  [browser WebSocket API](https://developer.mozilla.org/en-US/docs/Web/API/WebSocket).
- [Nav2 Route Server](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/route_server/configuring_route_server/),
  [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox),
  [RMF Web](https://github.com/open-rmf/rmf-web), consulted only for future boundaries.
