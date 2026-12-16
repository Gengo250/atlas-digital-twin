# Architecture

ATLAS is a digital twin of a 146 × 108 m warehouse campus. Three autonomous mobile robots (AMRs) work alongside
forklifts and walking workers. Each AMR navigates with its own Nav2 stack. Eleven cameras watch the floor through a
YOLO26n perception pipeline. Operators see and command everything from two browser applications: a 3D twin and an
operations console.

This page explains how the parts fit together and why they are split the way they are. Each subsystem has its own
page with the details (see [Where to read next](#where-to-read-next)).

- [System at a glance](#system-at-a-glance)
- [Who owns what](#who-owns-what)
- [Runtime processes](#runtime-processes)
- [How data flows](#how-data-flows)
- [Safety layers](#safety-layers)
- [Data and storage](#data-and-storage)
- [Contracts between components](#contracts-between-components)
- [Inside the Gateway](#inside-the-gateway)
- [Web applications](#web-applications)
- [Design decisions](#design-decisions)
- [Repository map](#repository-map)

## System at a glance

```mermaid
flowchart LR
    operator(["Operator"])

    subgraph browser["Browser"]
        twin["3D twin<br/>index.html"]
        console["Operations console<br/>ops.html"]
    end

    subgraph ros["ROS 2 Jazzy"]
        engine["Lite engine<br/>amr_lite_sim"]
        nav["Nav2 × 3<br/>AMCL · planner · controller"]
        guard["Command guard × 3"]
    end

    gateway["Gateway<br/>FastAPI · :8000"]
    perception["Perception service<br/>YOLO26n · :8100"]

    subgraph infra["Infrastructure (Docker)"]
        db[("PostgreSQL")]
        s3[("Object store")]
        prom["Prometheus + Grafana"]
        mosaico[("Mosaico")]
    end

    operator --> twin & console
    twin & console <-->|"REST + WebSocket"| gateway
    twin <-->|"onboard frames"| perception
    gateway <-->|"world state, goals"| ros
    engine -->|"odom, scans, TF, /clock"| nav
    nav --> guard -->|"cmd_vel"| engine
    perception -->|"observations"| gateway
    gateway -->|"world state"| perception
    gateway --> db & s3
    gateway -.->|"metrics"| prom
    ros -.->|"raw topics"| mosaico
```

The design has four layers:

1. **Simulation.** `amr_lite_sim` is a Python + NumPy engine that replaces Gazebo. It moves the robots, the forklifts
   and the workers, casts 2D LiDAR scans, keeps a simulated battery and publishes `/clock`. To Nav2 it looks like a
   real robot.
2. **Navigation.** Three unchanged Nav2 stacks (AMCL, planner, controller), one per AMR. A command guard per robot is
   the only node allowed to write that robot's `cmd_vel`.
3. **Coordination.** The Gateway is a FastAPI process with one ROS node. It owns missions, route selection over the
   campus graph, traffic between robots, restrictions and the operational data. It turns the engine's state into one
   versioned world-state stream for the browsers.
4. **Perception.** The perception service renders camera frames from the twin's own 3D scene, runs YOLO26n and
   tracking, projects detections onto the floor, and posts observations to the Gateway. The Gateway turns them into
   zone occupancy and, when a lane is confirmed blocked, into a route restriction.

## Who owns what

Every decision has exactly one owner. That is the rule that keeps the system predictable when parts fail.

| Concern | Owner | Others may only… |
|---|---|---|
| Positions of robots, forklifts, workers and obstacles | Lite engine | read them (Gateway, browsers, perception) |
| Velocity commands to a robot | That robot's command guard (fed by Nav2) | — nobody else publishes `cmd_vel` |
| Local motion and obstacle avoidance | Nav2 | send, cancel or resend goals (Gateway) |
| Missions, route choice, corridor and station reservations | Gateway | request them over REST (console, twin) |
| Route restrictions (closed graph connections) | Gateway restriction registry | add evidence (perception) or manual closures (operators) |
| What a camera sees | Perception service | display it (console, twin) |
| Users, roles, audit, configuration, history | Gateway + PostgreSQL | read through the authenticated API |

Two consequences follow:

- **Perception adds evidence, it never authorises motion.** A zone seen as BLOCKED can close graph connections and
  trigger a replan. A zone seen as FREE never opens anything by itself, and a camera that stops reporting does not
  clear a restriction: the zone becomes STALE and the restriction stays until its blocking object expires (120 s
  without being observed) or an operator removes it.
- **The Gateway never drives a robot.** Every traffic action (hold, yield, resume) is a Nav2 goal sent, cancelled or
  sent again. Nav2 and the guard keep control of the wheels.

## Runtime processes

Everything runs on one workstation. `infrastructure/atlas.sh` starts each long-running service in its own process
group and writes logs and PIDs to `.runtime/atlas/`.

```mermaid
flowchart TB
    browser(["Browser · Vite dev server :5173"])
    subgraph services["Application services"]
        gw["Gateway :8000<br/>atlas.sh start"]
        svc["Perception service :8100<br/>+ headless Chromium<br/>atlas.sh perception"]
    end
    ros["Lite engine + Nav2 × 3<br/>ROS domain from .env<br/>atlas.sh start"]
    subgraph docker["Docker · atlas.sh infra-up"]
        pg[("PostgreSQL :5433")]
        obj[("Object store :9000")]
        mon["Prometheus :9090<br/>Grafana :3000"]
    end
    iso["Scenario stack, on demand<br/>ROS domain 57 · :8010 · :8110"]

    browser --> gw
    browser --> svc
    svc --> gw
    gw <--> ros
    gw --> pg
    gw --> obj
    mon -.->|"scrapes"| services
    gw -.->|"starts"| iso
```

| Process | Started by | Port | Notes |
|---|---|---|---|
| Lite engine, 3 × Nav2, 3 × guard, Gateway | `atlas.sh start` (`ros2 launch amr_lite_sim lite_navigation.launch.py`) | 8000 | the third Nav2 stack takes about 100 s to activate; missions wait for `fleet_ready` |
| Perception service + render worker | `atlas.sh perception [profile]` | 8100 | GPU optional; the profile sets how many cameras run inference |
| Web dev server | `atlas.sh web` | 5173 | `/` twin, `/ops.html` console |
| PostgreSQL, object store, Prometheus, Grafana | `atlas.sh infra-up` (Docker Compose) | 5433, 9000, 9090, 3000 | Mosaico runs from its own Compose file |
| Isolated scenario stack | the console's Simulation tab | 8010, 8110 | own ROS domain (57), so nothing reaches the live fleet |

Every service binds to `127.0.0.1`. Network exposure is covered in the [deployment guide](guides/deployment.md).

## How data flows

### World state: from the engine to the screen

The engine steps at 100 Hz of simulation time. It publishes odometry, scans, TF and `/clock` for Nav2, and a compact
`WorldState` message (every entity, obstacle and the simulation clock) at 30 Hz on `/lite_sim/world_state`. The
Gateway normalises that message into an immutable snapshot and broadcasts the versioned **world-state v1** JSON at
20 Hz to every WebSocket client: the twin, the console and the perception render worker.

```mermaid
sequenceDiagram
    participant E as Lite engine
    participant N as Nav2 (per AMR)
    participant G as Gateway
    participant B as Browser (twin / console)
    participant R as Render worker
    E->>N: /clock, odom, scan, TF (sim time)
    E->>G: /lite_sim/world_state (30 Hz)
    N->>G: plans, navigation diagnostics
    G->>G: WorldStore snapshot (+ missions, reservations, restrictions, occupancy)
    G-->>B: world-state v1 over /ws/v1/world (20 Hz)
    G-->>R: world-state v1 over /ws/v1/world (20 Hz)
    B->>B: interpolate between snapshots, render at up to 60 FPS
```

Snapshots are latest-value only. A slow client never delays the others: each client has a queue of one, and a newer
snapshot replaces an unsent one (details in [Inside the Gateway](#inside-the-gateway)).

### A mission, end to end

```mermaid
sequenceDiagram
    actor O as Operator
    participant C as Console
    participant G as Gateway
    participant T as Traffic coordinator
    participant N as Nav2 (amr_03)
    participant Q as Command guard
    participant E as Lite engine
    O->>C: AMR-03 → DOCK 7
    C->>G: POST /api/v1/missions
    G->>G: validate, check fleet_ready, pick route on campus graph (A*)
    G->>T: request station, look ahead for narrow corridors
    T-->>G: dispatch (or hold / queue)
    G->>N: NavigateThroughPoses (route waypoints)
    N->>Q: nav_cmd_vel
    Q->>E: cmd_vel (only while safe and localised)
    E-->>G: new poses in world state
    G->>T: step(): progress, conflicts, people, forklifts
    T-->>G: hold / resume / yield actions as goal changes
    G-->>C: mission status, waiting_for, route revision
```

Route selection and replanning are described in [routing](subsystems/routing.md). Reservations, yielding and
deadlock resolution are described in [fleet traffic](subsystems/fleet-traffic.md).

### Perception: from a camera to a replan

```mermaid
flowchart TD
    subgraph service["Perception service"]
        worker["Render worker<br/>twin scene from world-state v1"] -->|"RGB frame"| det["YOLO26n<br/>+ ByteTrack"]
        det --> proj["Ground projection with σ<br/>+ coverage per zone"]
    end
    subgraph gateway["Gateway"]
        occ["Zone occupancy<br/>hysteresis + fusion"] -->|"BLOCKED confirmed"| reg["Restriction registry"]
        reg -->|"closed connections"| route["Mission routing<br/>bounded replan → new Nav2 goal"]
        occ -.->|"no coverage for 3 s"| stale["Zone STALE<br/>restriction kept until expiry"]
    end
    proj -->|"POST observations"| occ
```

The render worker is the same Three.js scene code as the twin, loaded in headless Chromium. That is why the 3D
world's colours must not change: the detector was trained on those renders. Full details are in
[perception](subsystems/perception.md).

## Safety layers

Safety does not depend on the Gateway or on perception being right. Each layer can only make the robot more
cautious than the one above it.

```mermaid
flowchart LR
    gw["Gateway<br/>route choice, reservations, holds"] -->|"goals"| nav["Nav2<br/>costmaps incl. fleet layer"]
    nav -->|"nav_cmd_vel"| guard["Command guard<br/>fresh sensors, localised, single writer"]
    guard -->|"cmd_vel"| eng["Lite engine<br/>people safety fields, contact events"]
```

| Layer | What it guarantees |
|---|---|
| Gateway | no two robots claim the same station or narrow corridor; people and stopped forklifts get right of way; persistent conflicts end in a reported stop, not endless retries |
| Nav2 | local obstacle avoidance; a fleet costmap layer marks the other AMRs' footprints, which the scanners cannot see reliably (the 360° scanner passes over the robots' bodies) |
| Command guard | fail-closed: forwards Nav2's velocity only while both scanners, odometry, the clock and the localisation TF are fresh, the command is within drive limits and no other node publishes `cmd_vel`; otherwise it publishes zero |
| Lite engine | simulates each AMR's safety fields for people (protective field stops, warning field slows) and reports contacts as events |

## Data and storage

| Data | Where it lives | Written by | Read by |
|---|---|---|---|
| Live world state | memory only (latest value) | Gateway `WorldStore` | browsers, render worker |
| Missions, events, alerts, observations, KPIs, users, audit, configuration | PostgreSQL | Gateway, through an async write queue | console (history, replay, indicators, admin) |
| Evidence frames and media | S3-compatible object store | Gateway | console |
| Metrics | Prometheus (scrapes `/api/v1/metrics` and `/api/v1/perception/metrics`) | Gateway, perception | Grafana dashboards |
| Raw ROS topics | Mosaico | `digital_twin_recorder` | offline analysis |
| Scene, zones, route graph, maps | files in git (`atlas_scene`, `amr_route_planner/config`, `amr_navigation/maps`) | build scripts | engine, Gateway, browsers |

Database writes go through a bounded queue with a retry buffer. When PostgreSQL is slow or down, the Gateway records a
gap event and keeps controlling the fleet. Storage never blocks control. See [operations](subsystems/operations.md) and
[recording](subsystems/recording.md).

## Contracts between components

| Boundary | Contract | Defined in |
|---|---|---|
| Engine ↔ Gateway | ROS messages `WorldState`, `EntityState`, `SimEvent`, obstacle services | `src/amr_lite_interfaces` |
| Engine ↔ Nav2 | standard ROS topics (`odom`, `scan`, `top_scan`, `imu/data`, TF, `/clock`, `cmd_vel`) | ROS conventions, per-robot namespaces |
| Gateway ↔ browsers | world-state v1 (WebSocket), command-result v1, REST API under `/api/v1` | Pydantic models → JSON Schema in `shared/schemas` → generated TypeScript types |
| Perception ↔ Gateway | observation batches, source status (`/api/v1/perception/*`) | [protocol reference](reference/protocol.md) |
| Perception ↔ twin | processed onboard frames and detections (`/ws/v1/perception`); optional ROS `Image` and `Detection2DArray` | perception service |

The robots follow one naming rule. `amr_01` keeps the root topics and frames (`/odom`, `base_link`). `amr_02` and
`amr_03` are namespaced and frame-prefixed (`/amr_02/odom`, `amr_02/base_link`).

When a Gateway model that is part of the world state changes, regenerate the JSON Schemas and the TypeScript types.
The render worker validates every world state against the schema and drops states that do not match.

## Inside the Gateway

The Gateway is one Python process with one ROS node. It runs as a single worker with no reload, because more workers
would mean several independent ROS nodes and sequence counters.

```mermaid
flowchart LR
    subgraph rosthread["ROS executor thread"]
        subs["Subscriptions<br/>world state, plans, diagnostics"]
        acts["Nav2 action clients"]
    end
    subgraph loop["asyncio event loop (Uvicorn)"]
        api["REST API"]
        pub["World publisher<br/>20 Hz"]
        cmds["Commands<br/>missions, obstacles"]
        ops["Ops runtime<br/>events, alerts, KPIs"]
    end
    store[("WorldStore<br/>lock + immutable snapshot")]
    writer["DB write queue<br/>(bounded)"]
    subs --> store
    pub --> store
    api --> cmds
    cmds --> acts
    cmds --> store
    ops --> writer
    pub -->|"one queue of 1 per client"| clients["WebSocket clients<br/>(max 64)"]
```

- **One ROS context, one executor thread.** FastAPI's lifespan creates a private rclpy context, one node and one
  executor thread. ROS signal handlers are disabled so that Uvicorn owns process signals.
- **Short critical sections.** ROS callbacks normalise their message and swap an immutable record under a short lock.
  The publisher builds one snapshot per tick under the same lock and serialises it outside the lock.
- **Bounded fan-out.** Each WebSocket client has a sender task, a receiver task and a queue of one. A blocked send
  times out after 2 s. Incoming WebSocket messages are rejected.
- **Bounded resources everywhere.** Live DDS queues use depth 1, best effort; static TF is reliable and
  transient-local so a late Gateway still gets latched transforms. No telemetry history is kept in memory.
- **Clean shutdown.** The publisher is cancelled, sockets closed, the executor stopped and joined, then the node and
  context destroyed. An executor failure marks ROS offline while the HTTP API keeps answering health checks.

The main modules:

| Module | Responsibility |
|---|---|
| `ros/world.py` | engine subscriptions, `Commands` (missions, obstacles, Nav2 goals) |
| `world/store.py` | `WorldStore`: latest-value world state, sessions, sequence numbers |
| `world/traffic.py` | `Traffic`: stations, narrow corridors, conflicts, people and forklift yielding |
| `world/routing.py` | operational route selection and revisions |
| `world/occupancy.py`, `world/restrictions.py` | zone occupancy from observations; restriction registry |
| `ops/` | database, events, alerts, auth and roles, configuration, scenarios, metrics, ops REST API |
| `api/` | FastAPI app, routes, WebSocket fan-out |

## Web applications

`web/digital-twin` is a Vite + TypeScript project with three pages:

| Page | Purpose |
|---|---|
| `index.html` | 3D twin: LIVE (from the Gateway) or DEMO (self-contained). Three.js with instanced shaders; orbit, follow, onboard and fixed-camera views; minimap; mission dispatch |
| `ops.html` | operations console (login required): live map, missions, camera wall, alerts, history, replay, scenarios, indicators, administration |
| `camera.html` | render worker driven by the perception service in headless Chromium; shares the scene code with the twin |

Interface colours come from `src/theme/tokens.css` and `src/theme/palette.ts`. The 3D world's colours
(`src/atlas/rig`, `src/atlas/live`, `src/atlas/scene.ts`) are fixed because the detector was trained on them.

## Design decisions

| Decision | Why |
|---|---|
| A lite engine instead of Gazebo | On the reference laptop the Gazebo stack ran at a real-time factor of 0.24 (one AMR, browser open); the lite engine runs the same stack at 1.0 with a fifth of the CPU, because it casts 2D LiDAR rays instead of rendering sensors, and 2D scans are all Nav2 and AMCL need. Gazebo remains as a legacy validation path (`src/amr_simulation`). |
| One compiled scene for everything | The engine, the Gateway, the browsers and the camera renderer all load `atlas_scene`, so walls, racks, zones and stations agree to the centimetre. |
| Unchanged Nav2 per robot | Standard, well-tested navigation; the project adds coordination above it and a guard below it, never inside it. |
| Coordination in the Gateway, as goals only | Traffic rules stay testable as pure logic (`world/traffic.py` has no ROS or asyncio), and motion control never leaves Nav2. |
| A route graph above Nav2 | Operational routes (aisles, junctions, docks) are explainable to operators and can be closed or reserved; Nav2 still handles the local path. |
| Perception as evidence, never as permission | False negatives from a camera must not drive a robot into a blocked aisle. |
| Synthetic camera frames from the twin's renderer | Ground truth comes free (instance-ID pass), and the model sees exactly the world the robots move in. |
| Async, bounded database writes | Storage outages cost history, not control. |
| Isolated scenario stack | Tests and comparisons run on their own ROS domain and ports, so they can never move the live fleet. |

## Repository map

| Path | Contents |
|---|---|
| `src/amr_lite_sim` | lite engine, agents (workers, forklifts), battery, launch files for the whole runtime |
| `src/amr_lite_interfaces` | engine ROS messages and services |
| `src/atlas_scene` | compiled campus scene, zones, camera visibility |
| `src/amr_description` | robot model (URDF), dimensions, onboard camera mount |
| `src/amr_navigation` | Nav2 configuration, maps, command guard, fleet costmap layer |
| `src/amr_route_planner` | campus graph, A*/Dijkstra, coordinate registration, route executor |
| `src/digital_twin_gateway` | Gateway (FastAPI + ROS) and the operations runtime |
| `src/digital_twin_recorder` | raw ROS recording to Mosaico |
| `src/amr_simulation` | legacy Gazebo warehouse. Nothing starts Gazebo by default, but the package is still a build dependency: its warehouse layout gives the Gateway its world id and frame and feeds the legacy scene endpoints and the warehouse graph builder |
| `vision/` | perception service, dataset generation, training and evaluation |
| `web/digital-twin` | twin, console and render worker |
| `shared/schemas` | JSON Schemas exported from the Gateway models |
| `infrastructure/` | `atlas.sh`, Docker Compose for operations and Mosaico |

## Where to read next

| To understand… | Read |
|---|---|
| the engine, the scene, the map | [simulation](subsystems/simulation.md) |
| the route graph and mission routes | [routing](subsystems/routing.md) |
| how robots, forklifts and people share the floor | [fleet traffic](subsystems/fleet-traffic.md) |
| cameras, detection, occupancy and restrictions | [perception](subsystems/perception.md) |
| database, history, replay, alerts, users, scenarios, metrics | [operations](subsystems/operations.md) |
| raw ROS recording | [recording](subsystems/recording.md) |
| the REST and WebSocket API | [protocol reference](reference/protocol.md) |
| what has been tested and measured | [validation](validation.md) |
