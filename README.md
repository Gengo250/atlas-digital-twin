# ATLAS: industrial digital twin (ROS 2 Jazzy)

A digital twin of a 146 × 108 m warehouse campus. Three autonomous mobile robots (AMRs), forklifts and workers share
the floor. Each AMR is driven by its own Nav2 stack, and eleven cameras watch the campus through a YOLO26n perception
pipeline. Everything is visible and commandable from a browser: a 3D twin and an operations console.

[![ATLAS in motion: 3D twin, fleet, onboard vision, missions and camera wall](docs/media/atlas-preview.avif)](https://cdn.jsdelivr.net/gh/Gengo250/atlas-digital-twin@main/docs/media/atlas-trailer.mp4)

*A 24-second preview, recorded in real time from the running stack. Click it to play the full 79-second trailer
in the browser, or [download the MP4](docs/media/atlas-trailer.mp4).*

## What it does

- **Simulation without Gazebo.** `amr_lite_sim` is a Python + NumPy engine. It handles kinematics, 2D ray-cast
  LiDARs, workers, forklifts, obstacles and a simulated battery. It publishes `/clock`, odometry, TF and scans for
  three unchanged Nav2 / AMCL stacks at a real-time factor of about 1.0.
- **Fleet coordination.** A FastAPI Gateway owns missions. It routes them over a campus graph (A*), reserves narrow
  corridors, makes robots yield to people and forklifts, and resolves hold cycles between robots.
- **Perception that drives routing.** Fixed and onboard cameras are rendered from the twin's own scene. Detections are
  projected onto the floor and become zone occupancy. A blocked zone closes graph connections and triggers a bounded
  replan, but a zone seen as free never authorises motion.
- **Operations console.** Live map, missions, a camera wall with on-demand inference, alerts, history and export,
  session replay (0.5×–10×), isolated test scenarios, KPIs, and users with roles and an audit log.
- **Ops stack.** Operational data goes to PostgreSQL and evidence frames to an S3-compatible object store. Metrics go
  to Prometheus and Grafana, and raw ROS recordings to Mosaico. One script runs everything on a single workstation.

## Screenshots

| 3D twin | Onboard camera with YOLO26n |
|---|---|
| ![3D twin overview](docs/media/twin-overview.jpg) | ![Onboard camera with detections](docs/media/twin-onboard-vision.jpg) |
| **Following an AMR on its Nav2 path** | **Operations console: live map** |
| ![Following an AMR](docs/media/twin-follow.jpg) | ![Operations console map](docs/media/console-operation.jpg) |
| **Camera wall** | **Replay of a recorded session** |
| ![Camera wall with detections](docs/media/console-cameras.jpg) | ![Replay](docs/media/console-replay.jpg) |

The interface is in Portuguese (the operators' language). The code and the documentation are in English.

## Architecture

```mermaid
flowchart LR
    subgraph ros["ROS 2 Jazzy"]
        engine["Lite engine<br/>robots · forklifts · workers · LiDAR"]
        nav["Nav2 × 3<br/>+ command guards"]
    end
    gateway["Gateway (FastAPI)<br/>missions · traffic · routing<br/>occupancy · restrictions · auth"]
    perception["Perception service<br/>render worker → YOLO26n<br/>→ tracking → projection"]
    browser["Browser<br/>3D twin · operations console"]
    stores[("PostgreSQL · object store<br/>Prometheus · Mosaico")]

    engine -->|"odom, scans, /clock"| nav
    nav -->|"cmd_vel"| engine
    engine -->|"world state"| gateway
    gateway -->|"Nav2 goals"| nav
    gateway <-->|"REST + WebSocket"| browser
    gateway -->|"world state"| perception
    perception -->|"observations"| gateway
    perception -->|"onboard video"| browser
    gateway --> stores
```

The lite engine owns the simulated world, Nav2 and the command guards own motion, and the Gateway owns missions,
traffic and restrictions. Perception only adds evidence: a lane seen as blocked can close a route, but nothing a
camera reports can authorise motion. The [architecture](docs/architecture.md) explains each component, the data
flows and the design decisions; the wire contracts are in the [protocol reference](docs/reference/protocol.md).

## Quick start (one Linux workstation)

Requirements: Ubuntu 24.04, ROS 2 Jazzy and Docker. An NVIDIA GPU is recommended for the camera render worker and
inference.

```bash
infrastructure/atlas.sh setup && infrastructure/atlas.sh init
infrastructure/atlas.sh build                       # before migrate: the database CLI runs from the built workspace
infrastructure/atlas.sh infra-up && infrastructure/atlas.sh migrate
infrastructure/atlas.sh create-admin admin          # or, development only: seed-dev
infrastructure/atlas.sh start && infrastructure/atlas.sh perception && infrastructure/atlas.sh web
# console: http://127.0.0.1:5173/ops.html   ·   3D twin: http://127.0.0.1:5173/
infrastructure/atlas.sh test                        # all suites
infrastructure/atlas.sh stop
```

Every service binds to 127.0.0.1. Secrets are generated into `.env` (git-ignored) and are never committed. The
commands, ports and day-to-day tips are in the [development guide](docs/guides/development.md). Configuration and
network exposure are in the [deployment guide](docs/guides/deployment.md).

## Layout

| Path | What |
|---|---|
| `src/amr_lite_sim` | simulation engine (kinematics, LiDARs, workers, forklifts, obstacles, battery) and Nav2 watchdog |
| `src/amr_navigation`, `src/amr_route_planner` | Nav2 configuration, command guard, campus graph and router |
| `src/atlas_scene` | the compiled campus scene (single geometry source), zones, visibility |
| `src/digital_twin_gateway` | Gateway: world state, missions, fleet coordination, occupancy, restrictions, operations layer (`ops/`) |
| `src/digital_twin_recorder` | raw ROS recording to Mosaico |
| `src/amr_description` | AMR URDF (sensor and camera poses) |
| `src/amr_simulation` | the original Gazebo warehouse: legacy, kept because the Gateway and the router still read its layout |
| `vision/` | datasets, training, evaluation, perception service |
| `web/digital-twin` | 3D twin (`index.html`), operations console (`ops.html`), camera render worker (`camera.html`) |
| `shared/schemas` | JSON Schemas and the OpenAPI document |
| `infrastructure/` | task runner `atlas.sh`; Compose project (PostgreSQL, object storage, Prometheus, Grafana) |
| `docs/` | documentation and the media used here |

## Documentation

The [documentation index](docs/README.md) maps every page. The main ones:

| Page | What it covers |
|---|---|
| [Architecture](docs/architecture.md) | components, ownership, data flows, safety layers, design decisions |
| [Simulation](docs/subsystems/simulation.md) · [Routing](docs/subsystems/routing.md) · [Fleet traffic](docs/subsystems/fleet-traffic.md) | the engine and map; the campus route graph; how robots, forklifts and people share the floor |
| [Perception](docs/subsystems/perception.md) | cameras, YOLO26n, tracking, occupancy, restrictions, dataset and model |
| [Operations](docs/subsystems/operations.md) · [Recording](docs/subsystems/recording.md) | database, history, replay, alerts, users, scenarios, metrics; raw ROS recording |
| [Development](docs/guides/development.md) · [Deployment](docs/guides/deployment.md) | running, testing and configuring the stack |
| [User guide](docs/guides/user-guide.md) · [Demo](docs/guides/demo.md) · [Troubleshooting](docs/guides/troubleshooting.md) | using the twin and the console |
| [Protocol](docs/reference/protocol.md) · [Validation](docs/validation.md) | API contracts; what was tested and measured |

## Interface colours

The web apps use a control-room palette, in the spirit of ISA-101 high-performance HMIs:

- **Graphite neutrals.** Most of the screen is grey.
- **One interactive colour.** Signal blue marks what you can act on and what is selected.
- **State colours only for state.** Green means ok, amber means attention, orange means temporarily blocked, red means
  fault.
- **Brand colour.** Safety yellow is used only for the ATLAS mark.

The tokens are in `web/digital-twin/src/theme/`. The colours of the 3D world are not tokens: the perception model was
trained on renders of that scene, so they stay fixed.

## Status

This is a simulation. Physical integration (real robots, cameras, laboratory data) has not been done. The tooling
exists and is documented, but that validation is blocked until hardware and data are available.

