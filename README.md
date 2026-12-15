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

```text
 lite engine (amr_lite_sim) ──ROS──► Nav2 ×3 ◄──goals── Gateway (FastAPI)
        │ world state                                    │  missions · fleet traffic · graph routing
        ▼                                                │  zone occupancy · restrictions · alerts · auth
 perception service ── observations ────────────────────►│  ──► PostgreSQL · object store · Prometheus
   render worker (the twin's renderer, headless Chrome)  │
   YOLO26n → tracking → ground projection                │
 browser: 3D twin (index.html) + console (ops.html) ◄────┘  REST + WebSocket
```

Details are in [ARCHITECTURE.md](docs/digital-twin/ARCHITECTURE.md), and the wire contracts in
[COMMUNICATION_PROTOCOL.md](docs/digital-twin/COMMUNICATION_PROTOCOL.md).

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
commands, ports and day-to-day tips are in [DEVELOPMENT.md](docs/digital-twin/DEVELOPMENT.md). Configuration and
network exposure are in [PHASE_14_DEPLOYMENT.md](docs/digital-twin/PHASE_14_DEPLOYMENT.md).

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

**Start here**

- [USER_GUIDE.md](docs/digital-twin/USER_GUIDE.md): using the twin and the console.
- [DEMONSTRATION_GUIDE.md](docs/digital-twin/DEMONSTRATION_GUIDE.md): a scripted demo.
- [TROUBLESHOOTING.md](docs/digital-twin/TROUBLESHOOTING.md).
- [MVP_FINAL_VALIDATION.md](docs/digital-twin/MVP_FINAL_VALIDATION.md) and
  [MVP_REQUIREMENTS_MATRIX.md](docs/digital-twin/MVP_REQUIREMENTS_MATRIX.md): what was validated and what was not.

**How it works**

- [ARCHITECTURE.md](docs/digital-twin/ARCHITECTURE.md), [COMMUNICATION_PROTOCOL.md](docs/digital-twin/COMMUNICATION_PROTOCOL.md).
- [FLEET_COORDINATION.md](docs/digital-twin/FLEET_COORDINATION.md),
  [FORKLIFT_AMR_TRAFFIC.md](docs/digital-twin/FORKLIFT_AMR_TRAFFIC.md).
- [DEVELOPMENT.md](docs/digital-twin/DEVELOPMENT.md): building, running, testing, contracts.

**Design notes by phase**

These are the decisions and measurements behind each layer, kept as written at the time:

- Simulation and navigation: [5](docs/digital-twin/PHASE_5_GRAPH_ROUTING.md), [5.1](docs/digital-twin/PHASE_5_1_REMEDIATION.md),
  [6](docs/digital-twin/PHASE_6_LITE_RUNTIME.md), [8.1](docs/digital-twin/PHASE_8_1_NAVIGATION_STABILITY.md) and
  [8.2](docs/digital-twin/PHASE_8_2_GRAPH_MISSIONS.md).
- Vision: [7](docs/digital-twin/PHASE_7_MULTI_AMR_VISION.md), [9](docs/digital-twin/PHASE_9_PERCEPTION_INTEGRATION.md) and
  [15](docs/digital-twin/PHASE_15_CAMERA_MANAGEMENT_AND_AMR_VISION_FIX.md).
- Operations: [2 (storage)](docs/digital-twin/PHASE_2_STORAGE.md), [10](docs/digital-twin/PHASE_10_PERSISTENCE_REPLAY_ALERTS.md),
  [11](docs/digital-twin/PHASE_11_APPLICATION_MANAGEMENT.md), [12](docs/digital-twin/PHASE_12_SIMULATION_OBSERVABILITY.md),
  [13](docs/digital-twin/PHASE_13_STABILITY_VALIDATION.md) and [14](docs/digital-twin/PHASE_14_DEPLOYMENT.md).
- The implementation log behind the MVP is [MVP_PROGRESS.md](docs/digital-twin/MVP_PROGRESS.md).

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

The beginner ROS 2 practice packages (`my_cpp_pkg`, `my_py_pkg`) that used to share this history now live in
[Gengo250/ROS2-REPO](https://github.com/Gengo250/ROS2-REPO).
