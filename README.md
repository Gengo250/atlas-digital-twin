# ATLAS industrial digital twin (ROS 2 Jazzy)

A digital twin of the ATLAS campus with three AMRs. A lightweight simulation engine (`amr_lite_sim`) drives one Nav2
stack per robot. A FastAPI Gateway coordinates missions, fleet traffic and graph routes, and adds camera-based
occupancy, persistence, alerts and operations. Two browser applications connect to it: the 3D twin and the
operations console. Perception uses YOLO26n on rendered fixed and onboard cameras.

The beginner ROS 2 practice packages (`my_cpp_pkg`, `my_py_pkg`) that used to share this history now live in
[Gengo250/ROS2-REPO](https://github.com/Gengo250/ROS2-REPO).

## Quick start (one Linux workstation)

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

Requirements, configuration and network exposure are in
[PHASE_14_DEPLOYMENT.md](docs/digital-twin/PHASE_14_DEPLOYMENT.md). Every service binds to 127.0.0.1. Secrets are
generated into `.env` (git-ignored) and never committed.

## Layout

| Path | What |
|---|---|
| `src/amr_lite_sim` | simulation engine (kinematics, LiDARs, workers, forklifts, obstacles, simulated battery), Nav2 watchdog |
| `src/amr_navigation`, `src/amr_route_planner` | Nav2 configuration, command guard, campus graph and router |
| `src/atlas_scene` | the compiled campus scene (single geometry source), zones, visibility |
| `src/digital_twin_gateway` | Gateway: world state, missions, fleet coordination, occupancy, restrictions, operations layer (`ops/`) |
| `src/digital_twin_recorder` | raw ROS recording to Mosaico |
| `vision/` | datasets, training, evaluation, perception service |
| `web/digital-twin` | 3D twin (`index.html`), operations console (`ops.html`), camera render worker (`camera.html`) |
| `shared/schemas` | JSON Schemas and the OpenAPI document |
| `infrastructure/` | task runner `atlas.sh`, Compose project (PostgreSQL, object storage, Prometheus, Grafana) |
| `docs/digital-twin` | architecture, protocol, phase documents, guides |
| `evidence/` | acceptance, performance, perception and observability evidence (local only, git-ignored) |

## Documentation

- Start with [MVP_FINAL_VALIDATION.md](docs/digital-twin/MVP_FINAL_VALIDATION.md) (what was validated, what was
  not) and [MVP_REQUIREMENTS_MATRIX.md](docs/digital-twin/MVP_REQUIREMENTS_MATRIX.md).
- Using it: [USER_GUIDE.md](docs/digital-twin/USER_GUIDE.md),
  [DEMONSTRATION_GUIDE.md](docs/digital-twin/DEMONSTRATION_GUIDE.md),
  [TROUBLESHOOTING.md](docs/digital-twin/TROUBLESHOOTING.md).
- Design: [ARCHITECTURE.md](docs/digital-twin/ARCHITECTURE.md),
  [COMMUNICATION_PROTOCOL.md](docs/digital-twin/COMMUNICATION_PROTOCOL.md), and the phase documents `PHASE_*.md`
  in the same folder.
- Working log of the MVP implementation: [MVP_PROGRESS.md](docs/digital-twin/MVP_PROGRESS.md).

Physical integration (real robots, cameras, laboratory data) has not been done. The tooling exists and is
documented; validation is BLOCKED on hardware and data.
