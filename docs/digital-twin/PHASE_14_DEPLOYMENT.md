# Phase 14 — Reproducible deployment

One task runner (`infrastructure/atlas.sh`) and one Compose project (`infrastructure/operations/compose.yaml`) bring
up the whole MVP on one Linux workstation. ROS 2, Nav2, the lite engine, the Gateway and the perception service run
natively (they need the host's ROS 2 installation, GPU and display stack); the stateful services run in containers.
No Kubernetes.

## Requirements

Ubuntu 24.04, ROS 2 Jazzy (`/opt/ros/jazzy`), Docker with Compose v2, Python 3.12, `uv`, Node.js 22 (the repository
uses a local copy under `.tools/`), Google Chrome or Chromium (camera render worker), NVIDIA driver + CUDA for GPU
perception (CPU works, slower). Validation host: 8 logical CPUs, 15 GiB RAM, NVIDIA GTX 1650 4 GiB.

## Steps

```bash
infrastructure/atlas.sh setup        # .venv (system site-packages for rclpy) + Gateway deps; vision env (uv sync); npm ci
infrastructure/atlas.sh init         # .env with generated secrets (umask 077) + object-store credentials file
infrastructure/atlas.sh build        # colcon build --symlink-install + web bundle (before migrate: the CLI needs it)
infrastructure/atlas.sh infra-up     # PostgreSQL 16, SeaweedFS S3, Prometheus, Grafana (images pinned by digest)
infrastructure/atlas.sh migrate      # Alembic migrations of the operational database
infrastructure/atlas.sh create-admin admin   # or, development only: seed-dev
infrastructure/atlas.sh start        # lite engine + 3 Nav2 stacks + Gateway (own process group)
infrastructure/atlas.sh perception   # perception service (own process group)
infrastructure/atlas.sh web          # frontend (vite, 127.0.0.1:5173)
infrastructure/atlas.sh health       # endpoint codes
infrastructure/atlas.sh test         # all unit/integration suites
infrastructure/atlas.sh e2e          # 30-step browser E2E (screenshots + report)
infrastructure/atlas.sh stop         # stops only the process groups the script started
infrastructure/atlas.sh backup [DIR] # pg_dump + object-store archive, with SHA-256 files
infrastructure/atlas.sh restore FILE # asks for confirmation (type RESTORE)
infrastructure/atlas.sh cli ARGS     # operational CLI (check, current, register-model, create-user ...)
```

## Configuration

| Where | What |
|---|---|
| `.env` (generated, git-ignored) | database/S3/Grafana secrets, `TWIN_SERVICE_TOKEN`, `TWIN_AUTH_MODE`, `ATLAS_ENVIRONMENT` |
| `TWIN_OPS_*` | operational settings (`ops/settings.py`): sessions, queue sizes, retention, alert limits, occupancy (`TWIN_OPS_OCCUPANCY` JSON), battery thresholds |
| `TWIN_*` | Gateway settings (`config.py`): port, allowed origins, staleness thresholds |
| `vision/configs/inference.yaml`, `sources.yaml` | perception service: model, device, sources, ranges, FPS |
| `ATLAS_PERCEPTION_ARGS`, `ATLAS_PERCEPTION_OMP_THREADS` | extra arguments of the perception service (e.g. `--sources fixed:cam_06 --robots none`); OpenMP threads (default 2: more only busy-wait and slow the simulation, F13.4) |
| `ATLAS_TEST_ROS_DOMAIN_ID` | ROS domain of `atlas.sh test` (default 89), so test nodes never join the live graph |
| `src/atlas_scene/config/atlas_campus.scene.json` | the scene (geometry authority) |

`ATLAS_ENVIRONMENT=development` enables development-only features (seed users, fault injection); any other value
disables them. Secrets are never printed by the scripts.

## Network exposure

Every service listens on 127.0.0.1: Gateway 8000, perception 8100, PostgreSQL 5433, S3 9000, Prometheus 9090,
Grafana 3000, web 5173. Prometheus and Grafana use the host network only to reach the loopback services. Exposing
the console requires a reverse proxy with TLS and `TWIN_OPS_COOKIE_SECURE=true` (not provided).

## Observability

Prometheus scrapes `/api/v1/metrics` (Gateway) and `/api/v1/perception/metrics`; Grafana is provisioned with the
ATLAS dashboard (`infrastructure/operations/grafana`). Logs are JSON lines (`atlas.*` loggers) in
`.runtime/atlas/*.log`. Health: `/api/v1/health` (liveness), `/api/v1/ready` (readiness with per-component checks),
`/api/v1/perception/health`. Details: `PHASE_12_SIMULATION_OBSERVABILITY.md`.

## Tests

| Suite | Command | Result (2026-12-07) |
|---|---|---|
| Gateway (unit + integration with SQLite and a stub ROS runtime) | `atlas.sh test` (part) | 124 passed |
| amr_lite_sim, atlas_scene, amr_route_planner, amr_navigation, digital_twin_recorder, vision, web (tsc + vitest) | `atlas.sh test` | 59 · 12 · 34 · 38 · 20 (+3 skipped, Mosaico) · 27 · tsc + 30 passed (after the 2026-12-07 follow-up, MVP_PROGRESS) |
| Performance profile (read-only, live stack) | `evidence/acceptance/tools/profile_runtime.py OUT SECONDS LABEL` | `evidence/performance/` |
| Browser E2E (Playwright, 30 steps, live stack) | `atlas.sh e2e [DIR]` | 30/30, `evidence/e2e/`; final code 30/30, `evidence/e2e_final/` |
| Isolated scenarios (batch through the API) | `evidence/acceptance/tools/run_scenarios.py OUT SEED scenario[:variant]…` | all passed on the final code, `evidence/scenarios/batch_2026-12-07_index.json` |
| Acceptance scenarios A–J (live stack) | `evidence/acceptance/tools/*.py` | `evidence/acceptance/<X>/` |

## Large artifacts

Datasets (`vision/data/`), training runs and checkpoints (`vision/runs/`) and recordings stay out of Git. The registry
records each model's checkpoint SHA-256, dataset config hash and code commit; `evidence/perception/model_registry/`
keeps the metrics. To reproduce a checkpoint: `vision/scripts/generate_fixed_dataset.py` / `curate_fixed_dataset.py`
with the seeds in the run's `run.json`, then `vision/scripts/train.py --config configs/train_fixed_b2.yaml`.
