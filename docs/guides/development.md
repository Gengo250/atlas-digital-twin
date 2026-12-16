# Development guide

Everything runs on one Ubuntu 24.04 workstation with ROS 2 Jazzy and Docker. An NVIDIA GPU is optional; it makes the
camera render worker and YOLO26n inference fast enough for the full camera load. Requirements, configuration and
network exposure are in the [deployment guide](deployment.md). How the pieces fit together is in the
[architecture](../architecture.md).

## The task runner

`infrastructure/atlas.sh` wraps every step. It puts the project's own `uv` and Node (`.tools/`) on `PATH` and starts
each long-running service in its own process group, writing logs and PIDs to `.runtime/atlas/`.

| Command | What it does |
|---|---|
| `setup` | creates `.venv` (system site packages, for rclpy), installs the Gateway requirements, `uv sync` in `vision/`, `npm ci` in the web project |
| `init` | writes `.env` with generated secrets (kept if it exists) and the object-store credentials |
| `build` | `colcon build --symlink-install` with `.venv` active, then `npm run build` |
| `infra-up` / `infra-down` | PostgreSQL, S3-compatible object store, Prometheus, Grafana (and Mosaico when configured) |
| `migrate`, `create-admin NAME`, `seed-dev` | database schema and users (`seed-dev` is development only) |
| `start` | lite engine + three Nav2 stacks + Gateway (`ros2 launch amr_lite_sim lite_navigation.launch.py`) |
| `perception [profile]` | perception service: render worker, YOLO26n, tracking, occupancy |
| `web` | Vite dev server on `127.0.0.1:5173` |
| `status`, `health`, `logs NAME` | process groups, HTTP health checks, log tail |
| `test` | every Python suite, the vision tests and the web type check + unit tests (ROS domain 89) |
| `e2e [dir]` | 30-step browser test of the operations console against the running stack |
| `stop` | stops web, perception and runtime |

Build with `.venv` active (as `atlas.sh build` does). A system `colcon` writes `/usr/bin/python3` shebangs and the
Gateway then starts without uvicorn.

## Ports

| Service | Port |
|---|---|
| Gateway (REST + WebSocket) | 8000 |
| Perception service | 8100 |
| Web dev server | 5173 (`/` twin, `/ops.html` console) |
| PostgreSQL (operational) | 5433 |
| Object store | 9000 |
| Prometheus / Grafana | 9090 / 3000 |
| Scenario runner (isolated stack) | ROS domain 57, Gateway 8010, perception 8110 |

Every service binds to 127.0.0.1.

## Day-to-day

- **Restart one service.** `kill -INT -- -$(cat .runtime/atlas/<name>.pid)` (`runtime`, `perception` or `web`), then
  `atlas.sh <name>`. Stop only process groups you started; never `pkill -f` a pattern.
- **Wait for the fleet.** Missions are refused until `GET /api/v1/ready` reports `fleet_ready: true` (the third Nav2
  stack takes about 100 s to activate).
- **Changing a contract.** After a change to a Gateway model that is part of the world state, run
  `python src/digital_twin_gateway/scripts/export_schemas.py`, then `npm run generate:types` and `npm run build` in
  `web/digital-twin`, and restart the perception service. The render worker validates every world state with the
  JSON Schema and silently drops states that do not match, which shows up as "no world state from the Gateway yet".
- **Scenario definitions.** The scenario catalogue is resolved by the live Gateway: a new or changed scenario needs a
  Gateway restart. The runner itself is loaded fresh for every run.
- **ROS CLI.** `ros2 topic` and `ros2 node` can hang with three Nav2 stacks in the graph. Small rclpy probe scripts are
  more reliable.

## Web project

`web/digital-twin` (Vite + TypeScript, Node 22): `npm run dev`, `npm test` (Vitest), `npm run build` (type drift
check, strict TypeScript, production bundle in `dist/`, which the perception render worker loads). Browser tests
(`test/*.browser.ts`) need the running stack. See the [web README](../../web/digital-twin/README.md).

Interface colours come from `src/theme/tokens.css` (CSS) and `src/theme/palette.ts` (canvas). The 3D world's
colours (`src/atlas/rig`, `src/atlas/live`, `src/atlas/scene.ts`) are also what the perception model was trained on:
changing them invalidates the detector's validation.
