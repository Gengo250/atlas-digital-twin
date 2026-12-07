# Phase 12 — Simulation scenarios and observability

## Isolated scenarios

A scenario is plain data (`ops/scenario_defs.py`): robots, real-time factor, perception sources and mode, a setup, a
timeline of steps on simulation time (missions, obstacles, manual restrictions, faults, sleeps), a duration bound
and the checks evaluated at the end. `variants` override fields of the base definition; the A/B/C comparison is one
definition with three variants run under the same seed. Every run records the SHA-256 of its resolved definition.

| Scenario | Variants | What it exercises | Checks |
|---|---|---|---|
| `abc_corridor_blockage` | A normal · B blockage, routing not told · C blockage seen by the fixed camera (cam_06), visual restriction, replan | open hall (`spine_west`): the blockade closes the graph lane (lane rule), Nav2 can physically drive around it | mission_ended, no_contact, replans_bounded (+ B, C: obstacles_placed; + C: visual_restriction_created, replanned_visual_occupancy, replan_latency ≤ 2 s) |
| `abc_aisle_blockage` | same A/B/C | 2.3 m rack aisle seen by cam_02: the pallet blocks the aisle physically (gaps 0.54 m, robot 0.78 m) | same checks |
| `three_amr_operations` | default | 3 simultaneous missions with fleet coordination | mission_ended, no_contact, replans_bounded, all_succeeded |
| `manual_restriction_reroute` | default | operator closes a connection on the route ahead | + replanned_manual |
| `perception_failure` | default | camera disconnect/reconnect, perception service stop | camera_alert_raised, camera_alert_resolved, zones_stale_after_perception_stop |
| `engine_pause` | default | engine paused mid-mission, resumed | mission_ended, no_contact, no_completion_while_paused |

### Isolation

`ops/scenario_runner.py` launches a complete lite stack (engine, Nav2 per navigated robot, Gateway) with
`ROS_DOMAIN_ID=57` (`TWIN_OPS_SCENARIO_DOMAIN_ID`), Gateway port 8010 (`TWIN_OPS_SCENARIO_GATEWAY_PORT`),
`TWIN_SESSION_KIND=scenario` and the run id; with perception enabled, a perception service for the scenario's sources
on port 8110. Nothing reaches the live ROS domain or the live Gateway; the run's operational records (session,
missions, events, alerts) carry `scenario_run_id`, so history and replay can tell them apart. One run at a time
(a second start answers 409). The runner owns its process groups and stops them at the end (SIGINT, then
SIGTERM/SIGKILL); a Gateway restart marks an active run `interrupted`.

Run from the console (Simulação view, OPERATOR) or the API: `POST /api/v1/scenarios/{id}/runs {seed, variant,
parameters}`, `GET /api/v1/scenarios/runs/{id}`, `POST /api/v1/scenarios/runs/{id}/cancel`. Evidence per run under
`evidence/scenarios/<run>/`: `definition.json`, `results.json` (checks, missions, metrics, replan timings),
`trace.jsonl` (world state at 4 Hz), `runner.log`. Batch runner with the A/B/C summary:
`evidence/acceptance/tools/run_scenarios.py`.

The scenario Gateway accepts the configured browser origins plus its own perception service's origin
(`TWIN_ALLOWED_ORIGINS`), because the camera render worker page is served from that port. A variant that injects
an obstacle fails when the obstacle was not accepted (`obstacles_placed`): a fault that never happened must not
count as a pass.

### Failure injection

| Fault | Where | Allowed |
|---|---|---|
| `camera_disconnect` / `camera_reconnect` | perception `/sources/{id}/fail|restore` (source behaves as a disconnected camera) | development, scenario runs |
| `perception_stop` / `perception_start` | scenario runner stops/starts its perception service | scenario runs |
| `engine_pause` / `engine_resume` | lite engine pause service | scenario runs |
| link delay / loss (world, perception channels) | Gateway `/api/v1/faults/link` (`world/link_faults.py`) | ADMIN or service token, development or scenario only |
| database / object store down | `docker compose stop` of the dev containers (acceptance H) | development |

Link faults are audited by the Gateway (`link_fault_set` / `link_fault_clear`, refused attempts included); source
faults are logged by the perception service (`atlas.perception`, warning); scenario faults are part of the run's
timeline and `trace.jsonl`. None of them is reachable when `ATLAS_ENVIRONMENT` is not `development`, except inside a
scenario run.

## Observability

### Metrics (Prometheus)

Gateway `/api/v1/metrics` (`ops/metrics.py`): HTTP requests/latency per route, WebSocket clients/messages/drops, ROS
connection, auth failures, events (total, duplicates, out of order), database (available, write queue depth, batch
duration, failed transactions, dropped writes), object-store failures, missions (by final status, duration, active,
waiting by reason), route planning time, replans by reason, replan latency (restriction → Nav2 goal accepted, wall),
Nav2 recoveries, reservations, navigation online per robot, simulated battery, engine RTF / sim time / step overruns
/ entities / contacts, perception batches (ingested, rejected by reason, capture → ingest latency), zones by state,
active restrictions by source, fused objects, open alerts by severity, alerts created by type.

Perception `/api/v1/perception/metrics`: per source FPS, frames, stale frames dropped, online, capture → published p95,
inference p95, world state → detection p95; `atlas_perception_inference_available`.

Prometheus (`infrastructure/operations/prometheus/prometheus.yml`, 5 s) scrapes both and the scenario Gateway
(8010, down when no run is active). The metrics endpoints answer loopback clients without credentials (they hold no
secrets and every service binds to 127.0.0.1); any other client needs a session or token with `dashboard.read`.
Labels are low-cardinality by design: mission, track and event ids stay in the logs and the database.

### Dashboard (Grafana)

Provisioned dashboard `ATLAS · Operação do gêmeo digital` (27 panels) (`infrastructure/operations/grafana/dashboards/atlas-operations.json`), in
Portuguese: service and simulation (Gateway/ROS, RTF, navigation per robot, battery), API and WebSocket (requests,
p95 latency, clients/drops), missions and replanning (final statuses, replans by reason, replan latency p50/p95,
waiting robots, planning p95, recoveries), perception and occupancy (FPS per source, end-to-end p95, capture →
Gateway p95, zones by state, restrictions by source, rejected batches), alerts and storage (open alerts by
severity, write queue / lost writes, object-store failures). The console's Indicadores view
(`/api/v1/dashboard/summary`) shows the operational KPIs from the database (missions, durations, waits, replans,
alerts) for operators without Grafana.

### Structured logs

JSON lines on stderr (`ops/logging_setup.py`): `ts`, `level`, `logger`, `message` and the record's fields (event
type, ids, actor, correlation id). Loggers `atlas.events` (one line per operational event), `atlas.auth`
(audit trail), `atlas.alerts`, `atlas.media`, `atlas.ops`, `atlas.world`, `atlas.perception`. Request bodies, passwords, tokens and cookies are never logged.
`TWIN_LOG_FORMAT=text` restores the plain format. Process logs: `.runtime/atlas/{runtime,perception,web}.log`
(`atlas.sh logs NAME`).

### Health and readiness

| Endpoint | Meaning |
|---|---|
| `GET /api/v1/health` | liveness, public, no dependencies |
| `GET /api/v1/ready` | readiness: 200 only when ROS, the simulation and the operational database are online (the database is required when authentication is); navigation per robot, Nav2 stacks, object store, perception and routing reported for information; 503 with the per-component checks otherwise |
| `GET /api/v1/perception/health` | perception service: model loaded, sources online |

`infrastructure/atlas.sh health` prints the codes.

## Validation

Scenario runs, A/B/C comparison and the observability checks: `MVP_FINAL_VALIDATION.md` §5 and
`evidence/scenarios/batch_2026-12-07_index.json`. Every scenario in the catalogue passed on the final code;
engine_pause failed first and passed after F12.16. Defects the batch found and fixed: F12.11–F12.18 in
`MVP_PROGRESS.md`. Among them, scenario alerts are now isolated from live operation and from other runs. Regression tests: `test/test_ops.py` (scenario catalogue and runs, metrics, readiness, logs).
