# Phase 10 — Persistence, history, replay and alerts

## Two stores, two purposes

| Store | Holds | Technology |
|---|---|---|
| Operational database | users, sessions, audit, events, missions, route revisions, snapshots for replay, observations, occupancy, restrictions, alerts, configuration, scenarios, models, media index | PostgreSQL 16 (`atlas-operations` Compose project, `127.0.0.1:5433`), SQLAlchemy 2 + Alembic |
| Raw ROS recordings | topic streams of the runtime (odometry, scans, TF, Nav2) | Mosaico (`digital_twin_recorder`, unchanged) |
| Media and model artifacts | alert evidence frames, uploaded files, model artifacts | S3-compatible object storage (`127.0.0.1:9000`), bucket `atlas-media` |

The Gateway never depends on Mosaico for operation; the operational database never stores raw video (only selected
evidence frames, explicitly uploaded files).

## Schema (`ops/schema.py`, migration `0001_initial_operational_schema`)

`roles`, `users`, `user_roles`, `auth_sessions`, `audit_logs` · `twin_sessions` (one per Gateway run or scenario
run) · `operational_events` · `missions`, `mission_status_history`, `mission_route_revisions` · `world_snapshots`
(2 Hz compact state for replay) · `perception_observations` (sampled 1/s per track), `tracked_objects`,
`zone_occupancy_history`, `restrictions` · `alerts`, `alert_acknowledgements` · `entity_configs`, `camera_sources`,
`camera_calibrations`, `config_changes` · `simulation_scenarios`, `simulation_runs` · `dataset_versions`,
`model_versions`, `evaluation_results` · `media_assets`.

Apply with `infrastructure/atlas.sh migrate` (the Gateway never migrates at start-up). Retention (days):
snapshots 14, events 90, observations 7, media 30 (`TWIN_OPS_RETENTION_DAYS_*`, `TWIN_OPS_MEDIA_RETENTION_DAYS`).

## Writing without blocking operation (`ops/db.py`)

ROS callbacks and the API loop only enqueue jobs (bounded queue, 20 000). One writer thread drains it in batches of up
to 500 in one transaction. Jobs that write rows referenced by later jobs (mission, alert, scenario, session) are
flushed on their own so foreign keys hold; the rest are one bulk flush (F10.3: flushing every job made the queue fall
~60 s behind under the 3-AMR + perception load). When the database is down, jobs are kept in a retry buffer (5 000)
and retried with backoff; beyond it they are dropped, counted, and recorded as one `storage_gap` event (first/last
loss, count) when the database returns. A bad job is isolated (the batch is replayed one by one). Health:
`atlas_db_available`, `atlas_db_write_queue_depth`, `atlas_db_batch_seconds`.

## Event contract `operational-event.v1`

JSON Schema: `shared/schemas/operational-event.v1.schema.json` (generated from `ops/events.py`). Fields:
`event_id` (stable UUIDv5 of source/sequence/type when the source numbers its events → idempotent), `entity_id`,
`event_type` (closed list: occupancy, restrictions, missions, replan timing, sources, telemetry, inference, storage,
alerts, battery, scenarios, model activation, sessions, faults), `observed_at`, `received_at`, `source`
(computer_vision, ros_telemetry, simulation, operator, fleet_coordinator, gateway, scenario_runner, storage, alerting),
`confidence`, `schema_version` `1.0`, `payload`, `session_id`, `source_id`, `source_seq`, `sim_time`, `clock_domain`
(`sim`|`wall`), `model_version`, `calibration_version`, `correlation_id` (mission or alert id). Late events are
stored and flagged, never applied to current state. Structured log line per event (`atlas.events`).

## History API (authenticated, `history.read`)

`/api/v1/history/sessions | events | missions | missions/{id} | trajectories | occupancy | observations |
restrictions` with filters (`from`, `to` ISO-8601 UTC, `session_id`, type/entity/source…), pagination
(`limit`, `offset`, `total`) and `format=csv|json` export. `missions/{id}` returns the status history, every route
revision (path, closed connections, blocking objects, restriction sources, planning time) and the replan timings.

## Replay (`/api/v1/replay/{session}/range | frames | events`, `replay.read`)

Frames are the stored world snapshots of a session (positions, missions, obstacles, zones, restrictions) between two
instants; events of the same window come from `operational_events`. The replay surface is read-only (no write
endpoint; a POST answers 405) and is served from the database only, so replaying never touches the live operation or
the simulation. The console's Replay view plays frames at 0.5×–10×.

## Alerts (`ops/alerts.py`)

Lifecycle OPEN → ACKNOWLEDGED (who, when, comment; does not resolve) → RESOLVED (by the component that raised it, with
the reason). One open alert per type + entity/zone; repetitions increment `occurrences`; at most
`alert_rate_per_min` new alerts per minute (excess counted, never silent). Types and severities: corridor_blocked,
persistent_visual_obstacle, mission_blocked (critical), mission_failed, excessive_waiting, robot_conflict,
camera_disconnected, telemetry_unavailable (critical), inference_unavailable, database_failure (critical),
storage_failure, battery_low, battery_critical (critical), localization_uncertain, calibration_invalid,
no_alternative_route (critical). Visual blockage alerts get an annotated frame of the covering source, stored in object
storage (`media_assets.related_alert`), downloadable with its SHA-256.

## Media (`ops/media.py`)

Objects under `<kind>/<yyyy>/<mm>/<dd>/<uuid>.<ext>`, SHA-256/MIME/size/minimum role recorded; uploads checked
against magic bytes and a size limit (200 MiB), total bounded by a quota (2 GiB); retention cleanup. Download errors
never expose internal endpoints (F10.2).

## Validation

Acceptance H (storage failure: database and object store stopped and restarted during operation, no lost mission
history, alerts raised and resolved), I (replay of a recorded mission against independent records: path length
212.11 m vs 212.135 m recorded, final position 0.18 m from the station, events identical), the history checks of A,
B, C, D, E, and Gateway tests (`test_ops.py`). Evidence: `evidence/acceptance/H`, `I`; details in
`MVP_FINAL_VALIDATION.md`.
