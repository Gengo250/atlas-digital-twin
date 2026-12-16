# Operations platform

The operations platform is the Gateway's operational runtime: everything the Digital Twin keeps about what
happened, who did it and how well it went. It owns the PostgreSQL operational database (sessions, events, missions,
replay snapshots, perception history, alerts, configuration, users and audit), the S3-compatible object store for
evidence frames and uploaded files, authentication and role-based authorization, isolated scenario runs, and the
Prometheus/Grafana observability stack. It does **not** own robot control (that is fleet coordination and Nav2, see
[fleet-traffic.md](fleet-traffic.md)) or raw ROS topic recording (Mosaico, see [recording.md](recording.md)). The
code lives in [`digital_twin_gateway/ops/`](../../src/digital_twin_gateway/digital_twin_gateway/ops/); the
containers in [`infrastructure/operations/`](../../infrastructure/operations/).

The one rule that shapes the whole design: **storage never blocks control**. ROS callbacks and the asyncio loop only
update in-memory state and enqueue writes; a database or object-store outage degrades history, never the live twin.

```mermaid
flowchart LR
    ROS["ROS callbacks<br/>(mission updates)"]
    LOOP["Gateway loop<br/>(world tick, API)"]
    CTRL["Nav2 goals, WebSocket<br/>(control path)"]
    BUS["EventBus<br/>dedupe, late flag"]
    SUB["Database.submit()<br/>put_nowait"]
    Q["Bounded queue<br/>20 000 jobs"]
    W["Writer thread<br/>batches of up to 500"]
    PG[("PostgreSQL<br/>atlas_ops")]
    RB["Retry buffer<br/>5 000 jobs, backoff"]
    LOST["Dropped writes<br/>counted as a gap"]
    GAP["storage_gap event"]
    EVT["Alert evidence thread"]
    PERC["Perception service<br/>annotated frame"]
    S3[("Object store<br/>atlas-media")]

    ROS --> CTRL
    LOOP --> CTRL
    ROS --> BUS
    LOOP --> BUS
    LOOP -->|"snapshots, alerts"| SUB
    BUS --> SUB
    SUB --> Q
    SUB -->|"queue full"| LOST
    Q --> W
    W -->|"commit"| PG
    W -->|"database down"| RB
    RB -->|"retry"| W
    RB -->|"overflow"| LOST
    LOST -->|"database back"| GAP
    GAP --> BUS
    LOOP -->|"alert created"| EVT
    EVT --> PERC
    EVT --> S3
    EVT -->|"media_assets row"| SUB
```

Nothing on the control path waits on an arrow to the right of `SUB`: `submit()` either queues the job or counts it
as lost, and evidence frames are fetched and uploaded on their own daemon thread.

## How it works

### Database and migrations

PostgreSQL 16 runs in the `atlas-operations` Compose project on `127.0.0.1:5433` (database `atlas_ops`, user
`atlas`). The Gateway uses SQLAlchemy 2 with a small pool (`database_pool_size` 5, `pool_pre_ping`, 3 s connect
timeout). The schema is declared in [`ops/schema.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/schema.py)
and versioned with Alembic:

| Revision | Content |
|---|---|
| `0001_initial_operational_schema` | every table below |
| `0002_camera_source_settings` | `camera_sources.settings` (per-camera perception settings saved by operators) and renamed onboard camera labels |

Migrations are applied explicitly with `infrastructure/atlas.sh migrate`; the Gateway never migrates at start-up,
so two processes cannot race on a schema change and a failed migration never takes the live twin down. Tests use
SQLite with foreign keys switched on, so integrity matches PostgreSQL.

| Group | Tables |
|---|---|
| Identity and audit | `roles`, `users`, `user_roles`, `auth_sessions`, `audit_logs` |
| Sessions and events | `twin_sessions` (one per Gateway run, live or scenario), `operational_events` |
| Missions | `missions`, `mission_status_history`, `mission_route_revisions` |
| Replay | `world_snapshots` (compact world state, 2 Hz) |
| Perception and occupancy | `perception_observations` (sampled 1/s per track), `tracked_objects`, `zone_occupancy_history`, `restrictions` |
| Alerts | `alerts`, `alert_acknowledgements` |
| Configuration | `entity_configs`, `camera_sources`, `camera_calibrations`, `config_changes` |
| Scenarios | `simulation_scenarios`, `simulation_runs` |
| AI traceability | `dataset_versions`, `model_versions`, `evaluation_results` |
| Media index | `media_assets` |

The main relationships. Solid foreign keys exist inside each group; `session_id` and `scenario_run_id` are plain
indexed columns (logical links), so high-rate rows never wait for a parent row and retention can delete old rows
per table.

```mermaid
erDiagram
    users ||--o{ user_roles : "has"
    roles ||--o{ user_roles : "grants"
    users ||--o{ auth_sessions : "logs in"
    twin_sessions ||--o{ missions : "session_id"
    twin_sessions ||--o{ operational_events : "session_id"
    twin_sessions ||--o{ world_snapshots : "session_id"
    twin_sessions ||--o{ alerts : "session_id"
    missions ||--o{ mission_status_history : "FK"
    missions ||--o{ mission_route_revisions : "FK"
    alerts ||--o{ alert_acknowledgements : "FK"
    alerts ||--o{ media_assets : "related_alert"
    camera_sources ||--o{ camera_calibrations : "FK"
    simulation_scenarios ||--o{ simulation_runs : "FK"
    model_versions ||--o{ evaluation_results : "FK"
```

Retention runs hourly off the event loop (`OpsRuntime.maintenance`): snapshots after 14 days, observations after
7, events after 90, expired media objects after 30, and auth sessions a week after they expired. Missions, alerts,
audit and configuration are kept.

### Non-blocking write queue

[`ops/db.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/db.py) — `Database.submit(job, kind)` puts a
callable on a bounded `queue.Queue` with `put_nowait`; a full queue drops the job and counts it. One daemon thread
(`ops-db-writer`) drains the queue in batches of up to 500 jobs, all written in one transaction.

- **Parent rows first.** Jobs of kind `mission`, `alert`, `scenario` and `session` are flushed as soon as they run,
  so rows queued after them that reference them (status history, acknowledgements, runs) find their parent. Every
  other job is flushed with the batch as one bulk insert. An earlier version flushed after every job; under three
  robots plus perception a 500-job batch became 500 round trips and the queue fell about a minute behind.
- **Database down.** `OperationalError`/`OSError` marks the database unavailable, keeps the newest jobs of the
  batch in a retry buffer (5 000) and retries with exponential backoff (0.5 s doubling up to 10 s). Jobs beyond the
  buffer are dropped and counted.
- **Gap events.** Every loss (queue full, buffer overflow, invalid job) extends a gap record (first loss, last loss,
  count). The first successful batch after the outage emits one `storage_gap` event with those values, so history
  states exactly where it is incomplete instead of looking continuous.
- **Bad jobs are isolated.** Any other SQLAlchemy error replays the batch one job at a time; a unique-key conflict
  is counted as an idempotent duplicate, any other failing job is dropped and counted.
- **Mission progress is throttled.** Nav2 feedback updates a driving mission about 20 times per second; the mission
  row is rewritten immediately on status, waiting or route changes, but progress alone at most every 2 s. One write
  per feedback once produced 255 000 updates for 46 missions and delayed final statuses by ~40 s.

Reads (`Database.read`) are synchronous and run in FastAPI's thread pool. The database's state is mirrored in
events (`storage_unavailable` / `storage_restored`) and in a `database_failure` alert.

### Operational-event contract

Every fact the platform records is an `operational-event.v1` (pydantic model in
[`ops/events.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/events.py), JSON Schema in
[`shared/schemas/operational-event.v1.schema.json`](../../shared/schemas/operational-event.v1.schema.json); the
wire format is described in [protocol.md](../reference/protocol.md)).

| Field | Meaning |
|---|---|
| `event_id` | UUIDv5 of `(source_id, source_seq, event_type)` when the source numbers its events, otherwise UUIDv4; a retransmission is the same event |
| `event_type` | closed list: object/zone occupancy, restrictions, mission lifecycle, `replan_timing`, source/telemetry/inference health, storage, alerts, battery and charging, scenarios, perception mode, model activation, sessions, faults |
| `source` | `computer_vision`, `ros_telemetry`, `simulation`, `operator`, `fleet_coordinator`, `gateway`, `scenario_runner`, `storage`, `alerting` |
| `observed_at`, `received_at` | when the fact happened / when the Gateway got it (UTC) |
| `sim_time`, `clock_domain` | simulation time when the fact came from the simulated runtime (`sim`), else null (`wall`) |
| `entity_id`, `confidence`, `payload` | subject, optional confidence, type-specific data |
| `session_id`, `source_id`, `source_seq` | traceability to the Gateway session and the emitting source |
| `model_version`, `calibration_version` | perception provenance |
| `correlation_id` | mission or alert id that ties events together |

The `EventBus` drops ids it has already seen (bounded memory of 20 000), and the database insert ignores conflicts,
so delivery is idempotent end to end. An event older than the newest one of its source is stored and flagged
`late` but never changes current state: state is held by the components that emit events, not rebuilt from them.
Each event also produces one structured log line on the `atlas.events` logger and goes to WebSocket listeners.

### History API

Read-only, permission `history.read`, under `/api/v1/history/`: `sessions`, `events`, `missions`,
`missions/{id}`, `trajectories`, `occupancy`, `observations`, `restrictions`. Common filters are `from`/`to`
(ISO-8601 UTC), `session_id` and type/entity/source fields; results are paginated (`limit`, `offset`, `total`,
at most 1 000 per page) and every list can be exported with `format=csv` (streamed, up to 100 000 rows).
`missions/{id}` returns the status history, every route revision (path, closed connections, blocking objects,
restriction sources, planning time) and the replan timings. `trajectories` is derived from the replay snapshots and
decimated to `max_points`.

### Session replay

`/api/v1/replay/{session}/range | frames | events` (permission `replay.read`) serves the stored world snapshots of a
session (poses, missions, obstacles, zones, restrictions, battery) and the events of the same window. The client
plays them on its own clock at 0.5×–10× in the console's Replay view. Replay is read-only (there is no write route;
a POST answers 405) and reads only the database, so replaying never touches the live operation, the simulation or
Mosaico.

### Alerts

[`ops/alerts.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/alerts.py) keeps open alerts in memory
and persists every change through the write queue.

```mermaid
flowchart LR
    RAISE["raise_alert()"] --> OPEN["OPEN"]
    OPEN -->|"operator ack<br/>(who, when, comment)"| ACK["ACKNOWLEDGED"]
    OPEN -->|"condition cleared<br/>by its component"| RES["RESOLVED"]
    ACK -->|"condition cleared"| RES
```

- **Deduplication.** One open alert per type + entity/zone (`dedup_key`, enforced by a partial unique index on
  non-resolved rows). A repetition only increments `occurrences` and `last_occurrence_at`; within
  `alert_suppress_s` (60 s) it is not even re-announced.
- **Rate limit.** At most `alert_rate_per_min` (30) new alerts per minute; the excess is counted in the metric and
  in the next created alert's message, never silently lost.
- **Acknowledgement** records who, when and an optional comment (`alert_acknowledgements`) and does not resolve the
  condition. Only the component that raised an alert resolves it, with a reason.
- **Rules.** Alerts are raised by the component that detects the condition: occupancy/restrictions
  (`corridor_blocked` when a visual restriction closes a connection, `persistent_visual_obstacle`), missions
  (`mission_blocked`, `mission_failed`, `excessive_waiting` after 90 s), health watchers
  (`telemetry_unavailable`, `inference_unavailable` after 20 s of perception silence or when the service reports
  inference down, `camera_disconnected`, `calibration_invalid`), storage (`database_failure`, `storage_failure`)
  and the simulated battery (`battery_low`, `battery_critical`). Critical by default: `mission_blocked`,
  `telemetry_unavailable`, `database_failure`, `battery_critical`. The catalogue also defines `robot_conflict`,
  `localization_uncertain` and `no_alternative_route` (critical), which no component raises yet.
- **Evidence.** For `persistent_visual_obstacle` and `corridor_blocked`, a background thread fetches the annotated
  frame of the camera that best covers the zone from the perception service, stores it in the object store and
  appends its media id and SHA-256 to the alert. Failure becomes an `unavailable` evidence entry, not an error.
- **Export.** `GET /api/v1/alerts` filters by status, severity, type, entity, zone and time and supports
  `format=csv`; `GET /api/v1/alerts/active` is the live list; `POST /api/v1/alerts/{id}/ack` needs `alert.ack`.
- **Scenario isolation.** A scenario run's dedup keys carry its run id, the scenario Gateway starts with no open
  alerts, and its alerts are resolved when the run ends; the live Gateway never loads them. Before this, a run could
  merge a new occurrence into a dead run's alert and the live console listed scenario alerts after a restart.

### Media and evidence frames

[`ops/media.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/media.py) stores files in an S3-compatible
object store: SeaweedFS in Compose (`127.0.0.1:9000`, bucket `atlas-media`), accessed with the `minio` Python
client. Objects go under `<kind>/<yyyy>/<mm>/<dd>/<uuid>.<ext>`; `media_assets` records bucket, key, SHA-256, MIME,
size, kind (`alert_evidence`, `annotated_frame`, `video`, `dataset_manifest`, `report`, `checkpoint`), related
event/alert/model and the minimum role allowed to read it. Uploads are checked against magic bytes, a 200 MiB size
limit and a 2 GiB total quota. Downloads re-verify the SHA-256 and their errors never expose internal endpoints.
Raw video is never stored continuously: only selected evidence frames and explicitly uploaded files.

### Authentication, roles and audit

[`ops/auth.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/auth.py):

- **Passwords**: Argon2id, at least 10 characters; never logged, returned or written to audit details. New users can
  be forced to change their password at first login.
- **Sessions**: an opaque 256-bit token in the HttpOnly, SameSite=Lax cookie `atlas_session` (`Secure` with
  `TWIN_OPS_COOKIE_SECURE=true`, required behind HTTPS). The database stores only its SHA-256; absolute lifetime
  8 h, idle timeout 1 h; logout and deactivation revoke immediately.
- **Brute force**: 5 failures within 15 min for the same username and client address lock that pair for 5 min
  (429); attempts are audited without the password.
- **CSRF**: state-changing browser requests must come from an allowed origin (`TWIN_ALLOWED_ORIGINS`), on top of
  SameSite.
- **Service token**: `Authorization: Bearer $TWIN_SERVICE_TOKEN` (generated by `atlas.sh init` into `.env`) for the
  perception service, the scenario runner and validation tools.
- `TWIN_AUTH_MODE=required` by default; `disabled` exists only for isolated tests.

| Permission | VIEWER | OPERATOR | ADMIN | SERVICE |
|---|:-:|:-:|:-:|:-:|
| `view`, `cameras.read`, `history.read`, `replay.read`, `alerts.read`, `media.read`, `dashboard.read` | ✓ | ✓ | ✓ | ✓ |
| `mission.write`, `obstacle.write`, `restriction.write`, `alert.ack`, `scenario.run` | | ✓ | ✓ | ✓ |
| `users.manage`, `config.write`, `perception.config`, `model.activate`, `audit.read` | | | ✓ | |
| `media.write`, `faults.inject` | | | ✓ | ✓ |
| `perception.ingest` | | | | ✓ |

Every REST route, WebSocket and media download declares its permission; hiding a button in the browser is never
the protection. The last active ADMIN cannot be removed or demoted (409). The perception service verifies browser
cookies against the Gateway (see [perception.md](perception.md)).

`audit_logs` records every state-changing action (logins and failures, user changes, missions, obstacles,
restrictions, acknowledgements, perception mode, configuration, model activation/rollback, fault injection,
scenario runs) with actor, target, result, origin and a sanitized detail: keys containing `password`, `token`,
`secret`, `cookie` or `authorization` are removed before storage and logging. Readable with `audit.read` at
`/api/v1/admin/audit`.

### Versioned configuration

[`ops/configstore.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/configstore.py) seeds
`entity_configs` from the compiled scene at start-up (AMRs, forklifts, workers, stations, chargers, zones, fixed
cameras; missing rows only). Operators can edit labels, descriptive attributes, source associations and activation.
Every change bumps `version` with optimistic concurrency (the caller sends the version it edited; a mismatch answers
409) and writes `config_changes` (before/after, actor, time). Geometry keys (poses, polygons, paths, widths, camera
placement) are refused: the scene and the campus graph remain the single source of geometry (see
[simulation.md](simulation.md), [routing.md](routing.md)). Camera sources, their calibrations and per-camera
perception settings are versioned the same way; stream URLs are returned with credentials masked. Model versions
are registered with `atlas.sh cli register-model`, only `validated` models can be activated, and rollback returns to
the previous one.

### Simulated battery

[`amr_lite_sim/battery.py`](../../src/amr_lite_sim/amr_lite_sim/battery.py) integrates a deliberately simple model on
simulation time (a paused engine drains nothing): P = 35 W + 175 W·|v| + 40 W·|ω| on a 1 kWh pack starting at 90 %.
A robot charges when it is stationary within 0.8 m of a charging station for 2 s: 500 W constant up to 80 %, then a
linear taper to 10 % of that at 100 %. The engine publishes the state with each robot; the Gateway classifies it
(`battery_low` ≤ 25 %, `battery_critical` ≤ 10 %), emits battery and charging events, raises and resolves the
alerts and exports `atlas_robot_battery_percent`. The battery never stops a robot; an optional policy
(`TWIN_OPS_BATTERY_REFUSE_MISSIONS_BELOW_PCT`, off by default) refuses new missions below a level. It is labelled
"simulada" everywhere and is not a model of a real vehicle.

### Mission metrics and KPIs

[`ops/missions.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/missions.py) turns every mission change
into events and a `missions` row with its status history and route revisions. While a mission runs it accumulates
travelled distance from the engine's world-state poses (jumps over 3 m are ignored), waiting time by reason
(station, corridor/junction, robot, person, vehicle), replans, recoveries, yields and energy drawn from the
simulated battery (`energy_wh`, decreases only). Planned distance is the route length from the graph planner.
`/api/v1/dashboard/summary` (`dashboard.read`, default last 24 h, filterable by session or scenario run) computes the
KPIs from these records for the console's Indicadores view; Prometheus gets `atlas_missions_total{status}` and
`atlas_mission_duration_seconds`.

### Restart recovery

On start, while the database is reachable, the Gateway:

1. marks missions of earlier sessions still `pending`/`active`/`waiting`/`recovering` as `failed` with
   `interrupted = true` (outcome unknown, never reported as succeeded) and emits `mission_interrupted`;
2. marks scenario runs left `running` as `interrupted`;
3. resolves alerts of ended scenario runs and reloads the open live alerts (their conditions were never reported
   cleared);
4. seeds missing configuration rows and writes a new `twin_sessions` row.

Users, configuration, alerts and history survive restarts; the live simulation starts a new session.

### Isolated test scenarios

A scenario is plain data in
[`ops/scenario_defs.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/scenario_defs.py): robots,
real-time factor, perception sources and mode, a setup, a timeline on simulation time (missions, obstacles, manual
restrictions, faults, sleeps), a duration bound and end checks. `variants` override the base definition, so the A/B/C
comparison is one definition run three times with the same seed; each run records the SHA-256 of its resolved
definition.

| Scenario | Variants | Exercises |
|---|---|---|
| `abc_corridor_blockage` | A normal, B blockage unknown to routing, C blockage seen by `cam_06` | lane closure in an open hall and visual replanning (C: replan latency ≤ 2 s) |
| `abc_aisle_blockage` | same A/B/C | a pallet physically blocking a 2.3 m rack aisle seen by `cam_02` |
| `three_amr_operations` | default | three simultaneous missions under fleet coordination |
| `manual_restriction_reroute` | default | operator closes a connection ahead of the robot |
| `perception_failure` | default | camera disconnect/reconnect, perception stop (zones go STALE) |
| `engine_pause` | default | pause and resume mid-mission, no completion while paused |

`ops/scenarios.py` starts [`ops/scenario_runner.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/scenario_runner.py)
as its own process group. The runner launches a complete second lite stack (engine, Nav2 per robot, Gateway) with
`ROS_DOMAIN_ID=57`, Gateway port 8010, `TWIN_SESSION_KIND=scenario` and the run id, plus a perception service on
port 8110 when the scenario uses cameras. Nothing reaches the live ROS domain or Gateway; every record of the run
carries `scenario_run_id`, so history and replay can tell them apart. One run at a time (a second start answers
409). The runner stops what it started (SIGINT, then SIGTERM, then SIGKILL) and writes `definition.json`,
`results.json`, `trace.jsonl` (world state at 4 Hz) and `runner.log` to `TWIN_SCENARIO_EVIDENCE/<run>`. A variant
that injects an obstacle fails if the obstacle was not accepted: a fault that never happened must not pass.

Faults available in scenarios (and, for some, in development): camera disconnect/reconnect, perception
stop/start, engine pause/resume, link delay/loss on the world and perception channels (`/api/v1/faults/link`,
`faults.inject`, audited). None is reachable when `ATLAS_ENVIRONMENT` is not `development`, except inside a scenario
run. The test suite uses yet another domain (89) so test nodes never meet the live graph.

### Observability

**Metrics.** [`ops/metrics.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/metrics.py) exposes
`/api/v1/metrics` with HTTP/WebSocket traffic, auth failures, events, database health (`atlas_db_available`,
`atlas_db_write_queue_depth`, `atlas_db_batch_seconds`, failed transactions, dropped and duplicate writes),
object-store failures, missions, replans and replan latency, navigation and battery per robot, engine RTF and
contacts, perception ingestion, zones, restrictions and alerts. Labels are low-cardinality by design; mission,
track and event ids stay in logs and the database. Loopback clients need no credentials; others need
`dashboard.read`. Perception exports its own metrics (see [perception.md](perception.md)).

**Prometheus** (`127.0.0.1:9090`, host network, 15 d retention) scrapes the Gateway (8000), perception (8100) and
the scenario Gateway (8010, down when no run is active) every 5 s.

**Grafana** (`127.0.0.1:3000`, no anonymous access) provisions the dashboard "ATLAS · Operação do gêmeo digital":
22 panels in 5 rows — service and simulation, API and WebSocket, missions and replanning, perception and occupancy,
alerts and storage (write queue, lost writes, object-store failures).

**Logs.** [`ops/logging_setup.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/logging_setup.py) writes
one JSON object per line on stderr (`ts`, `level`, `logger`, `message` and record fields such as event type, ids,
actor, correlation id); `TWIN_LOG_FORMAT=text` restores plain text. Loggers: `atlas.events`, `atlas.auth`,
`atlas.alerts`, `atlas.media`, `atlas.ops`, `atlas.world`, `atlas.perception`. Request bodies, passwords, tokens
and cookies are never logged.

**Health.** `GET /api/v1/health` is liveness (public, no dependencies). `GET /api/v1/ready` answers 200 only when
ROS, the simulation and the database are online (the database is mandatory when it is configured or authentication
is required), and 503 with per-component checks otherwise; navigation per robot (`fleet_ready`), object store,
perception and routing are informational.

## Design decisions

| Decision | Why |
|---|---|
| Separate operational database instead of Mosaico | Mosaico stores raw topic streams for offline analysis; operations need relational queries, transactions, users and small fast writes. Each store can fail without affecting the other. |
| Bounded queue, retry buffer, explicit gap | Memory stays bounded under any outage, control never waits on I/O, and history says where it is incomplete instead of pretending to be continuous. |
| Late events stored but not applied | Order of arrival is not order of facts; current state belongs to the emitting components. |
| Migrations only by command | Schema changes are deliberate and backed up; a Gateway restart never alters the schema. |
| Replay from snapshots, not by re-simulation | Replay is exact, cheap and cannot disturb live operation. |
| Geometry not editable in configuration | One source of truth for geometry (scene + graph); configuration holds labels and associations. |
| Scenarios on their own ROS domain and ports | Fault injection and A/B/C runs can never move a live robot or pollute live alerts. |

## Configuration and commands

Settings come from the environment ([`ops/settings.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/settings.py)):
fields map to `TWIN_OPS_<FIELD>` unless listed with another name. Secrets live only in the untracked `.env`
written by `atlas.sh init`.

| Variable | Default | Meaning |
|---|---|---|
| `TWIN_DATABASE_URL` | derived by `atlas.sh` | PostgreSQL URL; unset = no persistence |
| `TWIN_AUTH_MODE` | `required` | `disabled` only for isolated tests |
| `TWIN_SERVICE_TOKEN` | generated | bearer token of the SERVICE principal |
| `TWIN_OBJECT_STORE_ENDPOINT` / `_ACCESS_KEY` / `_SECRET_KEY` | derived | S3 endpoint and credentials |
| `TWIN_OPS_OBJECT_STORE_BUCKET` | `atlas-media` | media bucket |
| `TWIN_OPS_WRITE_QUEUE_SIZE` / `TWIN_OPS_RETRY_BUFFER` | 20000 / 5000 | write queue and retry buffer bounds |
| `TWIN_OPS_SNAPSHOT_HZ` | 2 | replay snapshot rate |
| `TWIN_OPS_RETENTION_DAYS_{SNAPSHOTS,EVENTS,OBSERVATIONS}` | 14 / 90 / 7 | retention |
| `TWIN_OPS_COOKIE_SECURE` | `false` | set `true` behind HTTPS |
| `TWIN_OPS_ALERT_SUPPRESS_S` / `_ALERT_RATE_PER_MIN` | 60 / 30 | alert deduplication and rate limit |
| `TWIN_OPS_BATTERY_LOW_PCT` / `_CRITICAL_PCT` | 25 / 10 | battery alert thresholds |
| `TWIN_OPS_SCENARIO_DOMAIN_ID` / `_SCENARIO_GATEWAY_PORT` | 57 / 8010 | scenario isolation (perception = port + 100) |
| `TWIN_LOG_FORMAT` | `json` | `text` for plain logs |
| `ATLAS_ENVIRONMENT` | `development` (from `init`) | gates `seed-dev` and fault injection |

```bash
infrastructure/atlas.sh init              # once: .env with generated secrets, object-store credentials
infrastructure/atlas.sh infra-up          # PostgreSQL, object store, Prometheus, Grafana (+ Mosaico if configured)
infrastructure/atlas.sh migrate           # apply Alembic migrations
infrastructure/atlas.sh create-admin USER # password typed, never echoed (seed-dev: development users)
infrastructure/atlas.sh health            # liveness/readiness codes of every service
infrastructure/atlas.sh backup [DIR]      # pg_dump + object-store export with SHA-256 files
infrastructure/atlas.sh infra-down        # stop containers; volumes are kept (never `down -v`)
```

All services bind to loopback (Gateway 8000, perception 8100, database 5433, object store 9000, Prometheus 9090,
Grafana 3000). Exposing them needs a TLS reverse proxy and `TWIN_OPS_COOKIE_SECURE=true`; see
[deployment.md](../guides/deployment.md). Console usage is in [user-guide.md](../guides/user-guide.md).

## Measured behaviour and limitations

| Check | Result |
|---|---|
| Database and object store stopped and restarted during operation | no mission history lost; `database_failure` / `storage_failure` raised and resolved |
| Replay of a recorded mission against independent records | path length 212.11 m vs 212.135 m recorded, final position 0.18 m from the station, events identical |
| Write load with three AMRs and perception | per-job flushing left the queue ~60 s behind and per-feedback updates delayed final statuses ~40 s; both fixed by bulk flushes and the 2 s progress throttle |
| Scenario catalogue | every scenario and A/B/C variant passed on the final code |

Full validation results are in [validation.md](../validation.md).

- A database outage longer than the retry buffer loses writes; the loss is bounded, counted and recorded as a
  `storage_gap`, not recovered.
- Login is impossible while the database is down (503), and existing sessions stop being accepted once their 10 s
  verification cache expires; operation through the service token is unaffected.
- Only one scenario run at a time on one workstation.
- The battery model is illustrative, not calibrated to any vehicle.
- Media cleanup removes at most 500 expired objects per hourly pass; table retention deletes run as one transaction
  per pass.

## Source files

| Concept | Path |
|---|---|
| Wiring into the Gateway, snapshots, health watchers, retention | [`ops/runtime.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/runtime.py) |
| Schema and migrations | [`ops/schema.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/schema.py), [`ops/migrations/versions/`](../../src/digital_twin_gateway/digital_twin_gateway/ops/migrations/versions/) |
| Asynchronous writer | [`ops/db.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/db.py) |
| Event contract and bus | [`ops/events.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/events.py), [`shared/schemas/operational-event.v1.schema.json`](../../shared/schemas/operational-event.v1.schema.json) |
| REST API (history, replay, alerts, media, config, scenarios, dashboard, readiness) | [`ops/api.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/api.py) |
| Alerts | [`ops/alerts.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/alerts.py) |
| Media store | [`ops/media.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/media.py) |
| Authentication, RBAC, audit | [`ops/auth.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/auth.py) |
| Versioned configuration | [`ops/configstore.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/configstore.py) |
| Mission records and metrics | [`ops/missions.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/missions.py) |
| Simulated battery | [`amr_lite_sim/battery.py`](../../src/amr_lite_sim/amr_lite_sim/battery.py) |
| Scenarios | [`ops/scenario_defs.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/scenario_defs.py), [`ops/scenarios.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/scenarios.py), [`ops/scenario_runner.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/scenario_runner.py) |
| Metrics, logs, settings, CLI | [`ops/metrics.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/metrics.py), [`ops/logging_setup.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/logging_setup.py), [`ops/settings.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/settings.py), [`ops/cli.py`](../../src/digital_twin_gateway/digital_twin_gateway/ops/cli.py) |
| Containers, Prometheus, Grafana, task runner | [`infrastructure/operations/`](../../infrastructure/operations/), [`infrastructure/atlas.sh`](../../infrastructure/atlas.sh) |
| Tests | [`test/test_ops.py`](../../src/digital_twin_gateway/test/test_ops.py) |

*Replaces: PHASE_10_PERSISTENCE_REPLAY_ALERTS.md, PHASE_11_APPLICATION_MANAGEMENT.md, PHASE_12_SIMULATION_OBSERVABILITY.md.*
