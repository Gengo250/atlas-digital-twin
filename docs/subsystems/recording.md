# Raw ROS recording (Mosaico)

The Digital Twin Recorder is an independent ROS 2 process that subscribes to real topics of the running simulation
and persists them in [Mosaico](https://github.com/mosaico-labs/mosaico) (`mosaicod` + PostgreSQL + object store)
through the official Python SDK. It records raw telemetry for offline analysis: odometry, IMU, the engine's
ground-truth world state, simulation events, obstacles, navigation status and, optionally, plans, TF and both
LiDARs. It owns the recording inventory, the typed data representation, execution metadata, integrity verification
and the history CLI. It does not own operational history, replay or alerts: those live in the Gateway's PostgreSQL
database (see [operations.md](operations.md)). Nothing else depends on it: the simulator, Nav2, the Gateway and the
browser keep running when the Recorder or Mosaico is down. Code: [`src/digital_twin_recorder/`](../../src/digital_twin_recorder/);
storage services: [`infrastructure/mosaico/`](../../infrastructure/mosaico/).

```mermaid
flowchart LR
    ROS["ROS 2 graph<br/>(lite engine, Nav2, AMCL)"]
    NODE["Recorder ROS process<br/>convert, decimate, SHA-256"]
    Q["multiprocessing queue<br/>2048 records"]
    WORK["Storage worker process<br/>(Mosaico SDK)"]
    MD["mosaicod 0.7.0-rc"]
    PG[("PostgreSQL 16<br/>catalog, volume metadata")]
    OBJ[("Object store<br/>Parquet chunks, volume objects")]
    REP["Local report<br/>recordings/ID/report.json"]
    HIST["history CLI<br/>(no ROS needed)"]

    ROS -->|"rclpy subscriptions"| NODE
    NODE -->|"put, never blocks"| Q
    Q --> WORK
    WORK -->|"Arrow Flight / gRPC"| MD
    MD --> PG
    MD --> OBJ
    NODE --> REP
    HIST --> MD
```

## How it differs from the operational database

| | Mosaico recording | Operational database |
|---|---|---|
| Purpose | raw topic streams for offline analysis and verification | operational history, replay, alerts, users, audit, KPIs |
| Writer | this Recorder, started by hand | the Gateway, always on when configured |
| Content | ROS messages as published (sim-time stamps, original frames) | operational events, missions, 2 Hz world snapshots, alerts |
| Unit | one sequence per execution, finalized and verified | rows per Gateway session |
| Read by | `history` CLI / Python API | REST history and replay API, console |

The console's Replay view reads the operational database, never Mosaico. The two stores have separate Compose
projects, volumes and credentials, and each can fail without affecting the other.

## How it works

### Recording inventory

Topics, types and publisher QoS were verified on the running lite stack with
[`scripts/inspect_topics.py`](../../src/digital_twin_recorder/scripts/inspect_topics.py); the inventory is code in
[`topics.py`](../../src/digital_twin_recorder/digital_twin_recorder/topics.py).

| Topic | Type | Source rate | Profile | Required | Stored by default |
|---|---|---|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | 50 Hz | core | yes | every message (`--odom-hz`) |
| `/imu/data` | `sensor_msgs/msg/Imu` | 50 Hz | core | yes | every message (`--imu-hz`) |
| `/lite_sim/world_state` | `amr_lite_interfaces/msg/WorldState` | 30 Hz, ~3 KB | core (lite) | yes | ≤ 10 Hz (`--world-state-hz`, 0 = 30 Hz) |
| `/lite_sim/events` | `amr_lite_interfaces/msg/SimEvent` | on event | core (lite) | no | every event |
| `/lite_sim/obstacles` | `amr_lite_interfaces/msg/ObstacleArray` | on change, latched | core (lite) | yes | every change |
| `/navigate_to_pose/_action/status` | `action_msgs/msg/GoalStatusArray` | on change, latched | core | no | every change |
| `/navigation/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz / on change | core | no | every message |
| `/plan` | `nav_msgs/msg/Path` | ~1 Hz, ~44 KB | extended | no | every plan (`--plan-hz`) |
| `/tf` | `tf2_msgs/msg/TFMessage` | 77 Hz | extended | no | only `map -> odom` (`--tf-pair`) |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | once, latched | extended | no | every message |
| `/scan` | `sensor_msgs/msg/LaserScan` (361 beams) | 15 Hz | extended | yes | ≤ 2 Hz (`--scan-hz`, 0 = full rate) |
| `/top_scan` | `sensor_msgs/msg/LaserScan` (720 beams) | 10 Hz | extended | yes | ≤ 2 Hz (`--scan-hz`) |

- **core** holds what reconstructs motion and operations; **extended** adds plans, the AMCL correction, static
  transforms and both scanners.
- Not recorded: `odom -> base_link` on `/tf` (duplicates `/odom`), `/clock` (every record keeps its simulation
  stamp), costmaps, `/joint_states`, `/digital_twin/simulation/poses` (duplicates the world state).
- Subscriptions use the most permissive QoS compatible with each publisher: best effort for sensors, reliable for
  events, transient-local for latched topics.
- **Decimation** keeps a message when at least 1/rate seconds of simulation time passed since the last kept one.
  Received, recorded, decimated and filtered counts per topic go into the execution summary, so nothing is dropped
  silently.
- **Latched topics** (`/lite_sim/obstacles`, action status, `/tf_static`) deliver their value once, when the
  subscription matches, usually before an execution starts. The Recorder keeps the latest value of each and writes
  it first in every execution; without this `/tf_static` had 0 samples in the first end-to-end run.
- **Required** topics must have samples for the execution to complete. Optional topics are created in Mosaico on
  their first message only, so absent topics leave no empty streams.

`/odom`, `/imu/data`, `/plan`, `/scan`, `/top_scan` and the Nav2 action status are the un-namespaced topics of
`amr_01`; the other robots publish under `/amr_02/…`, `/amr_03/…` (see [simulation.md](simulation.md)). The world
state carries every entity, so all robots, workers and forklifts are in every recording.

### Data representation

[`models/ontology.py`](../../src/digital_twin_recorder/digital_twin_recorder/models/ontology.py) defines one typed
Mosaico ontology per message kind, tagged by source and version (for example `digital_twin_ros_odometry_v1`,
`digital_twin_lite_world_state_v1`). A tag never changes once data exists: a new field or meaning gets a new `_v2`
class and readers select the class by the stored tag. Nested lists of structs carry entities, obstacles, goal
statuses, diagnostics, path poses and transforms.

Every record has:

| Field | Meaning |
|---|---|
| `robot_id` | the recording robot |
| `source_topic`, `frame_id` | origin topic and frame, unchanged |
| `source_timestamp_ns` | ROS header stamp (simulation time); for header-less action status and `/tf_static` the simulation-clock reception time, declared per topic as `source_stamp: reception` |
| `received_wall_ns` | Unix UTC ns at reception; also the Mosaico message timestamp |

Values are copied as published: odometry stays in `odom` (never relabelled as global), world-state entities are
engine ground truth in `world`, plans stay in `map`, scans in their sensor frame. Non-finite numbers are rejected
except in LaserScan ranges/intensities, where REP 117 gives `+inf` (no return) a meaning; the integrity hash
encodes them explicitly.

The SDK's ROS bridge (`mosaicolabs.ros_injector`, rosbags-based) ingests recorded bags offline and is installed in
the recorder environment for rosbag2 files. Live recording uses direct SDK ingestion instead, because that is what
provides the bounded queue, typed ontologies, identity checks and read-back verification.

### Execution metadata

One Mosaico sequence per execution, named `digital_twin_<backend>_<robot>_<UTC>_<uuid12>`. The sequence metadata,
written at creation by [`models/recording_metadata.py`](../../src/digital_twin_recorder/digital_twin_recorder/models/recording_metadata.py),
describes the running system as discovered, never guessed:

| Group | Keys |
|---|---|
| Execution | `execution_id`, `simulation_backend`, `simulator`, `recording_profile`, `robot_id`, `started_wall_utc`, `previous_execution_id` (after a recovery) |
| Scene and engine | `scene_id`, `scene_sha256`, `scene_geometry_sha256`, `simulation_session_id`, `simulation_epoch`, `engine_scene_sha256`, `sim_time_at_discovery_s` |
| Engine parameters | `simulation_profile`, `simulation_seed`, `simulation_step_s`, `simulation_target_real_time_factor` (from `/lite_sim`) |
| Map | `map_yaml`, `map_version` (image SHA-256), `map_registration` (only when a verified registration names that image) |
| Code and configuration | `git_commit`, `git_dirty`, `amr_config_sha256`, `recording_configuration` (+ SHA-256), `coordinate_frames`, `timestamp_semantics` |

Anything that could not be read is listed in `unavailable`. The finalization summary (topic `/recording/summary`,
written last) holds `ended_wall_utc`, `recording_wall_seconds`, `stop_reason`, per-topic count/SHA-256/first/last
record, the received/recorded/decimated/filtered counts, the engine session and the simulation-time span. A
sequence without it is incomplete by definition. The same data, plus the read-back verification, is written locally
to `recordings/<execution_id>/report.json`.

### Process split and lifecycle

ROS callbacks in [`ros/recorder_node.py`](../../src/digital_twin_recorder/digital_twin_recorder/ros/recorder_node.py)
only convert, decimate, hash and enqueue. A separate daemon process
([`storage/worker.py`](../../src/digital_twin_recorder/digital_twin_recorder/storage/worker.py)) owns the SDK, Arrow
transport, finalization and read-back. The split keeps SDK I/O, Arrow and NumPy 2 out of the ROS process and lets
the parent kill a stuck writer.

```mermaid
sequenceDiagram
    participant N as Recorder (ROS)
    participant S as Session
    participant W as Storage worker
    participant M as mosaicod
    N->>S: start (metadata discovered)
    S->>W: spawn daemon process
    W->>M: sequence_create(execution_id, metadata)
    W-->>S: state recording
    loop each kept message
        N->>S: enqueue record (bounded, non-blocking)
        S->>W: queue
        W->>M: push to topic writer
    end
    N->>S: stop (Ctrl+C, --duration)
    S->>W: finalize with summary
    W->>M: write /recording/summary, finalize
    W->>M: read back, compare counts and SHA-256
    W-->>S: completed (or failed with reason)
```

States: idle → connecting → recording → finalizing → completed, or failed (terminal). Completion requires the
finalized SDK session, samples on every required topic, no dropped records, no ingestion errors and a read-back whose
per-topic counts and SHA-256 equal what the ROS side hashed. A late worker message cannot turn a failed execution
into a completed one.

## Failure handling and recovery

| Condition | Behaviour |
|---|---|
| Queue full (2048 records) | the execution fails; ROS is never blocked |
| No worker heartbeat for 15 s (`--io-timeout`) | the execution fails; the worker also probes the server every 3 s |
| Finalization over 120 s (`--finalize-timeout`) | the execution fails; the worker is terminated, then killed |
| Mosaico down at start | exit 1 with the connection error (measured after ~13 s) |
| Mosaico down during recording | the execution fails with the reason; the partial sequence stays for diagnosis and retrieval refuses it as incomplete |
| `/clock` going back, a different engine `session_id`/`epoch`, a source stamp going back | the execution fails ("refusing to merge executions") |
| Recorder killed | the worker sees its parent gone and leaves the sequence incomplete |

Storage health is polled on a 0.2 s wall-clock (steady) timer, so it is checked even while simulation time stands
still. SDK buffers are bounded per topic by [`config.toml`](../../infrastructure/mosaico/config.toml) (90 % of a
4 MiB gRPC message).

With `--recover`, after a failure the Recorder waits `--recover-delay` (5 s), re-reads the running system and starts
a **new** execution whose metadata names the failed one in `previous_execution_id`. A failed execution is never
resumed or merged, and nothing is ever deleted automatically. The simulator, Nav2, the Gateway and its WebSocket
are unaffected by any of these failures.

## Storage infrastructure

[`infrastructure/mosaico/compose.yaml`](../../infrastructure/mosaico/compose.yaml), Compose project
`digital-twin-mosaico`:

| Service | Image | Storage | Network |
|---|---|---|---|
| `database` | `postgres:16.15` (pinned by digest) | named volume `metadata` | not published; private Compose network only |
| `mosaicod` | `ghcr.io/mosaico-labs/mosaicod:0.7.0-rc-c18683a` (pinned by digest) | named volume `objects` | `${MOSAICO_BIND_ADDRESS:-127.0.0.1}:${MOSAICO_PORT:-6726}` |

- The database password reaches both containers as a Docker secret (file in `/run/secrets`) from
  `MOSAICO_DB_PASSWORD` in the untracked `infrastructure/mosaico/.env` (mode 600). An existing `metadata` volume
  keeps the password it was initialised with.
- `mosaicod` waits for a healthy database, restarts `unless-stopped` and gets a 40 s stop grace period to drain
  active uploads.
- Health: `pg_isready` for the database. The `mosaicod` image is distroless; its check runs `mosaicod ps`, which only
  proves the catalog connection (it exits 0 even when the server is dead; the container itself stops when the
  server exits). Real readiness is an SDK round trip: `history health`.
- `infrastructure/atlas.sh infra-up` also starts Mosaico when its `.env` exists, and `infra-down` stops it.

> **Warning:** never run `docker compose down -v` and never delete the `metadata` or `objects` volumes: that is the
> only way recordings are lost. `stop` and plain `down` remove containers only.

**Separate storage server** (for example Docker Desktop on another LAN machine): add
[`compose.remote.yaml`](../../infrastructure/mosaico/compose.remote.yaml), which enables server-authenticated TLS and
API-key enforcement in `mosaicod`; PostgreSQL stays unpublished. Set `MOSAICO_BIND_ADDRESS` to the LAN/VPN interface
(never a public one), `MOSAICO_TLS_CERT_FILE` and `MOSAICO_TLS_KEY_FILE`, and create a key with
`docker compose exec mosaicod mosaicod api-key`. On the ROS machine the Recorder and the history CLI read
`MOSAICO_HOST`, `MOSAICO_PORT`, `MOSAICO_TLS_CERT_FILE` and `MOSAICO_API_KEY` from the environment. This overlay is
configuration-validated (`docker compose config`), not runtime-tested.

A native deployment without Docker ([`bootstrap_native.sh`](../../infrastructure/mosaico/bootstrap_native.sh),
[`local_services.py`](../../infrastructure/mosaico/local_services.py), data in `.runtime/mosaico`) still exists and
holds the earliest Gazebo-era recordings; it uses the same port, so run one deployment at a time.

## Configuration and commands

The Recorder runs in its own venv (`.venv-recorder`, Python 3.12, no system site-packages) so the SDK and NumPy 2
never enter the Gateway's `.venv`. Pins: `mosaicolabs` 0.7.0 (matches `mosaicod` 0.7.0-rc), `pyarrow` 26.0.0,
`numpy` 2.4.6, `pydantic` 2.14.1, `PyYAML` 6.0.1 ([`requirements.txt`](../../src/digital_twin_recorder/requirements.txt)).
Run it as a module with that interpreter: the console scripts installed by colcon get the Gateway venv's
interpreter, which deliberately has no SDK.

| Option | Default | Meaning |
|---|---|---|
| `--profile` | `core` | `core` or `extended` |
| `--simulation-backend` | `lite` | `gazebo` keeps the legacy warehouse inventory (no lite topics) |
| `--robot-id`, `--odom-topic`, `--imu-topic` | `amr_01`, `/odom`, `/imu/data` | recording robot and its topics |
| `--world-state-hz` / `--scan-hz` / `--plan-hz` | 10 / 2 / 0 | rate caps on simulation time (0 = every message) |
| `--odom-hz` / `--imu-hz` | 0 / 0 | rate caps |
| `--tf-pair PARENT:CHILD` | `map:odom` | repeatable; extended profile |
| `--duration` | 0 | wall seconds after storage is ready; 0 = until Ctrl+C |
| `--queue-size`, `--io-timeout`, `--finalize-timeout`, `--discovery-timeout` | 2048, 15, 120, 10 | bounds and deadlines |
| `--recover`, `--recover-delay` | off, 5 | start a new execution after a failure |
| `--output` | `recordings` | local `report.json` directory |

```bash
# Storage (first time: cp .env.example .env && chmod 600 .env, set MOSAICO_DB_PASSWORD)
cd infrastructure/mosaico && docker compose up -d --wait && cd ../..

# One-time recorder environment
python3 -m venv --without-pip .venv-recorder
env -u PYTHONPATH .venv/bin/python -m pip --python .venv-recorder install pip -r src/digital_twin_recorder/requirements.txt pytest==8.4.2

# Record the running lite stack (same ROS_DOMAIN_ID); Ctrl+C finalizes and verifies
source /opt/ros/jazzy/setup.bash && source install/setup.bash
.venv-recorder/bin/python -m digital_twin_recorder.ros.recorder_node --profile extended --recover

# Historical retrieval (needs only Mosaico)
H=".venv-recorder/bin/python -m digital_twin_recorder.storage.history"
$H health
$H list
$H verify <execution_id> --expected recordings/<execution_id>/report.json
$H export <execution_id> --topic /odom --sim-from 60 --sim-to 70 --output odom.jsonl
$H trajectory <execution_id> --entity EMP-1 --output forklift.csv
```

## Historical retrieval

[`storage/history.py`](../../src/digital_twin_recorder/digital_twin_recorder/storage/history.py) needs only Mosaico
(no ROS graph, no simulator):

| Command | Result |
|---|---|
| `health` | server version and sequence count; exit 1 if unreachable |
| `list` | executions with backend, robot, profile, start/end, status, counts, bytes |
| `show <id>` | metadata, summary, per-topic ontology, size and time range |
| `verify <id> [--expected report.json]` | per-topic counts and SHA-256 against the ROS-side hashes |
| `export <id> [--topic T] [--sim-from/--sim-to] [--wall-from/--wall-to] [--limit N]` | JSON lines |
| `trajectory <id> [--entity E] [--source world_state\|odometry]` | CSV of poses (world or odom frame) and path length |

The same functions are importable (`history.open_client()`, `list_recordings`, `records`, `trajectory`) and read
the connection from the environment. The older verifier
([`scripts/verify_persistence.py`](../../src/digital_twin_recorder/scripts/verify_persistence.py),
[`storage/retrieval.py`](../../src/digital_twin_recorder/digital_twin_recorder/storage/retrieval.py)) still reads both
schema 1.0 (odometry and IMU only) and 2.0 recordings.

## Measured behaviour

Measured on the real lite navigation stack (Nav2, workers and forklifts, no fake publishers) with Mosaico from Compose:

| Check | Result |
|---|---|
| Extended recording during a Nav2 mission | completed and verified: 15 919 records in 12 topics, 6.97 MB |
| `mosaicod` stopped during a core recording (`--recover`, `--io-timeout 5`) | execution failed ~10 s after the daemon exited; restarts failed while it was down; the next one completed and verified with `previous_execution_id` set. Engine RTF stayed 1.000–1.004 and the Gateway WebSocket at 20 Hz |
| Simulator restarted under a running recorder | clock reset detected; the new execution carries the new engine session id |
| Containers recreated (`down` + `up`, volumes kept) | every sequence listed and verified again, interrupted ones refused as incomplete |
| `history trajectory` vs live measurement | path 60.213 m vs 60.21 m measured through the Gateway |
| Storage rate at default rates | core 15–20 KiB/s, extended 50–61 KiB/s of wall time (≈ 55–70 and 175–215 MiB per hour) |

Recorder tests (`atlas.sh test` runs them; the Mosaico integration test is opt-in with `MOSAICO_TEST_HOST`) disable
pytest plugin autoload so ROS launch-testing plugins never load into the storage venv. Further results are in
[validation.md](../validation.md).

## Limitations

- One recording robot per Recorder process; Nav2, scan and plan topics are those of `amr_01` (the un-namespaced
  robot). The world state still holds every entity.
- Scans and world state are decimated by default; full rates are an explicit choice and grow the store accordingly.
- Execution metadata is written at sequence creation (the SDK has no metadata update); the end state lives in the
  finalization summary.
- A storage outage leaves a gap between two sequences; the second names the first.
- The history CLI streams through the SDK; very long recordings are read sequentially.
- Not runtime-tested: the Gazebo backend of the current Recorder (unit-tested only), the TLS/API-key overlay, a
  Windows Docker host. The legacy Gazebo validation harness
  ([`scripts/validate_phase2.py`](../../src/digital_twin_recorder/scripts/validate_phase2.py)) uses the native
  storage deployment and refuses occupied ports, so stop the Compose services before running it.

## Source files

| Concept | Path |
|---|---|
| Recording inventory | [`topics.py`](../../src/digital_twin_recorder/digital_twin_recorder/topics.py) |
| Configuration | [`config.py`](../../src/digital_twin_recorder/digital_twin_recorder/config.py) |
| ROS node (subscriptions, decimation, identity checks, latched values) | [`ros/recorder_node.py`](../../src/digital_twin_recorder/digital_twin_recorder/ros/recorder_node.py) |
| Execution lifecycle | [`storage/session.py`](../../src/digital_twin_recorder/digital_twin_recorder/storage/session.py) |
| SDK writer process | [`storage/worker.py`](../../src/digital_twin_recorder/digital_twin_recorder/storage/worker.py) |
| Records and ontologies | [`models/records.py`](../../src/digital_twin_recorder/digital_twin_recorder/models/records.py), [`models/ontology.py`](../../src/digital_twin_recorder/digital_twin_recorder/models/ontology.py) |
| Execution metadata | [`models/recording_metadata.py`](../../src/digital_twin_recorder/digital_twin_recorder/models/recording_metadata.py) |
| History CLI and verification | [`storage/history.py`](../../src/digital_twin_recorder/digital_twin_recorder/storage/history.py), [`storage/retrieval.py`](../../src/digital_twin_recorder/digital_twin_recorder/storage/retrieval.py) |
| Topic inspection | [`scripts/inspect_topics.py`](../../src/digital_twin_recorder/scripts/inspect_topics.py) |
| Gazebo launch file | [`launch/digital_twin_recording.launch.py`](../../src/digital_twin_recorder/launch/digital_twin_recording.launch.py) |
| Storage services | [`infrastructure/mosaico/`](../../infrastructure/mosaico/) |
| Tests | [`test/`](../../src/digital_twin_recorder/test/) |

*Replaces: PHASE_2_STORAGE.md.*
