# Protocol reference

This page lists the interfaces between the Gateway, the perception service and the browsers. The complete,
machine-generated route lists are the OpenAPI documents (`/openapi.json` on the Gateway,
[`shared/schemas/gateway.openapi.json`](../../shared/schemas/gateway.openapi.json) and
[`shared/schemas/perception.openapi.json`](../../shared/schemas/perception.openapi.json)). For the bigger picture,
see the [architecture](../architecture.md).

- [Conventions](#conventions)
- [Gateway endpoints](#gateway-endpoints)
- [World state (world-state v1)](#world-state-world-state-v1)
- [Commands](#commands)
- [Route graph and route status](#route-graph-and-route-status)
- [Perception ingest and occupancy](#perception-ingest-and-occupancy)
- [Perception service (port 8100)](#perception-service-port-8100)
- [Operational data](#operational-data)
- [Legacy twin-state streams](#legacy-twin-state-streams)
- [Changing a contract](#changing-a-contract)

## Conventions

| Topic | Rule |
|---|---|
| Base URLs | Gateway `http://127.0.0.1:8000`, perception service `http://127.0.0.1:8100` |
| Encoding | UTF-8 JSON; contracts are JSON Schema 2020-12 files in [`shared/schemas`](../../shared/schemas) |
| Version | `protocol_version: "1.0"` on every versioned message; WebSocket URLs accept `?protocol_version=1.0`. An unsupported version is refused before the handshake |
| Strictness | Models forbid unknown fields (`additionalProperties: false`). New fields are additive and optional; anything else is a new version |
| Authentication | Every route except `GET /api/v1/health` (and the perception service's `/health`) needs the `atlas_session` cookie (HttpOnly, from `POST /api/v1/auth/login`) or the bearer service token. Non-browser WebSocket clients may pass `?token=`; it is redacted from every log |
| Authorisation | Role-based permissions per route (viewer, operator, supervisor, admin); see [operations](../subsystems/operations.md) |
| Origins | HTTP allows only configured CORS origins. WebSockets check `Origin` separately; mutations from foreign origins are refused |
| Clocks | `timestamp` / `*_wall` fields are timezone-aware UTC wall time. `sim_time` / `simulation.time` are simulation seconds and may pause or reset. Ages use a monotonic wall clock |
| Sessions | `session_id` identifies one Gateway process and changes on restart. `sequence` increases strictly within a session; a new `session_id` resets comparisons |

WebSocket behaviour is the same for every stream:

| Situation | Result |
|---|---|
| Too many clients (default 64) | refused |
| Client sends an application message | closed with 1008 |
| Slow client | its queue holds one snapshot; a newer one replaces it; a send blocked for 2 s disconnects it |
| Gateway shutdown | sockets closed with 1001 (or Uvicorn's 1012) |

## Gateway endpoints

All routes are under `/api/v1` unless shown otherwise.

| Group | Routes |
|---|---|
| Health and readiness | `GET /health` (process only, no auth) · `GET /ready` (`ready`, `fleet_ready`, per-component `checks`) · `GET /status` · `GET /navigation` |
| World | `WS /ws/v1/world` · `GET /world` · `GET /world/scene` (compiled campus scene) |
| Commands | `POST /missions` · `DELETE /missions/{robot_id}` · `POST /obstacles` · `DELETE /obstacles/{id}` · `DELETE /obstacles` |
| Routes | `GET /graph/connections` (campus graph connections with geometry and metadata, for manual restrictions) · `GET /routes/graph`, `GET /routes/status` (legacy, see below) |
| Restrictions and occupancy | `GET /restrictions` · `POST /restrictions` · `DELETE /restrictions/{connection}` · `GET /occupancy` · `GET /occupancy/zones` · `GET /perception/mode` · `PUT /perception/mode` |
| Perception ingest | `POST /perception/observations` · `POST /perception/status` · `GET /internal/sources/{id}` |
| Auth and users | `POST /auth/login` · `POST /auth/logout` · `GET /auth/me` · `POST /auth/password` · `GET /admin/users` · `POST /admin/users` · `GET /admin/audit` |
| Configuration | `GET /config/entities` · `GET /config/history/{id}` · `GET`/`POST /config/sources` · `PUT /config/sources/{id}/settings` · `GET`/`POST /config/sources/{id}/calibrations` |
| Models | `GET /models` · `POST /models/{id}/activate` · `POST /models/rollback` |
| Events and alerts | `GET /events/recent` · `GET /alerts` · `GET /alerts/active` · `GET /alerts/{id}` · `POST /alerts/{id}/ack` |
| History and replay | `GET /history/{sessions,events,missions,missions/{id},trajectories,occupancy,observations,restrictions}` · `GET /replay/{session}/{range,frames,events}` |
| Media | `GET /media` · `POST /media` · `GET /media/{id}` |
| Scenarios and faults | `GET /scenarios` · `POST /scenarios/{id}/runs` · `GET /scenarios/runs` · `GET /scenarios/runs/{id}` · `POST /scenarios/runs/{id}/cancel` · `GET`/`PUT`/`DELETE /faults/link` (development and scenario runs only) |
| Dashboard and metrics | `GET /dashboard/summary` · `GET /metrics` (Prometheus format; loopback or `dashboard.read`) |

## World state (world-state v1)

`WS /ws/v1/world?protocol_version=1.0` sends one snapshot on connect, then one every 1/20 s (configurable with
`world_publication_hz`). `GET /api/v1/world` returns the latest snapshot without advancing the sequence.
Schema: [`world-state.v1.schema.json`](../../shared/schemas/world-state.v1.schema.json).

| Field | Content |
|---|---|
| `protocol_version`, `message_type` | `"1.0"`, `"world_state"` |
| `session_id`, `sequence`, `timestamp`, `server_wall_time` | identity and timing of the snapshot |
| `simulation` | simulation time, real-time factor, availability (from the engine's `/clock` progress), paused state |
| `connection` | Gateway, ROS executor and engine availability, client count, publication rates |
| `entities` (≤ 256) | every robot, forklift and worker: id, type, pose, velocity, footprint, safety-field state, battery (AMRs, simulated) |
| `robots` (≤ 16) | per AMR: navigation state, mission (destination, status, `waiting_for`, `blocking_robot`), operational route and its revision, Nav2 plan |
| `obstacles` (≤ 256) | placed and scripted obstacles |
| `events` (≤ 50) | recent engine and Gateway events (contacts, mission changes, holds) |
| `stations`, `corridors` | current station owners and queues; narrow-corridor claims |
| `occupancy` | evaluation mode, zones with state, reason, sources, `coverage` / `partial_coverage`, fused objects with position uncertainty (σ) and `observed_wall` |
| `restrictions` | closed graph connections: source, reason, confidence, expiry, blocking objects |
| `alerts` | active alert summary |
| `storage` | database and object-store availability |
| `mode` | `LIVE` or `SCENARIO` |

Availability values used across the world state and status endpoints:

| State | Meaning |
|---|---|
| `unknown` | nothing observed yet during the first 10 s of Gateway uptime |
| `online` | last receipt or progress less than 2 s ago, ROS executor alive |
| `stale` | observed before, but 2–10 s ago; last values kept and marked old |
| `offline` | nothing for 10 s, or the ROS executor stopped (inferred, not proof of a physical disconnection) |

Simulation availability needs two different clock samples: a paused clock turns stale even if identical samples keep
arriving.

## Commands

Commands return `command-result.v1` ([schema](../../shared/schemas/command-result.v1.schema.json)): `accepted`,
`command_id`, a reason when refused, and what was done.

| Command | Notes |
|---|---|
| `POST /api/v1/missions` | robot id, destination station, `strategy` (`graph` routes on the campus graph). Refused with a reason when the fleet is not ready, the robot already has an active mission, or no route exists. A refused concurrent request answers 409 |
| `DELETE /api/v1/missions/{robot_id}` | cancels the robot's mission (its Nav2 goal is cancelled) |
| `POST /api/v1/obstacles` | `kind`, `x`, `y`, `yaw`: places an obstacle in the engine |
| `DELETE /api/v1/obstacles/{id}`, `DELETE /api/v1/obstacles` | removes one or all placed obstacles |

## Route graph and route status

Mission routes reach the browser inside the world state: each robot's mission carries its operational route on the
campus graph (`robots[].mission.route`: waypoints in world coordinates, length, algorithm, revision and the reason of
the last replan). No separate request is needed. How routes are chosen is explained in
[routing](../subsystems/routing.md).

Two older read-only resources remain for the standalone route executor and the warehouse graph of the Gazebo era. The
current web app does not call them.

| Endpoint | Contract | Content |
|---|---|---|
| `GET /api/v1/routes/graph` | [`route-graph.v1`](../../shared/schemas/route-graph.v1.schema.json) | the warehouse graph artifact (`warehouse_graph.json`): nodes, connections with directed edge ids, stations, map-validation status and the world → map registration. 503 when the artifact is missing |
| `GET /api/v1/routes/status` | [`route-status.v1`](../../shared/schemas/route-status.v1.schema.json) | the last `/route_planner/status` document of the standalone executor, with `availability`, `received_at`, `age_seconds`; `route: null` before any route |

`/route_planner/status` is a latched `std_msgs/String` (reliable, transient-local, depth 1). The Gateway caps it at
256 KiB and validates it strictly. Its geometry is in the map frame and must be transformed with the graph's
registration.

## Perception ingest and occupancy

`POST /api/v1/perception/observations` (permission `perception.ingest`) takes the observation batch of one frame of
one source:

| Field | Content |
|---|---|
| identity | source id, perception session, engine session, frame sequence |
| time | `sim_time`, `captured_wall` |
| versions | calibration version, model version |
| `coverage` | per zone: covered fraction from this camera |
| `observations` | per tracked object: track id, class, confidence, world `x`, `y`, σ, velocity |

Out-of-order frames from the same perception session are refused. The Gateway fuses batches into zone occupancy and
restrictions; the result appears in the world state (`occupancy`, `restrictions`) and in `GET /api/v1/occupancy`.
How states and restrictions are decided is explained in [perception](../subsystems/perception.md).

## Perception service (port 8100)

Every simulated camera is registered when the service starts: 8 fixed (`fixed:cam_01` … `cam_08`) and 3 onboard
(`onboard:amr_01` … `amr_03`); physical sources come from the Gateway catalogue. Registration, video streaming and
inference are separate states. Browser types: `web/digital-twin/src/ops/cameraState.ts`; a test checks that the
service sends every field they require.

| Interface | Contract |
|---|---|
| `GET /api/v1/perception/health` | no auth. `ready`, `worker`, `registered` per group, `gateway_sync` (`online` / `unreachable` / `unknown`), `profile`, `inference_sources` |
| `GET /api/v1/perception/status` | adds the scheduler (`allocation` per source, `allocated_fps`, `model_queue`) and the catalogue sync state |
| `GET /api/v1/perception/sources`, `/sources/{id}` | one record per camera (see below) |
| `GET /api/v1/perception/sources/{id}/thumbnail.jpg`, `/frame.jpg` | newest frame (header `X-Frame-Age-S`) |
| `GET /api/v1/perception/coverage` | free-floor grid and per-cell coverage counts (geometric and effective), floor fractions, per-camera footprints and zones, current onboard footprints. Effective coverage is an estimate, not a guarantee |
| `GET /api/v1/perception/profiles` | performance profiles from `vision/configs/inference.yaml` |
| `POST /api/v1/perception/config` | switch profile |
| `POST /api/v1/perception/sources/{id}/settings` | `{settings, version, active}`: with `version`, the Gateway's persisted settings; without, a runtime override. 422 on invalid values |
| `POST /api/v1/perception/sources/{id}/{enable,disable}` | runtime inference override (not persisted). `fail` / `restore`: fault injection for development and scenarios |
| `GET /api/v1/perception/models`, `POST /model`, `POST /model/rollback` | model registry |
| `GET /api/v1/perception/metrics` | Prometheus metrics |
| `WS /ws/v1/perception?source_id=` or `?robot_id=` | video stream (below) |

Source record fields:

| Field | Values |
|---|---|
| identity | `id`, `kind`, `group` (`fixed` / `onboard` / `external`), `label`, `location`, `robot_id` / `camera_id`, `origin` (`config` / `gateway` / `discovered`) |
| connection | `connection_status`: `registered`, `connecting`, `online`, `stale`, `offline`, `error`, `unavailable` (onboard camera of a robot missing from the world state), `disabled`; `source_available`, `last_frame_at`, `capture_fps` |
| stream | viewers, mode (`inference` / `preview` / `probe` / `idle`), preview quality and rate |
| inference | `state` (`disabled` / `starting` / `running` / `paused` / `failed`), `reason`, `enabled`, `demand`, `target_fps`, `scheduled_fps`, `tier` (`operational` / `viewed` / `background`); `inference_running`, `occupancy_active`, `calibration_status`, `last_detection_at` |
| settings | effective `settings`, `settings_origin` (`profile` / `gateway` / `runtime` / `cli`), `settings_version`, `settings_error` |
| performance | `processing` (FPS, latency p50/p95, inference p50/p95), `ros_topics` |

**Video stream.** `WS /ws/v1/perception` accepts `quality` (`auto` / `low` / `medium` / `high`), `fps` (per-viewer
cap) and `inference=on` (detect on demand while connected). Each binary message is: a little-endian `uint32` header
length, a JSON header, then a JPEG. The header carries `label`, `mode`, the source's inference state plus `ran`
(whether this frame went through the model; raw frames carry no detections), detections and world estimates,
rejection reasons, calibration, per-stage timing, model, `published_wall`, `connection_status`,
`jpeg_width` / `jpeg_height` (the JPEG may be smaller than the frame; box coordinates use the frame's `width` ×
`height`), `occupancy_contribution`, and `replayed` / `replay_age_s` for the newest frame replayed to a new viewer.
An unknown source is closed with 1008.

**Camera settings (Gateway).** `PUT /api/v1/config/sources/{id}/settings` (permission `perception.config`) stores
`{version, settings}` with optimistic versioning (409 on a stale version), an audit record and a configuration-history
entry. Keys: `inference_enabled`, `inference_fps` (0.2–15), `occupancy`, `preview_quality`, `preview_fps` (0.2–15),
`image_size` (480 / 640 / 800 / 960 / 1280 / null), `confidence_threshold` (0.05–0.95 / null); `null` restores the
profile default. The Gateway pushes the change to the perception service at once; `perception.applied` tells whether
it took effect immediately (otherwise the service's 3 s catalogue sync applies it).

## Operational data

| Interface | Contract |
|---|---|
| events | [`operational-event.v1`](../../shared/schemas/operational-event.v1.schema.json): stable id, source, clock domain, correlation id. Served by `/api/v1/events/recent` and `/api/v1/history/events` |
| history | `/api/v1/history/*`: filters, pagination, CSV and JSON export |
| replay | `/api/v1/replay/{session}/range`, `/frames`, `/events`: read-only, from the database only |
| media | `/api/v1/media`: evidence frames stored in the object store |

Details: [operations](../subsystems/operations.md).

## Legacy twin-state streams

The first versions of the Gateway published an odometry-only twin state. The routes still exist for compatibility,
but no current page uses them.

| Route | Schema |
|---|---|
| `GET /api/v1/state`, `WS /ws/v1/twin` | [`twin-state.schema.json`](../../shared/schemas/twin-state.schema.json) (robots from odometry only) |
| `GET /api/v2/state`, `WS /ws/v2/twin` | [`twin-state-v2.schema.json`](../../shared/schemas/twin-state-v2.schema.json) |
| `GET /api/v1/status` | [`connection-status.schema.json`](../../shared/schemas/connection-status.schema.json) |
| `GET /api/v1/scene` | [`warehouse-scene.schema.json`](../../shared/schemas/warehouse-scene.schema.json) |

## Changing a contract

1. Change the Pydantic model in the Gateway (or the perception service).
2. Regenerate the schemas: `python src/digital_twin_gateway/scripts/export_schemas.py` (and
   `vision/scripts/export_openapi.py` for the perception service).
3. In `web/digital-twin`: `npm run generate:types`, then `npm run build` (it fails on type drift).
4. Restart the perception service: its render worker validates every world state against the schema and silently
   drops states that do not match.
5. Run `infrastructure/atlas.sh test`.

Browsers reject incompatible data, show the disconnection and retry with bounded backoff.
