# MVP requirements matrix

Status as of 2026-12-07, branch `feature/phase6-lite-runtime` (uncommitted working tree). A requirement is
`IMPLEMENTED_AND_VALIDATED` only when its acceptance test was executed and passed; everything ran on the simulated
campus (lite engine, rendered cameras) on one workstation. No physical robot, camera or laboratory was available.
That is stated per requirement and is never counted as validated. Acceptance scenarios A–J:
`MVP_FINAL_VALIDATION.md`; evidence under `evidence/`.

Statuses: IMPLEMENTED_AND_VALIDATED · IMPLEMENTED_NOT_FULLY_VALIDATED · PARTIALLY_IMPLEMENTED ·
BLOCKED_EXTERNAL_DEPENDENCY · FAILED_ACCEPTANCE_CRITERION.

## Common requirements

| ID | Requirement | Status | Implementation | Evidence (executed) | Not covered |
|---|---|---|---|---|---|
| RC-01 | Authentication and access profiles | IMPLEMENTED_AND_VALIDATED | argon2id, server-side sessions in HttpOnly cookies, lockout, RBAC ADMIN/OPERATOR/VIEWER, service token, Origin check (`ops/auth.py`) | E2E steps 1–7, 25–29 (`evidence/e2e/report.json`); `test_ops.py` (login, lockout, RBAC, WebSocket auth, audit without secrets) | TLS termination (reverse proxy) not provided |
| RC-02 | Entity and source management | IMPLEMENTED_NOT_FULLY_VALIDATED | versioned entity/source/calibration configuration, geometry refused (`ops/configstore.py`); per-camera settings persisted and audited (`PUT /config/sources/{id}/settings`, Phase 15); sources enable/disable/fail/restore (perception service) | `test_ops.py` (versioning, optimistic concurrency, geometry refusal, camera settings); Phase 15 browser tests G (inference toggle persisted from the console) and I (settings survive a full restart) | physical sources never configured |
| RC-03 | Video ingestion | IMPLEMENTED_NOT_FULLY_VALIDATED | 11 rendered cameras always registered (8 fixed, 3 onboard; Phase 15), raw video independent of inference, OpenCV sources for USB / file / RTSP with reconnection (`atlas_vision/sources.py`) | rendered sources live (Phase 15 browser tests A–H, start orders A–F); file source and injected disconnection in `test_perception_pieces.py` | no physical camera or stream (BLOCKED externally) |
| RC-04 | Telemetry ingestion | IMPLEMENTED_AND_VALIDATED | ROS world state from the lite engine and Nav2, freshness per source, refusal of commands on stale telemetry | A (3 robots), G (delay/loss: stale detection, refused command, recovery), H | — |
| RC-05 | Computer vision pipeline | IMPLEMENTED_NOT_FULLY_VALIDATED | YOLO26n (GPU), ByteTrack, ground projection with σ and rejection reasons, coverage, occupancy fusion | B, C (real inference on rendered frames); model comparison (`evidence/perception/model_comparison`); reference 720p @ 4.99 FPS; three-AMR workload on the final code: fixed camera 5.02 FPS, onboard 2.99–3.01 FPS (P13.5) | synthetic data only (Experiment C BLOCKED) |
| RC-06 | Digital Twin state updates | IMPLEMENTED_AND_VALIDATED | world-state v1 over WebSocket (entities, missions, occupancy, restrictions, alerts, storage) | observation → client p95 0.11–0.49 s (target ≤ 2 s) on every workload (`evidence/performance/`); A; E2E 8–14 | browser drawing time not included (one animation frame) |
| RC-07 | Historical data and replay | IMPLEMENTED_AND_VALIDATED | history API (filters, pagination, CSV/JSON), replay from stored snapshots, read-only | I (path 212.11 vs 212.135 m, events identical, POST 405); E2E 19–22 | — |
| RC-08 | Isolated scenario simulation | IMPLEMENTED_AND_VALIDATED | isolated stack per run (ROS domain 57, Gateway 8010, perception 8110), failure injection, A/B/C variants, alerts and restrictions scoped to the run | J; scenarios 2026-12-07: abc_corridor A/B/C, abc_aisle A/B/C, three_amr_operations, perception_failure, engine_pause (after F12.16) passed; index `evidence/scenarios/batch_2026-12-07_index.json`. The batch found 8 defects (F12.11–F12.18), each fixed and re-run | A/B variants are single runs; variance across seeds not characterised |
| RC-09 | Alerts and acknowledgement | IMPLEMENTED_AND_VALIDATED | lifecycle OPEN → ACKNOWLEDGED → RESOLVED, deduplication, rate limit, evidence frames | C (alert + stored frame, SHA-256), D, F (camera + inference alerts raised and resolved), H; E2E 17–18 | — |
| RC-10 | Documented API | IMPLEMENTED_AND_VALIDATED | OpenAPI 3 generated from the routes (`shared/schemas/gateway.openapi.json`, `/docs`), JSON Schemas for world state, commands and events, `COMMUNICATION_PROTOCOL.md` | `test_committed_openapi_matches_routes`, `test_committed_schemas_match_models` | — |
| RC-11 | Persistence and media storage | IMPLEMENTED_AND_VALIDATED | PostgreSQL 16 (SQLAlchemy 2 + Alembic), async bounded writer with retry buffer and gap events; S3-compatible media with SHA-256 | H (database and object store stopped/restarted: no lost mission history, alerts, gap recorded); C (media); A (status persisted within 0.1 s) | Mosaico (raw ROS recordings) not part of H |
| RC-12 | Observability | IMPLEMENTED_AND_VALIDATED | Prometheus metrics (Gateway, perception), Grafana dashboard (27 panels), JSON logs with secret redaction, `/health`, `/ready` | `evidence/observability/` (targets up, queries, provisioned dashboard); `test_ops.py` (ready, metrics, log redaction) | alerting rules in Prometheus not configured (alerts live in the application) |
| RC-13 | AI traceability | IMPLEMENTED_AND_VALIDATED | model registry (checkpoint SHA-256, dataset hash, commit, metrics per split), activation/rollback audited; every observation/event carries model and calibration versions | model registry 6/6 (`evidence/perception/model_registry/activation_rollback.json`); C (observations with model version) | — |
| RC-14 | Reproducible deployment | IMPLEMENTED_NOT_FULLY_VALIDATED | `infrastructure/atlas.sh` (setup, init, infra-up, migrate, build, start, perception, web, test, e2e, backup/restore), Compose with pinned images | every run of this validation used it on the validation host | not exercised on a second, clean machine |

## AMR requirements

| ID | Requirement | Status | Implementation | Evidence (executed) | Not covered |
|---|---|---|---|---|---|
| AMR-01 | Map, stations, prohibited zones and graph | IMPLEMENTED_AND_VALIDATED | compiled campus scene, campus graph, keep-out zones, zones for occupancy | A, C, D: no prohibited-zone crossing, routes on declared lanes | — |
| AMR-02 | Mission creation and robot assignment | IMPLEMENTED_AND_VALIDATED | graph missions per robot, refusals with reasons, reservations | A (3 simultaneous missions, correct ownership), E, E2E 9–10 | — |
| AMR-03 | Person and obstacle detection and tracking | IMPLEMENTED_AND_VALIDATED (simulation) | YOLO26n B2 + ByteTrack per source | B (167 person observations, all matched to a simulated worker, median 0.15 m), C (pallets, 198 observations, mean error 0.12 m) | real-world detection BLOCKED (no real data) |
| AMR-04 | Camera observations converted into map occupancy | IMPLEMENTED_AND_VALIDATED (simulation) | zones with hysteresis (OCCUPIED / TEMPORARILY_BLOCKED / BLOCKED / STALE), coverage, fusion; Phase 15 camera re-aim (CAM-04..07) | blockage-event recall **0.92** (strict 0.91, precision 1.0, 0 false alerts) on the original 24 events, previously 0.79; **1.00** on an independent set (precision 0.92, 2 false operational alerts) (`PHASE_15` §10); live chain detection → BLOCKED → visual restriction (Phase 15 browser test K) | 108 rack-aisle corridor zones without effective fixed-camera coverage; missed `s008_e0` (beyond 35 m), `s010_e0` (occluded) |
| AMR-05 | Route replanning when zones become unavailable | IMPLEMENTED_AND_VALIDATED | visual restrictions → lane closures → bounded replans (≤ 3), explicit `blocked` without route; occlusion never releases a blockage (F12.14) | C (restriction → Nav2 goal 0.11 s), D (explicit `blocked`); abc_corridor C 0.087 s; abc_aisle C (physical blockage) 0.06 / 0.34 / 0.42 s over 3 runs, one replan each | end-to-end from first observation ≈ 4.5–7 s because of the deliberate confirmation dwell (reported per stage) |
| AMR-06 | Robot position, mission, battery and state | IMPLEMENTED_AND_VALIDATED | world state per robot, simulated battery (labelled simulated), mission state and metrics | A; E2E 8 | battery is a model, not a real battery |
| AMR-07 | Distance, duration and waiting comparison | IMPLEMENTED_AND_VALIDATED | per-mission metrics (distance, duration, waits by reason, replans, energy); A/B/C scenario comparison; Indicadores view | E2E 24; E (explicit 348 s station wait); abc_aisle A/B/C: 101.6 / 131.2 / 104.7 m, 183.5 / 247.4 / 205.8–245.3 s (`MVP_FINAL_VALIDATION.md` §5) | C's time gain over B not established (single A/B runs, C's time varies with worker traffic); the distance gain is consistent |
| AMR-08 | Blockage, robot stoppage and communication failure simulation | IMPLEMENTED_AND_VALIDATED | obstacles, engine pause, camera/perception faults, link delay/loss, storage stop | D, G, H; F (7/8, see RC/F note); engine_pause FAILED first (guard latched a declared pause), fixed (F12.16) and PASSED; perception_failure, abc B/C | F's STALE expectation not met by design (a confirmed blockage stays BLOCKED until expiry) |

## Totals (2026-12-07)

| Status | Requirements |
|---|---|
| IMPLEMENTED_AND_VALIDATED | 18 (all on the simulated campus; AMR-03 and AMR-04 explicitly simulation-only) |
| IMPLEMENTED_NOT_FULLY_VALIDATED | 4: RC-02, RC-03, RC-05, RC-14 |
| FAILED_ACCEPTANCE_CRITERION | 0 (AMR-04 recall 0.79 → 0.92 / 1.00 after the Phase 15 camera re-aim) |
| PARTIALLY_IMPLEMENTED | 0 |
| BLOCKED_EXTERNAL_DEPENDENCY | 0 whole requirements. Blocked parts: physical cameras and robots, real-image dataset and Experiment C, calibration on real targets |
