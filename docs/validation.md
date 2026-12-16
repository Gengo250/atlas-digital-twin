# Validation

This document states what has been verified about the ATLAS digital twin, how, and with what result. It is the
current state of the evidence, not a log of how it was gathered. It covers the automated test suites, the browser
end-to-end test, the acceptance scenarios A–J, the quantitative criteria, the stability and performance
measurements, the security checks, the MVP requirements matrix and the known gaps.

"Validated" means one thing here: an executed test or acceptance run that passed, on the **simulated** campus (the
lite engine and the rendered cameras), on one workstation. No physical robot, camera, stream or real image was
available. Nothing below claims a result on real hardware, and the matrix keeps the two apart.

Validation host for every measurement: Ubuntu 24.04, ROS 2 Jazzy, 8 logical CPUs, 15 GiB RAM, NVIDIA GTX 1650
4 GiB. The same desktop session also ran a browser and the GNOME shell, so the figures are for a shared machine.

```mermaid
flowchart LR
  U["Unit and integration suites<br/>atlas.sh test"] --> E["Browser E2E<br/>atlas.sh e2e (30 steps)"]
  E --> A["Acceptance scenarios A–J<br/>(live stack)"]
  A --> S["Isolated scenarios<br/>(own ROS domain, Gateway, perception)"]
  A --> P["Performance profile<br/>(CPU, GPU, FPS, RTF, latency)"]
  S --> M["Requirements matrix"]
  P --> M
  A --> M
```

## How to run the tests

All suites run through the task runner, which isolates the test ROS domain (`ATLAS_TEST_ROS_DOMAIN_ID`, default
89) so that test nodes never appear in the live graph. That isolation exists because a lingering test `/cmd_vel`
publisher on the live domain once failed a Gateway runtime test.

```bash
infrastructure/atlas.sh test   # every unit/integration suite (needs a build: atlas.sh build)
infrastructure/atlas.sh e2e    # 30-step browser E2E on the running stack (atlas.sh start, perception, web)
```

Last full run of `atlas.sh test`: 2026-12-15, all passed.

| Suite | What it covers | Result |
|---|---|---|
| `amr_lite_sim` | engine, kinematics, sensors, battery, nav watchdog, worker and forklift yielding | 59 passed |
| `atlas_scene` | compiled scene, zones, visibility | 12 passed |
| `amr_route_planner` | graph model, campus router, costs and restrictions | 34 passed |
| `amr_navigation` | command guard (pause, clock loss, executor), mapping, environment | 38 passed |
| `digital_twin_recorder` | recorder, Mosaico storage worker | 20 passed, 3 skipped (need a Mosaico server) |
| `digital_twin_gateway` | world, traffic coordinator, routing, ops (auth, RBAC, alerts, history, replay, scenarios, occupancy), OpenAPI/schema drift | 128 passed |
| `vision` | projection, tracking, sources, calibration, camera management, real-data tooling | 66 passed |
| `web/digital-twin` | `tsc --noEmit` + vitest | tsc clean, 23 passed |
| **Total** | | **380 passed, 0 failed, 3 skipped** |

The web count is lower than in earlier runs because the legacy diagnostics page and its tests were removed; the
vision count grew with the camera-management tests.

Contract drift is caught by tests, not by review: `test_committed_openapi_matches_routes` and
`test_committed_schemas_match_models` fail when the committed OpenAPI document or JSON Schemas in
[`shared/schemas/`](../shared/schemas/) no longer match the Gateway's routes and models. See
[reference/protocol.md](reference/protocol.md).

## Browser end-to-end

[`web/digital-twin/test/ops_e2e.browser.ts`](../web/digital-twin/test/ops_e2e.browser.ts) (Playwright) drives the
operations console on the live stack in 30 steps: login and roles, missions, cameras, blockage → restriction,
manual restriction, alerts, history and export, replay, scenario catalogue, indicators, administration, audit and
models. It writes a screenshot per step and a JSON report to the directory given to `atlas.sh e2e`.

Result: **30/30**, twice (the second time after a restart of the live stack), with no page errors. The first run
found four console defects, all fixed before the passing runs: mission destinations read from reservations instead
of the station catalogue, 409 rejections shown as a generic "conflict" instead of the Gateway's reason, panels
rebuilt on every world frame (which closed open dropdowns), and restrictions outside the evaluation mode shown as
active.

The camera console and onboard vision have their own browser tests (11 cameras registered, video and real
detections per fixed camera, onboard overlay per AMR, camera switching, inference on/off, grid view, settings
surviving a full restart, coverage overlay, three missions with inference active). They passed; the camera-failure
test of that set was not run. See [subsystems/perception.md](subsystems/perception.md).

## Acceptance scenarios A–J

Each scenario is a script that drives the live stack through the public API and evaluates a fixed list of checks
written before the run. A failed attempt was kept next to the passing one with its cause; the defects found that way
were fixed in the product, not by relaxing a check (one check of D was reworded after the run, without changing any
value).

| | Scenario | What it checks | Result | Key measurements |
|---|---|---|---|---|
| A | Normal operation | 3 simultaneous graph missions: no contact, no keep-out crossing, arrival, distinct onboard images, history persisted | **PASSED 8/8** (three times, last on the final code) | final error 0.10–0.20 m; final status persisted 0.02–0.10 s after the end |
| B | Person crossing | people detected, matched to simulated workers, temporary occupancy released | **PASSED 6/6** | 167 person observations, all matched (median 0.15 m); 13 temporary episodes, all released |
| C | Persistent obstacle | detection, zone BLOCKED, visual restriction, replan, alert with evidence, release after removal | **PASSED 9/9** | 2 pallets, 198 observations, mean error 0.12 m; replan 73.0 → 61.7 m; annotated frame stored (SHA-256 verified); restriction → new goal 0.11 s |
| D | No alternative route | mission `blocked` with a reason, robot stopped, alert, new mission refused, recovery | **PASSED 6/6** | `blocked` 0.55 s after the dead-end spur closed |
| E | Fleet contention (same station) | one owner at a time, explicit wait, release | **PASSED 6/6** | second robot waited 348 s on `pick_north_e1`, then completed |
| F | Camera and perception-service failure | alerts, no improper release during an outage, release only after a new observation | **7/8 — one check FAILED** | camera alert 1.1 s, resolved 1.8 s after restore; inference alert 19 s after the stop. The zone did not turn STALE during the outage (see below) |
| G | Communication failure | stale at delay, offline at loss, stale command refused, recovery | **PASSED 8/8** | stale at 3 s delay (threshold 2 s), offline at total loss (threshold 10 s) |
| H | Storage failure (PostgreSQL, object store) | explicit unavailability, navigation continues, bounded buffer drains, no duplicates | **PASSED 10/10** | `/ready` and the history API report the outage; mission persisted after recovery |
| I | Historical replay | replayed path and events match the record, replay is read-only | **PASSED 9/9** | path 212.11 m vs 212.135 m recorded; final position 0.18 m from the station; POST → 405 |
| J | Scenario isolation | a scenario run leaves the live session untouched | **PASSED 6/6** | no scenario restriction or alert in live; live missions progressed |

Model registry (activation → rollback → re-activation through the API, audit without secrets): **PASSED 6/6**.

**The F deviation.** The check expected the zone to become STALE while its only camera was down. The occupancy
manager deliberately holds a *confirmed* blockage as BLOCKED without coverage until `restriction_expiry_s` (120 s);
only non-blocking states turn STALE at once, and the zone's `age_s` shows how old the evidence is. The result is
reported as a failed check, not redefined. Whether a blockage without coverage should read STALE (restriction kept)
is an open product decision.

**What C's replan proves.** C's blockade lies in the open hall (`spine_west`), where the floor beside the lane stays
physically passable. Its replan applies the fleet's lane rule; it is not a physically forced detour. A physical
blockage is exercised by the `abc_aisle_blockage` scenario below.

### Replanning chain in C (wall clock)

| Stage | Seconds |
|---|---|
| capture → published detection (perception, p50) | ≈ 0.25 |
| first observation → object confirmed (tracking, fusion) | 3.45 |
| confirmed → zone BLOCKED → restriction (dwell, `blockage_confirm_s` = 4 s) | 3.35 |
| restriction → replan decision | 0.026 |
| route computation (A*) | 0.0007 |
| decision → Nav2 goal accepted | 0.085 |
| **restriction → new goal** | **0.11** |

From first observation to the new goal takes ≈ 6.9 s. The two confirmation stages are deliberate hysteresis against
false blockages, so they are reported, not hidden; the graph search time alone is not presented as the replanning
latency.

## Isolated scenarios and the A/B/C comparison

Scenarios are data ([`ops/scenario_defs.py`](../src/digital_twin_gateway/digital_twin_gateway/ops/scenario_defs.py))
and each run launches its own lite stack: ROS domain 57, Gateway port 8010, perception port 8110, seed 7. Mechanism
and isolation rules: [subsystems/operations.md](subsystems/operations.md).

| Scenario | Result | Key values (simulation time; trace distance) |
|---|---|---|
| `abc_corridor_blockage` A / B / C (open hall) | PASSED ×3 | A 128.0 s / 72.3 m · B 128.7 s / 72.5 m · C 126.6 s / 67.7 m, 1 replan, restriction → goal 0.087 s |
| `abc_aisle_blockage` A / B / C (rack aisle, cam_02) | PASSED ×3 | see below |
| `three_amr_operations` | PASSED 4/4 | 3/3 succeeded (163 / 125 / 155 s), no contact, minimum gap 6.3 m, RTF 0.61 (host shared with the live stack) |
| `engine_pause` | FAILED, fixed, then PASSED 3/3 | mission succeeded after the pause; the command guard held zero without latching |
| `perception_failure` | PASSED 3/3 | camera alert raised and resolved; zones STALE after the service stop |
| `manual_restriction_reroute` | PASSED | (acceptance J) |

In the rack aisle the pallet is a physical blockage (free gaps 0.54 m against a 0.78 m robot):

| Variant | Mission time | Distance | Operational picture |
|---|---|---|---|
| A normal | 183.5 s | 101.6 m | — |
| B blocked, routing not told | 247.4 s | 131.2 m | Nav2 detoured by itself through another aisle: no restriction, no alert; the operator never knows |
| C blocked, seen by cam_02 | 205.8 / 218.1 / 245.3 s (3 runs) | 108.6 / 105.4 / 104.7 m | zone BLOCKED → visual restriction → replan via the aisle's other end; alerts raised; restriction → goal 0.06–0.42 s |

Findings, stated without tuning anything after the fact:

- C's distance gain over B is consistent: −17 to −20 %, close to A.
- C's time gain is **not** established. A and B are single runs, and C's time varies with Nav2 recoveries caused by
  simulated workers at the replanned route's entry (30–60 s in two of three runs). More seeds would be needed.
- In the open hall, B equals A: Nav2 drives around the pallets. There, C's lane closure is a fleet rule, not a
  physical necessity.

The scenario batch itself found eight defects, each fixed before the run reported as valid: a B variant that passed
without ever placing its obstacle (B and C now require `obstacles_placed`); scenario perception refused by the
scenario Gateway's origin check; an open-hall blockade that was physically passable; a pallet hidden by a worker
released as "observed absent" (a safety defect, fixed by the occlusion guard); a false camera alert at every
perception start; a declared engine pause that latched the command guard; alerts leaking between scenario runs and
into live operation; and held objects duplicated after an occlusion.

## Quantitative criteria

| Criterion | Target | Measured | Clock | Verdict |
|---|---|---|---|---|
| Prohibited-zone crossings | none | none in A, C, D (trajectories checked against keep-out polygons) | sim | met |
| Unsafe contact introduced by perception | none | 0 contacts in A, B, C, F | sim | met |
| Alternative route when one exists | generated | C: via `spine_east`, ≥ 5.9 m from the blockage | — | met |
| Explicit blocking when none exists | explicit | D: `blocked` + reason + alert | — | met |
| Blockage events detected | ≥ 90 % | 0.92 (strict 0.91), precision 1.0, 0 false alerts on the original 24 events; 1.00, precision 0.92, 2 false alerts on an independent set. Before the camera re-aim: 0.79 | sim | met |
| Replanning (restriction → new Nav2 goal) | ≤ 2 s | 0.11 s (C); 0.087 s (open hall); 0.06–0.42 s (rack aisle, 3 runs) | wall | met |
| Observation → frontend | p95 ≤ 2 s | 0.11 s (one camera), 0.15 s (idle fleet, 4 sources), 0.40–0.49 s (3 moving AMRs) | wall | met |
| One 720p camera at 5 processed FPS | 5 FPS | 4.99 FPS, capture → published p95 120 ms | wall | met |
| Three-AMR workload | evaluate | fixed camera 5.02 FPS, onboard 2.99–3.01 FPS, RTF 0.78, host CPU 90 % | wall | fixed camera at 5 FPS met; RTF < 1 |

The observation → frontend interval runs from the capture wall time of the newest fused observation
(`observed_wall` in the world state) to WebSocket receipt in a console client on the same host. Browser drawing (one
animation frame) is not included. World-state transport alone has p95 0.05 s.

**Dataset and model.** The detector is YOLO26n fine-tuned on synthetic renders of the twin (fixed + onboard views,
model "B2"), compared against the COCO model and an onboard-only fine-tune; a real-data experiment is blocked
for lack of real images. Datasets, selection and test metrics: [subsystems/perception.md](subsystems/perception.md).

## Multi-AMR stability

The issues that three robots, workers and forklifts exposed, and the mechanism that handles each one now
(details in [subsystems/fleet-traffic.md](subsystems/fleet-traffic.md)):

| Issue | Current mechanism | Verified by |
|---|---|---|
| Nav2 lifecycle managers occasionally hang at start-up with three stacks | nav watchdog re-drives configure/activate and publishes `/nav_watchdog/status`; missions are refused while a robot's stack is not active; `/api/v1/ready` reports `fleet_ready` | every acceptance run since; regression test |
| Two robots merging from a wide corridor into a perpendicular aisle (contact, then mutual block) | junctions of wide perpendicular corridors are capacity-1 zones claimed like narrow corridors | A (first attempt failed, then passed); regression test |
| Hold cycles at the spine junctions (two or three robots each holding what the next needs) | holds follow their current blocker; the oldest mission of any cycle goes | start-order F and the three-mission browser test; regression tests |
| Parked robots in capacity-1 or dead-end corridors | station/corridor reservations and the fleet costmap layer; no route → `blocked` with the closing restrictions named | D, E |
| Workers near robot footprints | person yield; a robot entering a narrow aisle claims it wall to wall, so the person leaves the aisle | B; regression test for a robot–rack contact found in a follow-up A run |
| Forklift coordination | hysteresis, keep-clear intervals, AMR right of way | A, E |
| Perception silent after a runtime restart | trackers reset with the engine session | regression test; C |
| Mission history written ~40–60 s late under load | bulk flushes; mission progress written at most every 2 s | A (`final_status_persisted_after_s`) |

## Performance

Measured with a read-only profiler sampling every 2 s: CPU and RSS per process (including the render worker's
Chrome), GPU utilisation, per-source FPS and latency, Gateway write batches, WebSocket drops and the engine's
real-time factor (RTF).

| Workload | Processed FPS | capture → published p95 | sync p95 | RTF | Host CPU | GPU |
|---|---|---|---|---|---|---|
| Reference: one 720p fixed camera (cam_06, inference at 960 px), 3 AMRs idle, 3 Nav2, 16 workers, 3 forklifts | **4.99** | 120 ms | 0.11 s | 1.00 | 72 % | 6 % |
| Idle fleet, 4 sources (cam_06 + 3 onboard) | onboard 2.97, cam_06 4.58 | 225–255 ms | 0.15 s | 1.00 | 90 % | 17 % |
| Three moving AMRs, 4 sources, before the optimisations | onboard 2.89, cam_06 3.89 | 235–275 ms | 0.49 s | 0.76 | 91 % | 13 % |
| Three moving AMRs, 4 sources, final code | onboard 2.99–3.01, cam_06 **5.02** | 178 ms | 0.40 s | 0.78 | 90 % | 17 % |

Three bottlenecks were found by measurement and fixed, one change at a time:

| Bottleneck | Fix | Effect |
|---|---|---|
| PyTorch's OpenMP runtime busy-waiting on every core (GPU at 10 %, capture waits of ~290 ms) | `atlas.sh perception` and the scenario runner export `OMP_NUM_THREADS=2` (`ATLAS_PERCEPTION_OMP_THREADS`); `torch.set_num_threads` alone did not help | perception 3.45 → 2.05 cores, RTF 0.80 → 1.00 on the idle fleet |
| Three command guards on the Python executor, each receiving ~300 messages/s | guards run on rclpy's EventsExecutor (`ATLAS_GUARD_EXECUTOR=single` restores the old one) | 0.93 → 0.30 core |
| Fixed-camera frame loop: observation POST awaited in the loop, render queue shared with onboard cameras, pacing that lost a slot on every overrun | POST off the loop; fixed cameras served first by the render worker; fixed-cadence pacing | cam_06 3.89 → 5.02 FPS |

Where the CPU goes with three robots moving (final code): perception service 1.5 cores, lite engine 0.9, Gateway
0.8, Nav2 planners 0.8, render worker 0.6, command guards 0.3. The host stays at ~90 %. The engine keeps its fixed
step and slows the simulation clock instead (RTF ~0.8), so navigation stays consistent and only runs slower.
Perception runs at nice 10, below navigation.

The write path keeps up: batches of 0.04 s mean, queue ≈ 0, no write lost.

## Security checks

| Check | How verified |
|---|---|
| Passwords hashed with argon2id; sessions in HttpOnly cookies; lockout after repeated failures | `test_ops.py`; E2E login steps |
| RBAC (VIEWER / OPERATOR / ADMIN, service token) on every REST route and WebSocket | E2E role steps; `test_ops.py` |
| Audit trail stores no passwords or tokens | E2E audit step; test |
| Secrets redacted from every server log line (WebSocket `?token=` query values included) | `RedactSecrets` filter in [`ops/logging_setup.py`](../src/digital_twin_gateway/digital_twin_gateway/ops/logging_setup.py); test |
| Internal object-store URLs never returned in error details (logged instead) | code review (no dedicated test) |
| Every service and published container port binds to loopback | [`compose.yaml`](../infrastructure/operations/compose.yaml); deployment guide |
| Fault injection refused outside development or scenario runs | test |
| Scenario isolation covers alerts as well as restrictions | `test_scenario_alerts_are_isolated_from_live_and_from_other_runs`; checked after a live restart |
| No production credentials in the repository | repository review |

Before the log redaction existed, the development service token appeared in the Gateway's local access log. The log
was cleaned; rotating the development token is still advisable. TLS termination is not provided (it belongs to a
reverse proxy; see [guides/deployment.md](guides/deployment.md)).

## MVP requirements matrix

A requirement is `IMPLEMENTED_AND_VALIDATED` only when its acceptance test was executed and passed. Everything ran
on the simulated campus; physical validation is never counted.

### Common requirements

| ID | Requirement | Status | Implementation | Evidence (executed) | Not covered |
|---|---|---|---|---|---|
| RC-01 | Authentication and access profiles | IMPLEMENTED_AND_VALIDATED | argon2id, server-side sessions in HttpOnly cookies, lockout, RBAC, service token, Origin check (`ops/auth.py`) | E2E login/role/audit steps; `test_ops.py` | TLS termination (reverse proxy) not provided |
| RC-02 | Entity and source management | IMPLEMENTED_NOT_FULLY_VALIDATED | versioned entity/source/calibration configuration (`ops/configstore.py`); per-camera settings persisted and audited; sources enable/disable/fail/restore | `test_ops.py`; camera browser tests (inference toggle persisted; settings survive a full restart) | physical sources never configured |
| RC-03 | Video ingestion | IMPLEMENTED_NOT_FULLY_VALIDATED | 11 rendered cameras always registered (8 fixed, 3 onboard); raw video independent of inference; OpenCV USB / file / RTSP sources with reconnection | rendered sources live (camera browser tests, six start orders); file source and injected disconnection in `test_perception_pieces.py` | no physical camera or stream |
| RC-04 | Telemetry ingestion | IMPLEMENTED_AND_VALIDATED | ROS world state from the lite engine and Nav2, freshness per source, commands refused on stale telemetry | A, G, H | — |
| RC-05 | Computer vision pipeline | IMPLEMENTED_NOT_FULLY_VALIDATED | YOLO26n (GPU), ByteTrack, ground projection with σ, coverage, occupancy fusion | B, C (real inference on rendered frames); model comparison; 720p at 4.99 FPS; three-AMR workload 5.02 / 2.99–3.01 FPS | synthetic data only (real-data experiment blocked) |
| RC-06 | Digital-twin state updates | IMPLEMENTED_AND_VALIDATED | world state v1 over WebSocket (entities, missions, occupancy, restrictions, alerts, storage) | observation → client p95 0.11–0.49 s; A; E2E | browser drawing time not included |
| RC-07 | Historical data and replay | IMPLEMENTED_AND_VALIDATED | history API (filters, pagination, CSV/JSON), read-only replay from stored snapshots | I; E2E history/replay steps | — |
| RC-08 | Isolated scenario simulation | IMPLEMENTED_AND_VALIDATED | isolated stack per run, failure injection, A/B/C variants, alerts and restrictions scoped to the run | J; scenario batch (all passed after fixing 8 defects) | A/B variants are single runs; variance across seeds not characterised |
| RC-09 | Alerts and acknowledgement | IMPLEMENTED_AND_VALIDATED | OPEN → ACKNOWLEDGED → RESOLVED, deduplication, rate limit, evidence frames | C, D, F, H; E2E alert steps | — |
| RC-10 | Documented API | IMPLEMENTED_AND_VALIDATED | OpenAPI 3 from the routes (`shared/schemas/gateway.openapi.json`, `/docs`), JSON Schemas, [reference/protocol.md](reference/protocol.md) | schema/OpenAPI drift tests | — |
| RC-11 | Persistence and media storage | IMPLEMENTED_AND_VALIDATED | PostgreSQL 16 (SQLAlchemy 2 + Alembic), bounded async writer with retry buffer and gap events; S3-compatible media with SHA-256 | H; C (media); A (status persisted within 0.1 s) | Mosaico (raw ROS recordings) not part of H |
| RC-12 | Observability | IMPLEMENTED_AND_VALIDATED | Prometheus metrics (Gateway, perception), Grafana dashboard (27 panels), JSON logs with redaction, `/health`, `/ready` | targets up, queries, provisioned dashboard; `test_ops.py` | no Prometheus alerting rules (alerts live in the application) |
| RC-13 | AI traceability | IMPLEMENTED_AND_VALIDATED | model registry (checkpoint SHA-256, dataset hash, commit, metrics per split), audited activation/rollback; observations carry model and calibration versions | model registry 6/6; C | — |
| RC-14 | Reproducible deployment | IMPLEMENTED_NOT_FULLY_VALIDATED | `infrastructure/atlas.sh` (setup … backup/restore), Compose with pinned images; bootstraps a fresh clone | every validation run used it on the validation host | not exercised on a second, clean machine |

### AMR requirements

| ID | Requirement | Status | Implementation | Evidence (executed) | Not covered |
|---|---|---|---|---|---|
| AMR-01 | Map, stations, prohibited zones and graph | IMPLEMENTED_AND_VALIDATED | compiled campus scene, campus graph, keep-out zones, occupancy zones | A, C, D: no prohibited-zone crossing, routes on declared lanes | — |
| AMR-02 | Mission creation and robot assignment | IMPLEMENTED_AND_VALIDATED | graph missions per robot, refusals with reasons, reservations | A, E; E2E mission steps | — |
| AMR-03 | Person and obstacle detection and tracking | IMPLEMENTED_AND_VALIDATED (simulation) | YOLO26n (B2) + ByteTrack per source | B (167 person observations, median 0.15 m), C (198 pallet observations, mean error 0.12 m) | real-world detection blocked (no real data) |
| AMR-04 | Camera observations converted into map occupancy | IMPLEMENTED_AND_VALIDATED (simulation) | zones with hysteresis (OCCUPIED / TEMPORARILY_BLOCKED / BLOCKED / STALE), coverage, fusion, re-aimed fixed cameras | blockage-event recall 0.92 (original set), 1.00 (independent set); live chain detection → BLOCKED → visual restriction | 108 of 148 corridor zones (rack aisles) without effective fixed-camera coverage |
| AMR-05 | Route replanning when zones become unavailable | IMPLEMENTED_AND_VALIDATED | visual restrictions → lane closures → bounded replans (≤ 3); explicit `blocked` without route; occlusion never releases a blockage | C (0.11 s), D; open hall 0.087 s; rack aisle 0.06–0.42 s | first observation → new goal ≈ 4.5–7 s because of the deliberate confirmation dwell |
| AMR-06 | Robot position, mission, battery and state | IMPLEMENTED_AND_VALIDATED | world state per robot, simulated battery (labelled simulated), mission state and metrics | A; E2E | the battery is a model, not a real battery |
| AMR-07 | Distance, duration and waiting comparison | IMPLEMENTED_AND_VALIDATED | per-mission metrics (distance, duration, waits by reason, replans, energy); A/B/C comparison; Indicadores view | E2E indicators step; E (348 s explicit wait); rack-aisle A/B/C | C's time gain over B not established; the distance gain is consistent |
| AMR-08 | Blockage, stoppage and communication-failure simulation | IMPLEMENTED_AND_VALIDATED | obstacles, engine pause, camera/perception faults, link delay/loss, storage stop | D, G, H; F (7/8); `engine_pause` (after its fix), `perception_failure`, A/B/C | F's STALE expectation not met by design |

### Totals

| Status | Requirements |
|---|---|
| IMPLEMENTED_AND_VALIDATED | 18 (all on the simulated campus; AMR-03 and AMR-04 explicitly simulation-only) |
| IMPLEMENTED_NOT_FULLY_VALIDATED | 4: RC-02, RC-03, RC-05, RC-14 |
| FAILED_ACCEPTANCE_CRITERION | 0 (AMR-04 recall rose from 0.79 to 0.92 / 1.00 after the camera re-aim) |
| PARTIALLY_IMPLEMENTED | 0 |
| BLOCKED_EXTERNAL_DEPENDENCY | 0 whole requirements; blocked parts: physical cameras and robots, real-image dataset and its experiment, calibration on real targets |

## Not validated / known gaps

| Gap | Detail |
|---|---|
| Physical hardware | No physical robot, camera, stream or calibration target. The real-data tooling (capture, import, dataset build, checkerboard calibration) is tested on generated data only. |
| Fixed-camera coverage | Rack aisles (108 of 148 corridor zones) have no effective fixed-camera coverage; cam_02 covers 39 effective cells. Missed events: one object beyond the 35 m validated projection range, one occluded. Zones seen from 30 % coverage can report FREE over a blind spot; such zones are flagged `partial_coverage`. Visual FREE never authorises motion. |
| Scenario F | A confirmed blockage stays BLOCKED (not STALE) without coverage until expiry; a product decision is pending. |
| A/B/C time difference | One run each for A and B; C's duration varies with simulated-worker traffic. |
| Real-time factor | 0.78 under three moving robots with perception: the simulation runs slower than real time. |
| Narrow-aisle margin | The aisle-yield fix is validated by its regression test; the final A run did not reproduce the encounter. Nav2 (RPP, 0.8 m inflation) leaves little margin passing a person close to a rack; physical robots need their own safety field. |
| Fleet holds | Held robots outside a hold cycle wait without a time limit (a waiting alert is raised after 90 s). |
| Camera workloads | Per-profile camera workloads were not measured; no claim is made that all eleven cameras sustain any rate. The camera-failure browser test was not run. The headless page renders at 1–2 FPS. |
| Browser E2E on the final code | The 30-step E2E last passed before the camera-management, coverage-display and UI palette changes; it has not been re-run since. One console line (zones with partial coverage) has no E2E step. |
| Deployment | Not exercised on a second, clean machine. |
| Storage | A Mosaico outage is not part of acceptance H. |
| Acceptance tooling | The A–J scripts, the scenario batch script and the runtime profiler live in the git-ignored `evidence/` tree on the validation host; they are not versioned. The scenario definitions, `run_fleet_missions.py`, the blockage-event evaluator and the start-order checker are in the repository. |

*Replaces: MVP_FINAL_VALIDATION.md, MVP_REQUIREMENTS_MATRIX.md, PHASE_13_STABILITY_VALIDATION.md, MVP_PROGRESS.md
(findings summarised; the full working log stays in git history).*
