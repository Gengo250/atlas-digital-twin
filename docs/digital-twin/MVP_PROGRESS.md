# MVP completion (phases 9–14): working log

Working log of the implementation started 2026-12-06 from `93174b8` on `feature/phase6-lite-runtime`.
The requirements matrix (`MVP_REQUIREMENTS_MATRIX.md`) holds the status per requirement; this file records
decisions, findings and what remains, in order.

## Baseline (2026-12-06, 93174b8)

All existing suites pass: gateway 81, amr_lite_sim 53, amr_route_planner 34, atlas_scene 12, amr_navigation 35,
recorder 20 (+3 skipped, need Mosaico), vision 7, web vitest 30. Evidence: `evidence/baseline/`.

## Decisions

- D9.1 Fixed cameras: the scene already declares 8 industrial cameras (`cameras`); the render worker now renders
  them (`captureFixed`, same InstancedRenderer). Reference fixed source: `cam_06` (Hall central), which monitors
  `spine_west`/`spine_east` (the central north–south corridors).
- D9.2 Zones: corridors from the scene, split into ≤ 12 m segments (`<corridor>#NN`), plus station discs (r 1.5 m):
  `atlas_scene/zones.py`. Visibility: 2.5D height map + overhead bands from the scene's physical primitives
  (`atlas_scene/visibility.py`).
- D9.3 Calibration: simulated cameras derive intrinsics/extrinsics from the renderer configuration; verified
  against the projection reported in each frame header (max difference 7e-12 px over 16 frames).
- D9.4 Tracking: Ultralytics 8.4.212 `BYTETracker` (needs `lap`), wrapped with a lifecycle and per-source ids.
- F9.1 Finding: the Phase 7 model (onboard views only) does not transfer to fixed views: pallet/box recall ≈ 0,
  person 0.67 (evidence/perception/fixed_probe). → fixed-camera synthetic data + fine-tuning (Experiment B2).
- D10.1 Operational data: PostgreSQL 16 (`atlas-operations` Compose project, loopback port 5433) through SQLAlchemy 2 +
  Alembic, separate from Mosaico (which keeps the raw ROS recordings). Media in S3-compatible storage (port 9000).
- D11.1 Authentication: argon2id hashes, opaque session tokens in HttpOnly SameSite=Lax cookies (server-side
  sessions, revocable), RBAC ADMIN/OPERATOR/VIEWER, a bearer service token for automation (`TWIN_SERVICE_TOKEN` in
  `.env`). Audit records never contain passwords or tokens.
- D11.2 Battery: simulated in the lite engine (`amr_lite_sim/battery.py`), integrated on simulation time:
  P = 35 W + 175 W·|v| + 40 W·|ω|, 1 kWh pack, 500 W charger with taper above 80 %, docked within 0.8 m for 2 s.
  Shown as simulated everywhere; never a real battery reading.
- D13.1 Nav2 readiness: `amr_lite_sim/nav_watchdog.py` checks every lifecycle node of each robot (localization and
  navigation managers), re-drives configure/activate when a manager hangs after the grace period, and publishes
  `/nav_watchdog/status`; the Gateway's `/ready` and navigation availability use it (`navigation_stack`).

## Findings and fixes (2026-12-06)

- F9.2 Live visual replanning with `fixed:cam_06` (evidence/phase9/live_visual_replan_2026-12-06.json): pallets
  estimated ≈ 0.1 m from their true position (σ 0.22 m); zone OCCUPIED < 5 s, BLOCKED ≈ 9 s; restriction → new Nav2
  goal 0.33 s (wall clock). With CPU inference next to training, perception ran at 1.2–1.5 FPS (not representative).
- F13.1 amr_01's localization lifecycle manager occasionally hangs at start-up (Nav2 rejects goals while `/ready`
  said online). Fixed by the nav watchdog (above); `/ready` reports `navigation_stack` per robot.
- F14.1 E2E (30 steps, evidence/e2e): found and fixed (a) mission destinations read from the world state's
  reservations instead of the scene's station catalogue, (b) 409 command rejections displayed as a generic
  "conflict" instead of the Gateway's reason, (c) interactive panels rebuilt on every world frame (closed the open
  mode dropdown; clicks landed on detached buttons), (d) restrictions outside the evaluation mode shown as active.
- F12.1 Scenario runs failed on PostgreSQL: `simulation_runs` was inserted before its `simulation_scenarios` row
  (no ORM relationship orders them). Fixed (flush), regression test added; SQLite test databases now enforce
  foreign keys like PostgreSQL.
- F12.2 The scenario runner declared readiness when the Nav2 interlock was online but the Nav2 lifecycle stack was
  still configuring: the first mission was rejected ("Nav2 rejected the goal") and `mission_ended` counted the
  rejection as an ended mission. Readiness now also requires `navigation_stack == active`; `mission_ended` no
  longer accepts refused missions.
- F12.3 `/api/v1/graph/connections` returned empty paths for the campus router's lanes (tuples
  `(a, b, width, corridor)`, not dicts): fixed (`_lane_path`, `_lane_meta`), tests on the real graph.
- F10.1 Mission history rows were lost under load (acceptance H): the first status row of a new mission was queued
  before the mission row and the batch failed on the foreign key (recorded as a storage gap). Fixed: the mission row
  is upserted first and each write job is flushed in queue order; regression test.
- F10.2 Media download errors returned the internal object-store URL in the 503 detail: sanitized (logged instead).
- F12.4 Link fault injection (acceptance G): delay/loss of the world and perception channels in the Gateway
  (`world/link_faults.py`, `/api/v1/faults/link`, ADMIN/service, development or scenario only); a mission is refused
  on stale telemetry.

## Findings and fixes (2026-12-07)

- F13.2 Model registry: `register-model` failed on PostgreSQL (evaluation rows inserted before the model row; split
  names longer than the 16-character column). Fixed (flush + explicit check), regression test. B1 (2026-11-14_001,
  registry version label `a-2026-11-14`) and B2 (2026-12-06_001) registered with validation/test/event metrics; activation, rollback and re-activation through
  the API verified (evidence/perception/model_registry). B2 is the configured model (`configs/inference.yaml`).
- F13.3 Blockage-event evaluation (24 annotated events, 12 sequences, cam_06/cam_07, GPU): B2 recall 0.79
  (strict 0.77), precision 1.0, 0 false operational alerts; B1 recall 0.17. The ≥ 90 % target is NOT met. The 5 misses
  are objects outside every camera's view (4 near-field blind spots in zones that count as monitored through ≥ 30 %
  coverage, 1 beyond the 35 m range). Limitation: zone-level coverage can report a zone observed free while an
  unseen obstacle is in it; visual FREE never authorizes motion (Nav2 sensors and the safety logic stay in charge).
- F12.5 Acceptance A (3 simultaneous AMR missions), attempt 1: amr_01 and amr_02 left their chargers together,
  drove side by side up `spine_west` (capacity 2) and merged at its turn into the north cross aisle: contact, then
  a persistent conflict (both missions blocked by the coordinator, no further motion). Wide corridors were not
  gated. Fix: junctions of wide perpendicular corridors are capacity-1 zones claimed like narrow corridors
  (`world/traffic.py: junctions`, 6 junctions on the campus); regression test from the incident.
- F9.3 Fault injection for video sources: disabling a source is an operator action (status `disabled`, no alert), so
  the `perception_failure` scenario's camera disconnect raised nothing. Added `/sources/{id}/fail|restore` in the
  perception service (development and scenario runs only): the source behaves as a disconnected camera (status
  offline). The Gateway now also raises `inference_unavailable` when the perception service goes silent for 20 s.
- F9.4 Replanning timing now also reports `confirmation_to_restriction_s` (zone blockage hysteresis) next to
  observation→confirmation, restriction→decision, planning and decision→Nav2 goal.
- F10.3 Write throughput (acceptance A, attempt 2): with three robots and perception running the Gateway's write queue
  grew to ~6900 jobs and the history lagged ~60 s (Prometheus `atlas_db_write_queue_depth`); cause: F10.1's flush
  after every job (a 500-job batch became 500 round trips, batches of 2.5–10 s). Fixed: only jobs writing referenced
  rows (mission, alert, scenario, session) are flushed on their own; the rest go as one bulk flush. Regression test.
- F9.5 Acceptance B (person crossing): workers walk mostly outside AMR zones; with an idle fleet no person crossed a
  zone (attempt 1 kept as evidence). Observed during the 3-AMR run instead: 167 person observations (cam_06 + onboard
  cameras), all matched to a simulated worker (median 0.15 m), 13 temporary occupancy episodes, all released.
- D13.2 Model experiments named as in the MVP specification: A = original pretrained YOLO26n (COCO; only `person`
  is a compatible class), B = fine-tuned on synthetic data (B1 2026-11-14_001 onboard views; B2 2026-12-06_001 fixed
  + onboard views), C = synthetic + local real data (BLOCKED: no real data). Test person mAP50 fixed/onboard: A
  0.37/0.18, B1 0.49/0.89, B2 0.89/0.88; all classes B1 0.27/0.84, B2 0.81/0.83. Earlier notes called B1 "A".
  Evidence: evidence/perception/model_comparison.
- D13.3 Model selection basis (validation splits only, never test): mAP50 fixed/onboard B1 0.57/0.83, B2 0.88/0.82.
  B2 was selected for its fixed-camera gain (+0.31) at an onboard cost within noise (−0.01).
  Evidence: evidence/perception/model_comparison/selection_validation.json.
- F12.6 Acceptance A, attempt 3 (with F12.5 junctions and F10.3): PASSED 8/8. Three graph missions (amr_01 →
  pick_north_w1 156 s, amr_02 → production_w 124 s with one wait and one recovery, amr_03 → dock_05 169 s), no
  contact, no keep-out crossing, final error 0.10–0.20 m, three distinct onboard images. The run also showed that
  final mission statuses reached the database 40–44 s after the missions ended.
- F10.4 Mission row write amplification (cause of F12.6's lag): every Nav2 feedback (~20 Hz per robot) rewrote the
  mission row; PostgreSQL statistics showed 255 615 UPDATEs on 46 missions, each one a parent-row flush. Now
  progress-only updates are written at most every 2 s. Status, waiting, recovery, detail and route changes and the
  end are written immediately. Regression test.
- F9.6 Perception silent after a runtime restart (acceptance C, attempt 1). The simulation clock restarts at zero
  with a new engine session, and every source tracker refused the new frames as out of order (stamp older than its
  last one). The sources still reported online and the Gateway received empty batches: no observation, object, zone
  change or restriction until a perception restart. Now a new engine session starts a new tracker for the source;
  track ids get a session suffix, so they never collide with the old ones. Refused frames
  (`frames_refused`) and tracker resets are reported in the source status. Regression test.
- F12.7 Scenario blockades placed their obstacles 0.02 m apart, but the engine keeps 0.04 m between objects. Only
  the first pallet was ever placed, and a wide lane stayed open (acceptance C attempt 1; the `abc_corridor_blockage`
  B/C variants had the same code). `scenario_runner.blockade` now spreads the objects over the corridor width with
  equal gaps narrower than the lane's minimum free width (1.08 m). Regression test against the engine.
- R13.1 Real-data tooling for Experiment C (`vision/scripts/real_dataset.py`): `capture` (physical camera → session
  with manifest, SHA-256, active calibration version, stream credentials removed), `import` (YOLO 1.1 export from
  CVAT/Label Studio, class mapping to the ATLAS classes, validation, all-or-nothing), `build` (split by capture
  session, duplicate/leakage refusal, `configs/dataset_real.yaml`: real val selects, real test reports). Tests with
  generated images. No real data exists: Experiment C stays BLOCKED.
- O12.1 `observed_wall` (capture wall time of the newest fused observation) added to the world-state objects, to
  measure observation → frontend latency on one clock.
- S11.1 Secret in a log: the render worker (headless Chrome) and browsers pass the token as `?token=` on WebSocket
  URLs (browsers cannot set WebSocket headers), and uvicorn wrote the full URL to the Gateway log
  (`.runtime/atlas/runtime.log`, local, git-ignored). A redaction filter now removes token/password/secret query
  values from every server log line (`ops/logging_setup.RedactSecrets`, installed before uvicorn configures
  logging). Regression test. The existing log was redacted in place; no evidence, document or source file contains the
  token. Rotating the development service token is advisable.
- C12.1 Contract strictness: the console and the render worker validate every world state against the schema in
  their bundle (`additionalProperties: false`). Adding `observed_wall` without rebuilding `web/digital-twin/dist`
  made the render worker reject every state and reconnect forever: perception produced nothing while its sources
  were reported online (acceptance C, attempt 2, invalid). A Gateway contract change requires `atlas.sh build` (web
  bundle) before the perception service is restarted. TROUBLESHOOTING.md updated.
- F12.8 Acceptance C, attempt 3 (with F9.6, F12.7, C12.1 fixed): PASSED 9/9. Two pallets across `spine_west` seen by
  cam_06 (198 observations, mean error 0.12 m, model B2), zone BLOCKED, VISUAL_OCCUPANCY restriction `n078--n079`,
  replan to `spine_east` (73.0 → 61.7 m, new path ≥ 5.9 m from the blockage), alert with an annotated frame in object
  storage (SHA-256 verified on download), mission succeeded, everything cleared after removal. Wall-clock stages:
  observation→confirmation 3.45 s, confirmation→restriction 3.35 s (persistence dwell), restriction→decision
  0.026 s, planning 0.0007 s, decision→Nav2 goal 0.085 s; restriction→goal 0.11 s.
- F12.9 Acceptance F, attempt 1 (kept): the chosen zone was also covered by two parked robots' onboard cameras, so
  during the cam_06 outage the zone stayed observed and was legitimately released when the pallet left (not an
  improper release). One pallet in a 4 m corridor leaves ≥ 1.08 m free, so no lane closed (correct). The inference
  alert was raised 20 s after the service stopped and resolved on restart, but the script's lookup missed it. The
  script was fixed (zone covered by the failing camera only, a two-pallet blockade, lookup by type and time); the
  system was not changed.
- F12.10 Acceptance F, attempt 3: 7/8 checks. Passed:
  - zone `spine_west#02` (covered by cam_06 only) BLOCKED by a two-pallet blockade, VISUAL_OCCUPANCY restriction;
  - fault on cam_06: `camera_disconnected` alert in 1.1 s;
  - pallets removed during the 30 s outage: the zone stayed BLOCKED and the restriction stayed active throughout (no
    improper release, no fabricated observation);
  - camera restored: alert resolved in 1.8 s, then FREE and the restriction removed only after a new observation;
  - perception service killed: `inference_unavailable` alert after 19 s, zone STALE, restored and resolved after the
    restart (14 s);
  - events persisted.

  Failed: `zone_stale_without_coverage`. The check (written before the run) expected the zone to turn STALE during
  the outage. The OccupancyManager deliberately holds a confirmed blockage as BLOCKED without coverage until
  `restriction_expiry_s` (120 s); only non-blocking states become STALE at once, and the zone's `age_s` shows the
  evidence age. This is reported as a deviation, not redefined; the alternative (STALE with the restriction kept)
  is a product decision.
- F13.4 Performance bottleneck (measured before changing anything): with 3 AMRs, 3 Nav2 stacks and 4 sources
  (`evidence/performance/profile_during_C_4sources.json`) the host CPU was saturated (98 %), the engine's RTF fell to
  0.65–0.80 and each source processed ~2.1–2.3 FPS (cam_06 configured at 5). The GPU sat at 10 %. Per-frame timing showed
  capture waits of ~290 ms for 25–42 ms of rendering and 24–33 ms of inference, and the perception process used
  3.1–3.5 cores spread over 9 threads. A/B on the idle fleet, 90 s each:
  - default OpenMP threads (one per core): perception 3.45 cores, RTF 0.80, 2.1 FPS per source, latency p95 ≈ 550 ms;
  - `OMP_NUM_THREADS=2`: 2.05 cores, RTF 1.00, onboard 2.97 FPS (target 3), cam_06 4.56 FPS, latency p95 ≈ 240 ms,
    sync p95 0.14 s.

  The OpenMP runtime loaded by PyTorch busy-waits; `torch.set_num_threads(2)` alone did NOT reproduce the gain
  (measured, reverted). Fix: `atlas.sh perception` and the scenario runner export `OMP_NUM_THREADS=2`
  (`ATLAS_PERCEPTION_OMP_THREADS`). Reproduced through `atlas.sh`: 2.97 / 4.58 FPS, RTF 1.00.
- P13.1 Reference workload, one 720p fixed camera (cam_06, inference at 960, 3 AMRs idle, 3 Nav2; 120 s): 4.99
  processed FPS, capture→published p50 97 ms / p95 120 ms, inference p95 35 ms, observation→client sync p95 0.11 s,
  RTF 1.00, perception 1.0 core, GPU 6 %. Target met (`evidence/performance/reference_one_720p_camera.json`).
- F12.11 Scenario batch 2026-12-07, A/B/C (seed 7): A and B both reported `passed`, but B's runner log shows
  `obstacle placed: false — no route point inside a corridor visible from the camera`. The definition sent amr_01 to
  charger_02 first, and the route from there to pick_south_e1 (charger_aisle → north_cross_aisle → aisle_s_e27) never
  enters a corridor cam_06 sees. Checked offline with the campus router: 0 candidate points from charger_02, and 17 in
  `spine_west` from the spawn pose (73.0 m route, the same route as acceptance C). B was a vacuous pass: its fault was
  never injected, and no check required it to be. Fixes:
  - the setup leg was removed, so the run starts at the spawn pose;
  - B and C gain the check `obstacles_placed`, so a variant whose obstacle was not accepted fails;
  - regression test `test_abc_blockage_variants_reach_a_camera_visible_corridor_and_fail_without_their_obstacle`.

  The first A/B/C runs (and C of the same batch, same definition) are kept as invalid evidence. The pass criteria
  (`mission_ended`, `no_contact`, `replans_bounded`, plus C's visual checks) are unchanged; the new check only makes
  B/C stricter. A/B/C were re-run with the corrected definition.
- F12.12 Same batch: C aborted with `perception service not ready`. The scenario perception service (port
  `TWIN_PORT+100` = 8110) serves its camera render worker page from its own origin, but the scenario Gateway only
  accepted the live service's origin (`http://127.0.0.1:8100`, `Settings.allowed_origins`). The worker's WebSocket
  was refused, `/perception/health` stayed 503, and the runner gave up after 180 s. This is the first time
  perception ran inside an isolated scenario; J ran without it. Fixes:
  - `scenario_runner.scenario_origins` passes `TWIN_ALLOWED_ORIGINS` = the configured origins plus the scenario
    perception origin;
  - `run_scenarios.py` records an aborted run instead of crashing the batch (the crash had also skipped
    three_amr_operations, engine_pause and perception_failure);
  - regression test `test_scenario_gateway_accepts_its_own_perception_worker_origin`.

  The first batch (`evidence/scenarios/summary_2026-12-07_attempt1_invalid.*`) is kept. The live runtime was
  restarted and the full batch re-run.
- F12.13 A/B/C re-run (corrected definition, seed 7, `evidence/scenarios/summary_2026-12-07.json`): A, B and C all
  pass, and B now places the pallets. But B's mission took the same time and distance as A (128.7 s vs 128.0 s,
  72.5 m vs 72.3 m). The trajectory explains it. `spine_west` is a 4 m lane box (x −3…1) inside an open hall: the
  static geometry is free from x = −6 to 8 at the blockade. Nav2 drives between graph nodes at x ≈ 1.4, outside the
  lane box, so the robot never met the pallets. In the open hall, the blockade closes the graph lane (the fleet's
  lane rule, which C applies), but it is not a physical blockage. This also applies to acceptance C: its replan was
  the lane rule, not a physically forced detour, and is documented as such.

  Kept as the open-hall comparison. Added `abc_aisle_blockage`: the same checks, a 2.3 m rack aisle (aisle_n_e39,
  the only route aisle part a fixed camera sees: cam_02, y 40.5–44.5), start pick_north_e1, destination
  pick_north_w2, one pallet at (39.0, 44.2) across the aisle. Its free gaps are 0.54 m against a 0.78 m robot. The
  graph closes `n123--pick_north_e1`; the alternative is 103.0 m against 102.6 m (it leaves by the aisle's south
  end). Test `test_aisle_blockade_physically_closes_the_rack_aisle_and_leaves_an_alternative_route`. The batch
  script now retries a start refused with 409 (the previous run reports its status before its stack has shut down;
  three_amr_operations, engine_pause and perception_failure were refused that way).
- F12.14 `abc_aisle_blockage` (seed 7) passes A, B and C, but C's events show a safety defect:
  - the visual restriction on `n123--pick_north_e1` was released and re-created every ~20 s (11 `corridor_blocked`
    alerts, 3 `persistent_visual_obstacle`) while the pallet never moved;
  - `tracked_objects` shows the pallet's fused object dropped and re-created each cycle, always at (39.2, 44.28),
    each time with a new track;
  - a simulated worker stood at (39.6, 45.3), between cam_02 (y 53.4, looking south) and the pallet. While it hid
    the pallet, the zone was covered but the pallet unseen, so after the drop time (6.25 s) the miss counted as
    observed absence. The zone fell to TEMPORARILY_BLOCKED (stationary person) and the restriction was released.

  The mission was not harmed: it had already replanned, and a cleared restriction does not route back. But the
  release was improper. Fix: `OccupancyManager._possibly_occluded`. A confirmed blocking static object with a
  recently seen person/forklift/AMR, or a fleet robot's pose, within `occlusion_guard_m` (2.0 m) is treated as not
  covered, so it is kept under the no-coverage rule, bounded by `restriction_expiry_s`. Its absence counts again
  once nothing stands next to it. Tests:
  - `test_blocking_pallet_hidden_by_a_person_in_front_of_it_is_not_released`, which reproduces the drop with
    `occlusion_guard_m=0` (zone TEMPORARILY_BLOCKED, pallet gone) and passes with the guard;
  - `test_blocking_pallet_next_to_a_fleet_robot_is_not_released`.

  The blockage-event metrics in `PHASE_13` §4 were measured before this change.
- F12.15 The same run raised `camera_disconnected` 2 s after the perception start and resolved it at once. The render
  worker had not connected yet, and `RenderedSource` reported that as `offline`. This happened on every perception
  start, live included. Now a rendered source that has never delivered a frame is `connecting` for a 30 s startup
  grace (`STARTUP_GRACE_S`). After the grace, or once frames have flowed, a missing worker is `offline` and alerts as
  before. Test `test_rendered_source_is_connecting_not_offline_until_its_worker_first_connects`.

  three_amr_operations of the running batch started before F12.14/F12.15; engine_pause and perception_failure
  started after, and their scenario processes load the changed code. abc_aisle_blockage C is re-run after the batch.
- F12.16 `engine_pause` FAILED in the batch (`mission_ended` false). The scenario pauses the engine 15 s into a
  mission (`/lite_sim/set_paused`) and resumes it. `navigation_command_guard` saw the clock stop while the robot was
  moving, treated it as clock loss, and latched its emergency stop ("restart navigation"). After the resume the robot
  coasted 1.3 s and never moved again. Nav2 aborted (`FAILED_TO_MAKE_PROGRESS`, error 105) and the mission stayed
  `recovering` until the 360 s bound. The robot was safe, but a declared pause could not be recovered from.

  Fix (lite backend only): the guard subscribes to `/lite_sim/events`. A `paused` event it did not request makes a
  clock stall a declared pause: zero commands, no latch, diagnostic "Simulation paused on request". `resumed` ends
  it, with a 2 s grace for the clock to flow again; then every freshness check (clock, both scanners, odom, TF,
  localization, drive limits) applies as before. A stall without a declared pause, and any clock reset, still
  latch; the Gazebo backend is unchanged. Tests:
  - `test_declared_engine_pause_holds_zero_without_latching_but_undeclared_stall_still_latches`;
  - `test_clock_reset_latches_even_during_a_declared_pause`.

  `engine_pause` is re-run.
- F12.17 The re-run of aisle C (after F12.14) held the zone BLOCKED from detection to the end of the run: one
  restriction, no release, restriction → goal 0.34 s. But only `corridor_blocked` was raised, with no
  `persistent_visual_obstacle`. Alert dedup keys were global (`type:zone`), and the scenario Gateway had loaded
  every open alert at start, including the one a previous, dead scenario run left open for `aisle_n_e39#02`. The new
  occurrence was merged into that alert, so the run got no alert of its own. Conversely, the live Gateway loaded open
  scenario alerts after its restart and listed them as live (an isolation leak; J checked restrictions, not alerts).
  Fix (`ops/alerts.py`):
  - a scenario run's dedup keys carry its run id (`run:<id>|type:key`);
  - a scenario Gateway starts with no open alerts;
  - the live Gateway loads only alerts of non-scenario sessions, after resolving the leftovers of ended runs
    (`close_scenario_alerts`);
  - the scenario service resolves a run's alerts when its process exits ("execução de cenário encerrada").

  Test `test_scenario_alerts_are_isolated_from_live_and_from_other_runs`.
- F12.18 The same run showed pallet `occupancy_expired` events every ~20 s. Each time the occluded pallet reappeared
  under a new track, association refused the held object, because it had been unseen for longer than
  `2·track_expiry_s`. A duplicate object was created at the same spot, and the old one expired 120 s later. This
  was not unsafe (more conservative), but wrong. A held blocking static object now accepts a new track at its place
  regardless of how long it was hidden. The occlusion test was extended (one pallet object after re-detection).
- S12.2 Scenario results after the fixes (index with each run's validity and code state:
  `evidence/scenarios/batch_2026-12-07_index.json`; seed 7; simulation seconds; distances from the trace,
  setup legs excluded):
  - abc_corridor_blockage (open hall):
    - A 128.0 s / 72.3 m;
    - B 128.7 s / 72.5 m (pallets placed, physically bypassed);
    - C 126.6 s / 67.7 m, 1 replan, restriction → goal 0.087 s.
  - abc_aisle_blockage (rack aisle):
    - A 183.5 s / 101.6 m;
    - B 247.4 s / 131.2 m: Nav2 detoured by itself through aisle_n_e33, with no alert and no restriction;
    - C 245.3 s / 104.7 m (final code), 1 replan, restriction → goal 0.42 s;
    - the earlier C runs (205.8 s / 108.6 m and 218.1 s / 105.4 m) show the same distance and a varying time.
      Recoveries at the south entry of aisle_n_w37, which only the replanned route uses, made the last run slow.
  - three_amr_operations: 3/3 succeeded, no contact, minimum gap 6.3 m (RTF 0.61 alongside the live stack).
  - engine_pause: FAILED (F12.16), PASSED after the fix (152.2 s, no latch).
  - perception_failure: PASSED (one camera alert, the injected one; zones STALE after the service stop).
- P13.2 Blockage-event evaluation re-run with the final OccupancyManager (F12.14 and F12.18), same frozen
  definitions and data: identical results (recall 0.79, strict 0.77, precision 1.0, F1 0.88, 0 false operational
  alerts, latency 4.42 s). The original report is kept (`…before_F12.14.json`); the new one is
  `evidence/perception/model_comparison/blockage_events_b2_after_F12.14.json`.
- F14.1 Final `atlas.sh test`: one failure, `test_ros_runtime::test_real_ros_start_subscriptions_and_graceful_stop`
  (`count_publishers('/cmd_vel') == 1`). It passed alone, on domain 0 and on domain 88. The likely cause is a test
  node from an earlier suite of the same run (the command-guard tests publish `/cmd_vel`) still visible through DDS
  discovery, on the live ROS domain. `atlas.sh test` now runs in its own domain (`ATLAS_TEST_ROS_DOMAIN_ID`,
  default 89), which also keeps test nodes out of the live graph. Re-run: all suites pass:

  | Suite | Result |
  |---|---|
  | amr_lite_sim | 58 |
  | atlas_scene | 12 |
  | amr_route_planner | 34 |
  | amr_navigation | 37 |
  | digital_twin_recorder | 20 + 3 skipped (Mosaico) |
  | digital_twin_gateway | 122 |
  | vision | 25 |
  | web | tsc + 30 |

## Follow-up (2026-12-07, after the validation)

- P13.3 Command guards on rclpy's EventsExecutor. Under the three-AMR workload the three guards used 0.93 core. A
  probe copy of the guard on the live traffic (it publishes nothing and never pauses the engine) showed why: each guard
  receives ~300 messages/s (`/tf` of the whole fleet, `/clock` at 100 Hz, scans), and the Python
  SingleThreadedExecutor rebuilds its wait set for each one (37 % of a core). Under the EventsExecutor from Jazzy's
  `rclpy.experimental`, with the same node and callbacks, the probe used 11 %. `command_guard.make_executor`; the
  `ATLAS_GUARD_EXECUTOR=single` override restores the old executor. SIGINT stops the guard cleanly
  (`ExternalShutdownException` handled). New integration test with real topics and a fake engine:
  - the wall timer keeps publishing zero at 20 Hz with the clock frozen;
  - a declared pause does not latch;
  - a clock reset latches and is paused through the service, with its acknowledgement.

  Live: the guards went from 0.93 to 0.30–0.33 core.
- P13.5 Fixed camera at 5 FPS under the three-AMR workload. Per-stage timing of cam_06 under load:
  - capture 115 ms (26 ms rendering, the rest queued behind onboard captures at the single render worker);
  - model 34 ms; post-processing 18 ms;
  - plus the observation POST to the Gateway, awaited inside the frame loop;
  - pacing slept `period − elapsed`, so each frame over 200 ms lost a slot.

  Changes:
  - (a) the observation POST is off the frame loop. Ordering and the `dropped_busy` rule are unchanged; its
    duration is reported;
  - (b) the render worker serves waiting fixed cameras before waiting onboard ones (`PriorityGate`, reorder only);
  - (c) fixed-cadence pacing: overruns are made up by shorter waits, never by bursts (`next_frame_start`).

  cam_06 went 3.89 (before) → 4.25 (P13.3) → 4.89 (a+b) → **5.02** FPS (c). Onboard 2.99–3.01, sync p95 0.40 s.
  RTF ~0.8 is unchanged. Evidence: `evidence/performance/workload_three_amr_missions_*.json`; tests
  `test_render_gate_*` and `test_fixed_cadence_*`.
- F9.7 Partial zone coverage made visible. A zone counts as observed from 30 % coverage, so FREE could hide blind
  spots: 4 of the 5 blockage events missed in `PHASE_13` §4 were there. Zones now carry `coverage` (largest fraction
  one current source sees) and `partial_coverage` (< `full_coverage`, 0.9) in the world state (additive schema
  change; types and web bundle regenerated). The Operação view lists FREE zones with partial coverage. State rules
  and recall are unchanged. Test `test_free_zone_seen_in_part_reports_its_partial_coverage`.
- F12.19 Robot–rack contact, acceptance A on the follow-up code: FAILED (no_contact false, amr_01 blocked 8.75 m
  short of pick_north_w1). Reconstructed from the operational database and the runtime log:
  - amr_01 entered the 2.26 m aisle_n_w55 from the cross aisle while worker COL-01 walked down it;
  - the robot was not inside the aisle yet, so the people-yield need zone (Phase 8.1) was the 3 m lane: robot width
    + 0.6 m, turned with the robot's 17° heading;
  - the worker stepped 0.4 m aside inside the aisle and waited;
  - Nav2 squeezed past it and the footprint's corner touched the rack face at x = −56.13. Every recovery then
    pushed against the same spot (5 contact events), and the mission ended `blocked`.

  The command guard only forwards Nav2's commands. The rule's documented intent is that a robot driving along a
  narrow aisle needs the rest of it ahead; that held only once the robot's centre was inside the aisle. Fix
  (`YieldContext.aisles_ahead`): a robot inside a capacity-1 aisle, or with its front + 3 m inside one, heading along
  its axis, needs that aisle ahead of it wall to wall, so the person leaves the aisle. Regression test
  `test_person_leaves_a_narrow_aisle_a_robot_is_entering_instead_of_side_stepping_in_it` (fails without the fix);
  engine suite 59 passed.

  Re-run of A on the final code: PASSED 8/8 (`evidence/performance/final_acceptance_A`). The failed run is kept in
  `evidence/performance/after_P13.5_acceptance_A`. Not changed: Nav2 (RPP, inflation 0.8 m) leaves little margin
  when it passes a person close to a rack. Physical robots need their own safety field for that case. Tuning the
  controller is a separate, safety-validated change.
- F12.20 Acceptance A started 1.5 min after a runtime restart: amr_03's goal reached its inactive bt_navigator
  ("Nav2 rejected the goal") 3 s before the nav watchdog completed its stack (run kept as
  `evidence/performance/after_P13.3_acceptance_A_invalid_early_start`). A mission is now refused up front while the
  watchdog reports the robot's stack as starting/recovering/failed, and the reason names the state.
  `/api/v1/ready` gains `fleet_ready` (informational). Acceptance A waits for it before sending missions.
  TROUBLESHOOTING.md: `/ready` was described as requiring every Nav2 stack, which it never did; corrected. Test
  `test_mission_refused_with_the_stack_state_while_nav2_is_not_active`.
