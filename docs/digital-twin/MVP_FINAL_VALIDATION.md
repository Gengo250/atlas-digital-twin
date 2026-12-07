# MVP final validation

Date 2026-12-07. Branch `feature/phase6-lite-runtime`, working tree based on `93174b8` (not committed: every
change waits for the owner's review). Host: Ubuntu 24.04, ROS 2 Jazzy, 8 logical CPUs, 15 GiB RAM, NVIDIA GTX 1650
4 GiB; the same desktop session also ran a browser and the GNOME shell.

What "validated" means here: an executed test or acceptance run that passed, on the **simulated** campus (lite
engine, rendered cameras). Nothing was validated on physical robots, cameras or real images: none were available.
Failed attempts are kept next to the passing run (`*_attempt*`) with the cause and the fix in `MVP_PROGRESS.md`.

## 1. Automated tests

`infrastructure/atlas.sh test` (2026-12-07, own ROS domain 89). The suites changed by the follow-up work of the same
day (P13.3, P13.5, F9.7, F12.19, F12.20) were re-run afterwards; their numbers are in the second column.

| Suite | Result | After the follow-up changes |
|---|---|---|
| amr_lite_sim (engine, kinematics, sensors, battery, watchdog) | 58 passed | 59 passed (F12.19) |
| atlas_scene (scene, zones, visibility) | 12 passed | unchanged |
| amr_route_planner (graph, router, restrictions) | 34 passed | unchanged |
| amr_navigation (command guard, mapping, environment) | 37 passed | 38 passed (P13.3) |
| digital_twin_recorder | 20 passed, 3 skipped (Mosaico integration: no Mosaico server) | unchanged |
| digital_twin_gateway (world, traffic, ops: auth, RBAC, alerts, history, replay, scenarios, occupancy, OpenAPI/schemas) | 122 passed | 124 passed (F9.7, F12.20) |
| vision (projection, tracking, sources, calibration, real-data tooling) | 25 passed | 27 passed (P13.5) |
| web (TypeScript check + vitest) | tsc clean, 30 passed | tsc clean, 30 passed |
| **Total** | **338 passed, 0 failed, 3 skipped** | **344 passed, 0 failed, 3 skipped** |

The first full run had one failure (F14.1, a test node on the live ROS domain). The task runner now isolates the
test domain, and the re-run is clean.

## 2. Browser end-to-end

Playwright, 30 steps on the live stack (login and roles, missions, cameras, blockage → restriction, manual
restriction, alerts, history and export, replay, scenarios catalogue, indicators, administration, audit, models):
**30/30** (`evidence/e2e/report.json`, screenshots `step01..30.png`). Re-run on the final code after the restart
of the live stack: **30/30**, no page errors (`evidence/e2e_final/`).

## 3. Acceptance scenarios A–J (live stack)

| | Scenario | Result | Key measurements | Attempts before the pass (kept) |
|---|---|---|---|---|
| A | Normal operation, 3 simultaneous missions | **PASSED 8/8**, three times (the third on the final code, `evidence/performance/final_acceptance_A`) | no contact, no keep-out crossing, final error 0.10–0.20 m, 3 distinct onboard images; final status persisted 0.02–0.10 s after the end (run 2) | 1: contact at a wide-corridor merge → junction zones (F12.5); 2: history lag ~60 s → bulk flush (F10.3), then mission upsert throttle (F10.4). Follow-up runs: one started before amr_03's Nav2 was active (procedure; F12.20), one FAILED with a robot–rack contact in a narrow aisle (F12.19, fixed) |
| B | Person crossing | **PASSED 6/6** | 167 person observations, all matched to a simulated worker (median 0.15 m), 13 temporary occupancy episodes, all released, no permanent blockage | 1: idle fleet, no person crossed a zone |
| C | Persistent obstacle | **PASSED 9/9** | 2 pallets detected (198 observations, mean error 0.12 m), zone BLOCKED, visual restriction, replan 73.0 → 61.7 m, alert with stored annotated frame (SHA-256 verified), mission completed, cleared after removal. The blockade lies in the open hall (`spine_west`): the replan applies the fleet's lane rule, the floor beside the lane stayed physically passable (F12.13); a physical blockage is exercised by `abc_aisle_blockage` (section 5) | 1: perception silent after a runtime restart (F9.6) and blockade spacing (F12.7); 2: stale web bundle (C12.1, invalid run, stopped) |
| D | No alternative route | **PASSED 6/6** | mission `blocked` 0.55 s after the dead-end spur closed, reason names the obstacle, robot stopped, alert, new mission refused with reason, recovery after clearance | check criterion corrected after the run (the reason names the closing obstacle, not every pallet); values unchanged; noted in the evidence |
| E | Fleet contention (same station) | **PASSED 6/6** | one owner at a time, second robot waited 348 s explicitly on `pick_north_e1`, released and completed | — |
| F | Camera failure + perception service failure | **7/8 (FAILED one check)** | camera alert 1.1 s; restriction kept and zone BLOCKED during the outage with the pallets removed (no improper release); alert resolved 1.8 s after restore; release only after a new observation; inference alert 19 s after the service stopped, resolved after restart. **Failed:** the zone did not turn STALE during the outage (a confirmed blockage is held BLOCKED until the 120 s restriction expiry, by design) | 1: zone also seen by onboard cameras (legitimate release), lookup bug |
| G | Communication failure (delay, loss) | **PASSED 8/8** | stale at 3 s delay (threshold 2 s), offline at total loss (threshold 10 s), stale command refused with reason, recovery; wall clock | — |
| H | Storage failure (PostgreSQL, object store) | **PASSED 10/10** | explicit unavailability in `/ready` and the history API, navigation continued, bounded buffer drained, no duplicate events, mission persisted | 1: probe errors in the script |
| I | Historical replay | **PASSED 9/9** | path 212.11 m vs 212.135 m recorded, final position 0.18 m from the station, events identical, replay API read-only (POST 405), live operation untouched | — |
| J | Scenario isolation | **PASSED 6/6** | live session unchanged, no scenario restriction in live, live missions progressed during the run | 1: Nav2 not active at scenario start (F12.2); 2: empty graph paths (F12.3) |

Model registry (activation → rollback → re-activation through the API, audit without secrets): **PASSED 6/6**.

## 4. Quantitative criteria (§42)

| Criterion | Target | Measured | Clock | Verdict |
|---|---|---|---|---|
| Prohibited-zone crossings | none | none in A, C, D (trajectories checked against keep-out polygons) | sim | met |
| Unsafe contact introduced by perception | none | 0 contacts in A (×2), B, C, F | sim | met |
| Alternative route when available | generated | C: `spine_east`, 5.9 m from the blockage | — | met |
| Explicit blocking without route | explicit | D: `blocked` + reason + alert | — | met |
| Blockage events detected | ≥ 90 % | Phase 13: **79 %** (strict 77 %), precision 1.0, F1 0.88, 0 false alerts. Phase 15 (cameras re-aimed): **92 %** (strict 91 %), precision 1.0, 0 false alerts on the same 24 events; **100 %** on an independent set, precision 0.92, 2 false alerts (`PHASE_15_CAMERA_MANAGEMENT_AND_AMR_VISION_FIX.md` §10) | sim | met (Phase 15) |
| Replanning (restriction → new Nav2 goal) | ≤ 2 s | C 0.11 s; scenarios 0.087 s (open hall), 0.06–0.42 s (rack aisle, 3 runs) | wall | met |
| Observation → frontend | p95 ≤ 2 s | 0.11 s (one camera), 0.15 s (idle fleet, 4 sources), 0.49 s (3 moving AMRs) | wall, one host | met |
| One 720p camera at 5 processed FPS | 5 FPS | 4.99 FPS, capture→published p95 120 ms | wall | met |
| Three-AMR workload | (evaluate) | before P13.3/P13.5: onboard 2.89 FPS (cap 3), fixed 3.89 FPS (configured 5), RTF 0.76. Final code: onboard 2.99–3.01 FPS, fixed **5.02 FPS**, capture→published p95 178 ms, sync p95 0.40 s, RTF 0.78, CPU 90 % | wall | fixed camera at 5 FPS: met; RTF unchanged |

Replanning chain in C (wall clock, `replan_timing` event):

| Stage | Seconds |
|---|---|
| capture → published detection (perception, p50) | ≈ 0.25 |
| first observation → object confirmed (tracking, fusion) | 3.45 |
| confirmed → zone BLOCKED → restriction (persistence dwell, `blockage_confirm_s` 4 s) | 3.35 |
| restriction → replan decision | 0.026 |
| route computation (A*) | 0.0007 |
| decision → Nav2 goal accepted | 0.085 |
| **restriction → new goal** | **0.11** |

The end-to-end time from the first observation to the new goal is ≈ 6.9 s. The two confirmation stages are
deliberate hysteresis against false blockages, so they are reported, not hidden. The graph algorithm time alone
(0.7 ms) is not presented as the replanning latency.

## 5. Isolated scenarios and A/B/C comparison

Each scenario runs as its own lite stack: ROS domain 57, Gateway 8010, perception 8110. Seed 7. Index of every run,
with its validity and the code it ran on: `evidence/scenarios/batch_2026-12-07_index.json`. The batch found seven
defects, and each one was fixed before the run that is reported as valid (`MVP_PROGRESS.md`):

| Defect | What happened |
|---|---|
| F12.11 | B passed without its obstacle: the start leg avoided every camera-visible corridor and no check required the fault |
| F12.12 | Scenario perception never became ready: the worker's origin was refused |
| F12.13 | The open-hall blockade was physically passable |
| F12.14 | **Safety**: a pallet hidden by a worker was released as observed absent |
| F12.15 | False camera alert at every perception start |
| F12.16 | A declared engine pause latched the command guard for good |
| F12.17 | Alerts leaked between scenario runs and into live operation |
| F12.18 | Held objects were duplicated after an occlusion |

Final results:

| Scenario | Result | Key values (simulation s; distance from the trace, setup leg excluded) |
|---|---|---|
| `abc_corridor_blockage` A / B / C (open hall) | PASSED ×3 | A 128.0 s / 72.3 m · B 128.7 s / 72.5 m · C 126.6 s / 67.7 m, 1 replan (`visual_occupancy`), restriction → goal 0.087 s |
| `abc_aisle_blockage` A / B / C (rack aisle, cam_02) | PASSED ×3 | see table below |
| `three_amr_operations` | PASSED 4/4 | 3/3 succeeded (163 / 125 / 155 s), no contact, minimum gap 6.3 m, RTF 0.61 (shared host with the live stack) |
| `engine_pause` | **FAILED** 2/3 → fix F12.16 → **PASSED** 3/3 | mission succeeded 152 s after a ~14 s pause, guard held zero without latching; `telemetry_unavailable` raised during the pause (correct: telemetry stops) |
| `perception_failure` | PASSED 3/3 | camera alert raised and resolved, zones STALE after the service stop |
| `manual_restriction_reroute` (acceptance J) | PASSED | — |

A/B/C in the rack aisle (`abc_aisle_blockage`, a physical blockage: 0.54 m gaps against a 0.78 m robot):

| Variant | Mission | Distance | Operational picture |
|---|---|---|---|
| A normal | 183.5 s | 101.6 m | — |
| B blocked, routing not told | 247.4 s | 131.2 m | Nav2's own planner detoured through `aisle_n_e33`: no restriction, no alert, the operator never knows |
| C blocked, seen by cam_02 | 245.3 s (final code); earlier runs 205.8 s and 218.1 s | 104.7 m (108.6 and 105.4 m) | zone BLOCKED → visual restriction → replan via the aisle's other end; `persistent_visual_obstacle` + `corridor_blocked` alerts; restriction → goal 0.42 s (0.06 and 0.34 s) |

Findings, stated without tuning anything after the fact:
- C's distance gain over B is consistent: 104.7–108.6 m against 131.2 m (−17 to −20 %), close to A.
- C's time gain is **not** established: 205.8–245.3 s over three runs, against one B run of 247.4 s. The replanned
  route enters the destination aisle from the south. In two of the three C runs, Nav2 recoveries there (traffic of
  simulated workers) cost 30–60 s.
- In the open hall, B equals A: Nav2 drives around the pallets. C's lane closure is the fleet's rule, not a
  physical necessity. Both A/B/C comparisons are reported.
- A and B are single runs. Variance is not characterised; more seeds would be needed to claim a time difference.

## 6. Performance and resources

`PHASE_13_STABILITY_VALIDATION.md` §5. Bottlenecks found and fixed by measurement: busy-waiting OpenMP
threads in the perception service (F13.4); the Python executor of the three command guards (0.9 → 0.3 core, P13.3);
the fixed camera's frame loop (observation POST awaited in the loop, render queue shared with the onboard cameras, pacing
that lost every overrun; P13.5). Final code with three moving robots: perception service 1.5 cores, engine 0.9,
Gateway 0.8, Nav2 planners 0.8, render worker 0.6, command guards 0.3; host 90 %, GPU 17 %. The freed CPU went to
perception (fixed camera 3.89 → 5.02 FPS); the engine's RTF stayed at ~0.8 under this workload.

## 7. Security checks

- Passwords argon2id. Sessions in HttpOnly cookies. RBAC enforced on every route and WebSocket (E2E steps 3–5,
  `test_ops.py`).
- The audit trail stores no secrets (E2E step 29, test).
- A token found in the Gateway's access log (WebSocket `?token=`) led to redaction in every server log (S11.1,
  test). The existing log was cleaned and no evidence file contains the token.
- Every service binds to loopback. Fault injection is refused outside development or scenario runs (test).
- No production credentials exist in the repository.
- Scenario isolation now covers alerts as well as restrictions (F12.17, test). Verified after a live restart: all
  11 active alerts belong to live sessions, and the 6 left by scenario runs were resolved as "execução de cenário
  encerrada".
- The development service token appeared in the Gateway access log before S11.1. The log was cleaned, but rotating
  the development token is advisable.

## 8. State at the end of the validation

Section 1 is the final test run. The validation closed with F12.11–F12.18 and F14.1; every reported scenario run
after its own fix is marked in the index. The live runtime and perception were restarted on that code:
- perception started with all 4 sources online (cam_06 4.96 FPS) and no camera alert (F12.15 live);
- no scenario alert is in the live view.

Follow-up the same day (P13.3, P13.5, F9.7, F12.19, F12.20): the changed suites were re-run (section 1), acceptance A
was re-run on the final code (PASSED 8/8) together with the three-AMR workload profile (section 4). The browser E2E
(section 2) and the scenario batch (section 5) ran before these changes and were not repeated; the operation view
gained one line (zones with partial coverage) that no E2E step checks yet.

The blockage-event evaluation was re-run on the final occupancy code with unchanged definitions and data, and gave
identical results (P13.2).

## 9. Not validated / blocked

- Physical robots, cameras, calibration on real targets, real-image dataset and Experiment C:
  BLOCKED_EXTERNAL_DEPENDENCY (tooling ready and tested on generated data).
- Blockage-event recall below target (coverage gaps, not misclassification).
- F's STALE expectation (design decision pending).
- A/B/C time difference: one run per variant for A and B; C's duration varies with the traffic of simulated workers.
- The engine's real-time factor under the three-AMR workload (0.78: navigation stays consistent, the simulation
  runs slower than real time).
- The narrow-aisle yield fix (F12.19) is validated by its regression test; the final A run did not reproduce the
  encounter. Nav2 still has little margin when it passes a person close to a rack (see F12.19).
- Deployment on a second clean machine.
- Mosaico outage not part of H.
