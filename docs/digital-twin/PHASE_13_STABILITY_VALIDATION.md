# Phase 13 — Stability, performance, dataset and model validation

Every number below was measured on the validation host (8 logical CPUs, 15 GiB RAM, GTX 1650 4 GiB, Ubuntu 24.04,
ROS 2 Jazzy). Evidence paths are given per result. Targets that were not met are stated as not met.

## 1. Multi-AMR stability

| Issue (phases 8.1/8.2 and this phase) | What was done | Evidence |
|---|---|---|
| Nav2 lifecycle managers occasionally hang at start-up with three stacks (goals rejected while the interlock said online) | `amr_lite_sim/nav_watchdog.py` checks every lifecycle node per robot, re-drives configure/activate after a grace period, publishes `/nav_watchdog/status`; `/api/v1/ready` and the scenario runner require `navigation_stack == active`. Localization is never faked: no pose is published by the watchdog | F13.1, F12.2 (`MVP_PROGRESS.md`); every acceptance run since started cleanly |
| Two robots side by side in a wide corridor merging into a perpendicular aisle: contact, then a persistent mutual block | Junctions of wide perpendicular corridors are capacity-1 zones claimed like narrow corridors (`world/traffic.py: junctions`, 6 junctions on the campus) | F12.5; acceptance A attempt 1 (failure kept) and attempt 3 (pass) |
| Parked robots in capacity-1 / dead-end corridors | Existing station/corridor reservations and the fleet costmap layer (Phase 8); when no route exists the mission is `blocked` with the closing restrictions named, never forced | acceptance D, E |
| Workers near robot footprints (recovery cycles) | Phase 8.1 person yield is kept; protective distances unchanged | acceptance B (13 temporary occupancy episodes, all released) |
| Forklift coordination | Hysteresis, keep-clear intervals and AMR right of way unchanged (Phase 7 fix) | acceptance A, E |
| Perception silent after a runtime restart | Trackers reset with the engine session (F9.6) | regression test; acceptance C attempt 3 |
| Mission history written ~40–60 s late under load | Bulk flushes (F10.3) and a throttled mission upsert (F10.4) | acceptance A attempt 3 (`final_status_persisted_after_s`) |

Graph coverage: no connection was added in this phase. The campus graph is regenerated deterministically by
`amr_route_planner`, and every route of the acceptance runs stayed on declared lanes (no keep-out crossing, A, C, D).

## 2. Performance

Method, bottleneck and results in section 5. Summary:
- The reference workload (one 720p camera, 5 processed FPS) **is met**.
- On the three-AMR workload with three moving robots, the fixed camera **does not reach 5 FPS** (3.9 FPS).

## 3. Synthetic dataset

| Dataset | Views | Train / val / test images | Generation |
|---|---|---|---|
| `data/synthetic` | onboard AMR cameras | 2080 / 440 / 480 | Phase 6.2 generator, session-split |
| `data/fixed_curated` | 8 fixed industrial cameras, 1280×720 rendered | 1152 / 186 / 232 | `generate_fixed_dataset.py` (seed 4242, 30 sessions, day/night 70/30, targeted + driving views), curated by `curate_fixed_dataset.py` (exact duplicates and layout leakage across splits removed) |
| blockage events | cam_06 / cam_07 sequences | 24 annotated events in 12 test sequences | `events.json`: ground-truth zone, kind and interval per event |

Validation (`validate_dataset.py`): pairing, label syntax, box recomputed from the instance mask, duplicates and
near-duplicates, session leakage, class balance, size distribution, contact sheets (report and figures under
`data/*/metadata/validation/`). Datasets stay out of Git (`vision/.gitignore`); generation configs and seeds are in
the repository.

## 4. Model experiments

Definitions (fixed before evaluation): A = original pretrained YOLO26n (COCO); B = fine-tuned on synthetic data
(B1 onboard views only, run 2026-11-14_001; B2 fixed + onboard views, run 2026-12-06_001); C = synthetic + local
real data. Selection uses validation splits only; test splits are for reporting; models are compared only on the
classes they share (A: `person` only, the other five classes do not exist in COCO and are reported as unsupported,
not as zero).

Selection basis (validation, mAP50 fixed/onboard): B1 0.57/0.83, B2 0.88/0.82 → B2 selected
(`evidence/perception/model_comparison/selection_validation.json`).

Test results (`evidence/perception/model_comparison/comparison.json`):

| Model | person mAP50 fixed | person mAP50 onboard | all classes mAP50 fixed | all classes mAP50 onboard |
|---|---|---|---|---|
| A (COCO) | 0.37 | 0.18 | unsupported | unsupported |
| B1 | 0.49 | 0.89 | 0.27 | 0.84 |
| B2 | 0.89 | 0.88 | 0.81 | 0.83 |
| C | BLOCKED (no real data) | | | |

Blockage events (cam_06/cam_07, 24 events; definitions in `vision/scripts/evaluate_blockage_events.py`, fixed before
the evaluation: a ground-truth event is an object placed in a monitored corridor zone for an interval; it is detected
when the pipeline (real inference, ByteTrack, projection, coverage, the Gateway's OccupancyManager) holds that zone or an
adjacent segment of the same corridor BLOCKED while the object is present, from 0.5 s before placement until removal;
`recall_strict` excludes events whose zone was already blocked by another real object):
B2 recall 0.79 (strict 0.77), precision 1.0, F1 0.88, 0 false operational alerts, detection latency p50 4.4 s
(simulation time, includes the 4 s persistence dwell); B1 recall 0.17. **The ≥ 90 % recall target is not met.** The
5 misses are objects no camera sees (4 in near-field blind spots of zones counted as monitored through ≥ 30 %
coverage, 1 beyond the 35 m range): a coverage limitation, not a classifier one. Re-run on 2026-12-07 with the final OccupancyManager
(occlusion guard F12.14, held-object association F12.18), same data and definitions: identical results
(`evidence/perception/model_comparison/blockage_events_b2_after_F12.14.json`).

### Real data (Experiment C) — BLOCKED_EXTERNAL_DEPENDENCY

No physical camera, laboratory or real recordings are available. The tooling is ready and tested
(`vision/scripts/real_dataset.py`): `capture` from a USB/file/stream source into a session (manifest with SHA-256,
active calibration version, stream credentials removed), `import` of a YOLO 1.1 export (CVAT / Label Studio) with
class mapping and all-or-nothing validation, `build` of the Experiment C dataset split by capture session (real val
selects, real test reports; leakage and duplicates refused). Camera calibration for physical sources:
`vision/scripts/calibrate_camera.py` (checkerboard intrinsics, `solvePnP` floor pose from surveyed points), tested
on synthetic checkerboards only. Physical validation is BLOCKED.

### Model registry and rollback

`model_versions` with checkpoint SHA-256, dataset config hash, code commit, metrics per split
(`evaluation_results`); activation through `/api/v1/models/{id}/activate` (ADMIN, audited) reloads the perception
service with checksum verification; `/api/v1/models/rollback` returns to the previous model. Verified live:
A-label → B2 → rollback → B2 (`evidence/perception/model_registry/activation_rollback.json`, 6/6 checks, no
secret in the audit trail).

## 5. Performance measurements
Tool: `evidence/acceptance/tools/profile_runtime.py`, read-only, sampling every 2 s:
- CPU and RSS per process group and process, including descendants (the render worker's Chrome);
- GPU utilization and memory (`nvidia-smi`);
- perception per-source FPS and latencies;
- Gateway write batches, WebSocket drops and engine RTF.

It also records observation → client synchronization. A client of the console's world stream (same host) records,
for every new observation of a fused object, receive wall time − capture wall time (`observed_wall`). Every clock
is this host's wall clock. The interval stops at WebSocket receipt (browser drawing, one animation frame, is not
included).

### Bottleneck found and fixed (F13.4)

| Idle fleet, 4 sources (cam_06 + 3 onboard), 90 s | perception CPU | host CPU | engine RTF | FPS onboard / cam_06 | capture→published p95 | sync p95 |
|---|---|---|---|---|---|---|
| OpenMP default (one thread per core) | 3.45 cores | 98 % | 0.80 | 2.1 / 2.1 | ≈ 550 ms | 0.35 s |
| `torch.set_num_threads(2)` only | 3.47 cores | 98 % | 0.79 | 2.2 / 2.2 | ≈ 560 ms | 0.33 s |
| `OMP_NUM_THREADS=2` | 2.05 cores | 90 % | 1.00 | 2.97 / 4.58 | ≈ 240 ms | 0.15 s |

The GPU stayed at 10–17 % throughout. Per-frame timing showed rendering at 25–42 ms and inference at 24–33 ms, but
capture waits of ~290 ms: CPU starvation, not GPU capacity. The OpenMP runtime loaded by PyTorch busy-waits between
operations. Limiting it through the environment (`atlas.sh perception` and the scenario runner export
`OMP_NUM_THREADS=2`, override `ATLAS_PERCEPTION_OMP_THREADS`) recovered a full core and a half. The
`set_num_threads` variant was measured, did not help, and was reverted. Evidence: `evidence/performance/threads_*.json`.

### Measurements after the fix

| Workload | Processed FPS | capture→published p50 / p95 | inference p95 | sync observation→client p50 / p95 | RTF mean | host CPU | GPU | Evidence |
|---|---|---|---|---|---|---|---|---|
| **Reference**: one 720p fixed camera (cam_06, inference at 960), 3 AMRs idle, 3 Nav2, 16 workers, 3 forklifts | **4.99** (target 5: met) | 97 / 120 ms | 35 ms | 0.08 / 0.11 s | 1.00 | 72 % | 6 % | `reference_one_720p_camera.json` |
| Idle fleet, 4 sources | onboard 2.97 (target 3), cam_06 4.58 | 152–180 / 225–255 ms | 54–59 ms | 0.11 / 0.15 s | 1.00 | 90 % | 17 % | `threads_fixed_atlas_sh_idle_4sources.json` |
| **Three-AMR workload**: 3 simultaneous graph missions (acceptance A run 2), 4 sources | onboard 2.89, cam_06 **3.89** (target 5: not met) | — / 235–275 ms | 56–60 ms | 0.17 / 0.49 s | **0.76** | 91 % | 13 % | `workload_three_amr_missions.json` |

The synchronization target (observation → frontend p95 ≤ 2 s) is met on every workload: 0.11–0.49 s. World-state
transport alone (server timestamp → client) has p95 0.05 s. Write path: batches of 0.04 s mean, queue ≈ 0, no write
lost. Final mission statuses reach the database 0.02–0.10 s after the mission ends (F10.4).

**Where the CPU goes with three robots moving (mean, % of one core):**

| Process | CPU |
|---|---|
| perception service (Python) | 121 |
| three command guards (Python, every `/tf` message of all robots in each guard) | 93 |
| lite engine | 89 |
| Gateway | 82 |
| three Nav2 planners | 78 |
| Chrome render worker | 44 |
| bt_navigator | 38 |
| controllers | 32 |

The host runs at 91 %. The engine keeps its fixed step but slows the simulation clock (RTF 0.76), so navigation stays
consistent and only slower. Perception runs at nice 10, below navigation (see `inference.yaml`).

### Follow-up: three-AMR workload brought to 5 FPS (P13.3, P13.5)

Measured before each change, same workload (acceptance A, 150 s profile), one change at a time:

| Step | command guards CPU | fixed camera FPS | onboard FPS | RTF mean | sync p95 | Evidence |
|---|---|---|---|---|---|---|
| Before (above) | 93 % | 3.89 | 2.89 | 0.76 | 0.49 s | `workload_three_amr_missions.json` |
| P13.3 guards on rclpy's EventsExecutor | 33 % | 4.25 | 2.96–2.99 | 0.95 | 0.24 s | `workload_three_amr_missions_after_P13.3.json` |
| P13.5 a+b: observation POST off the frame loop, fixed cameras first at the render worker | 32 % | 4.89 | 2.97–2.98 | 0.85 | 0.42 s | `workload_three_amr_missions_after_P13.5.json` |
| P13.5 c: fixed-cadence pacing (final code) | 30 % | **5.02** | 2.99–3.01 | 0.78 | 0.40 s | `workload_three_amr_missions_final.json` |

- **P13.3** (`amr_navigation/command_guard.py: make_executor`). A probe copy of the guard, which publishes nothing,
  measured on the live traffic: each guard receives ~300 messages/s (`/tf` of the whole fleet, `/clock` at 100 Hz,
  scans). The Python SingleThreadedExecutor rebuilds its wait set for each message, at 37 % of a core per guard. The
  EventsExecutor (shipped with Jazzy in `rclpy.experimental`) dispatches the same callbacks from C++, at 11 %.
  Every check and callback is unchanged. `ATLAS_GUARD_EXECUTOR=single` restores the Python executor. Verified:
  - an integration test with real topics and a fake lite engine: the wall-clock timer keeps publishing zero while
    the simulation clock is frozen; a declared pause does not latch; a clock reset latches and pauses the engine,
    with its acknowledgement;
  - SIGINT shutdown with both executors;
  - acceptance A on the final code.
- **P13.5** (`vision/atlas_vision/perception.py`, `render_worker.py`). Per-stage timing of cam_06 under load:
  capture 115 ms (26 ms of rendering, the rest waiting for the single render worker), model 34 ms,
  post-processing 18 ms. The source sleeps one period minus the frame's duration, so every frame longer than
  200 ms lost a slot. Changes:
  - (a) the observation POST to the Gateway runs off the frame loop. Order is kept: one request in flight per
    source, a batch that finds the previous one in flight is counted as `dropped_busy`, as before. Its duration
    is now reported (`gateway_post_ms_p50/p95`);
  - (b) the render worker serves waiting fixed cameras before waiting onboard cameras. Requests are reordered,
    never refused (`PriorityGate`, test);
  - (c) fixed cadence: the next frame starts one period after the previous one started. A slow frame is made up
    by a shorter wait, never by a burst; at most one period of delay is carried (`next_frame_start`, test).
- The freed CPU went to perception. The engine's RTF under this workload varied between runs (0.78–0.95) and is
  not shown to improve.

Remaining limits:
- The single headless-Chrome render worker serializes all simulated cameras. Capture waits dominate the frame
  time, so a second worker would be the next step for more sources.
- Host CPU stays at ~90 % with three moving robots; the engine slows its clock (RTF ~0.8) instead of degrading
  navigation.
