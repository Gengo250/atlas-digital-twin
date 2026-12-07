# Phase 15 — Camera management and AMR vision fix

Every number below was measured on the validation host (8 logical CPUs, 15 GiB RAM, GTX 1650 4 GiB, Ubuntu 24.04,
ROS 2 Jazzy) with the YOLO26n checkpoint `vision/runs/results/2026-12-06_001` (B2) and the trained thresholds of
`vision/configs/inference.yaml`. Evidence lives in `evidence/phase15/` (local, not versioned) and in the vision run
directory. Targets that were not met are stated as not met. Nothing in this document comes from mocked detections or
synthetic frontend-only boxes.

## 1. Confirmed root causes

Live reproduction before any change (`evidence/phase15/reproduction/live_reproduction_before_fix.json`, stack
started with `infrastructure/atlas.sh start && infrastructure/atlas.sh perception && infrastructure/atlas.sh web`,
which launched the runtime, perception and the web server in the same second):

| Bug | Symptom | Confirmed cause |
|---|---|---|
| 01 — only CAM-06 in `ops.html#cameras` | the perception catalogue held one source (`fixed:cam_06`) while the Gateway's own catalogue held all 11 | `serve_perception.main()` read `/api/v1/world` **once**, before the lite engine had published any AMR; with an empty robot list the `onboard` entries of the default selection were dropped, and the configured default `sources: onboard,fixed:cam_06` left only `fixed:cam_06` (log: `perception for ['fixed:cam_06']`). The console lists what the perception service serves, so it showed one camera |
| 02 — no AMR detections in the 3D twin | the VISÃO COMPUTACIONAL panel stayed empty for every AMR | same root cause: the onboard sources were never registered, so `WS /ws/v1/perception?robot_id=amr_01` was closed before accept (HTTP 403, close 1008). The frontend `VisionView` itself was intact |
| 03 — CAM-06 "disabled" with boxes, FPS and a "Desativar" button | `enabled: true`, `status: disabled`, frames flowing | `SourceStatus.frame()` refused to overwrite a stored `disabled` state (`if self.state != 'disabled'`): after disable → enable the status stayed `disabled` forever. Connection state and inference state were one field |
| 04 — availability depends on `--sources` | a camera not named on the command line did not exist for the application | the command-line selection was the catalogue: registration and inference were the same thing |
| 05 — onboard discovery race | onboard cameras present or absent depending on start order | one-shot read of the world state at start (cause of 01/02); no later discovery, no reconciliation |

Phase 7 comparison (`git show 90bd7e5:vision/scripts/serve_perception.py`): the Phase 7 service also read the
robots once (`gateway_robots()` after waiting for the Gateway). It worked in Phase 7 because the documented procedure
started it by hand after the twin was running. Phases 9–14 added `atlas.sh perception` next to `atlas.sh start` and
the fixed cameras with a default selection, so the one-shot read started losing the race and the onboard cameras
silently disappeared. The regression was in discovery, not in the renderer, the model or the 3D panel.

A second start-up defect was found by the start-order tests of this phase (§5, order C, first run archived in
`evidence/phase15/startup_orders_before_worker_fix.{json,log}`): with perception started **before** the Gateway, the
camera render worker (Chromium, `camera.html`) failed its one scene fetch and never connected; every rendered source
stayed `offline`. Fixed in `web/digital-twin/src/camera/worker.ts` (scene fetch retried with back-off, page reload
on socket close, on repeated scene mismatches and on boot failure) and in `serve_perception.py` (supervisor watchdog:
a live but unconnected browser is restarted after 90 s).

## 2. Previous and corrected camera architecture

Before: `--sources` (or the configured default) → list of `SourceSpec` → one capture/inference loop each. A source
not selected did not exist; a source selected always ran the model; one `state` field mixed connection and inference.

After:

```text
configs/sources.yaml (8 fixed + 3 onboard + physical examples)      Gateway /api/v1/config/sources (labels, active,
        │                                                            persisted settings, physical sources)
        ▼                                                                   │ every 3 s (Catalogue.sync_once)
  Catalogue ──── registers every camera at start (no Gateway needed) ◄──────┤
        │        discovers new AMRs (world state), retires removed sources  │ /api/v1/world (AMR presence)
        ▼
  SourceRuntime per source: settings = profile ← persisted (Gateway, versioned) ← runtime override (← CLI pin)
        │
        ├─ connection state (sources.py)    registered → connecting → online ⇄ stale → offline/error; unavailable; disabled
        ├─ inference state (perception.py)  disabled | starting | running | paused | failed (+ reason)
        └─ mode (scheduler, every 0.5 s)    inference | preview (viewers, raw video) | probe (1 small frame / 10 s) | idle
        ▼
  allocate(): profile budget (model frames/s) shared by tier — operational (inference + occupancy) > viewed > background
        ▼
  render gate (PriorityGate with aging 1.5 s) → Chromium worker → frames → YOLO26n + ByteTrack (or raw) → WS / ROS / Gateway
```

Code: `vision/atlas_vision/{sources,camera_control,perception,render_worker,coverage_map}.py`,
`vision/scripts/serve_perception.py`; Gateway `ops/{api,configstore,schema}.py` + migration
`0002_camera_source_settings`; web `src/ops/{cameraState.ts,views/cameras.ts,views/cameraTile.ts}`,
`src/atlas/vision/VisionView.ts`, `src/atlas/coverage/CoverageOverlay.ts`, `src/camera/worker.ts`.

## 3. Camera catalogue

| Id | Label | Group | Pose (Phase 15) |
|---|---|---|---|
| `fixed:cam_01` | CAM-01 · Armazenagem N-O | fixed | unchanged |
| `fixed:cam_02` | CAM-02 · Armazenagem N-L | fixed | unchanged |
| `fixed:cam_03` | CAM-03 · Produção | fixed | unchanged |
| `fixed:cam_04` | CAM-04 · Armazenagem S-O | fixed | re-aimed (§9) |
| `fixed:cam_05` | CAM-05 · Armazenagem S-L | fixed | re-aimed (§9) |
| `fixed:cam_06` | CAM-06 · Hall central | fixed | re-aimed (§9) |
| `fixed:cam_07` | CAM-07 · Expedição O | fixed | re-aimed (§9) |
| `fixed:cam_08` | CAM-08 · Expedição L | fixed | unchanged |
| `onboard:amr_01` | AMR-01 · Câmera embarcada | onboard | robot camera |
| `onboard:amr_02` | AMR-02 · Câmera embarcada | onboard | robot camera |
| `onboard:amr_03` | AMR-03 · Câmera embarcada | onboard | robot camera |

All 11 are registered at start whatever `--sources` says, without the Gateway, without the fleet. Physical sources
(USB / file / RTSP) are added from the Gateway catalogue when an administrator activates one (group `external`).
`--sources` now only **pins the inference set** (development and scenario runs; settings origin `cli`); `--robots`
still filters onboard cameras (`--robots none` for runs without a fleet).

## 4. Source discovery lifecycle

| Event | Behaviour |
|---|---|
| perception starts, Gateway down | catalogue registered from `sources.yaml`; `gateway_sync: unreachable`; onboard cameras `unavailable` (robot presence unknown, no alert); fixed cameras render once the Gateway serves the scene |
| AMR appears in the world state | its onboard source becomes available (`connecting` → `online`) within one sync period (3 s) |
| AMR not in the world state | `unavailable` with the reason; inference paused, not failed; no `camera_disconnected` alert |
| new AMR id discovered | registered with origin `discovered` (idempotent: the same id never registers twice) |
| Gateway source removed / deactivated | retired (loops stopped, WS clients closed with 1001) / `disabled` |
| Gateway restart | catalogue unchanged; persisted settings re-applied on the next sync |
| simulation restart | trackers reset with the engine session; sources go `stale`/`offline` and come back without restart |
| perception restart | registration and persisted settings restored at start (settings re-read from the Gateway) |

## 5. Camera and inference state machine

Connection (`sources.py`): `registered` (nothing captured yet) → `connecting` → `online`; `stale` when no frame
arrived for `max(5 s, 3 × expected period)`; `offline` / `error` (with the error text); `unavailable` (onboard camera
whose robot is not in the world); `disabled` is **derived** from the source being switched off, never stored, so a
re-enabled source cannot remain "disabled" (Bug 03 regression test: `test_disable_then_enable_returns_online_not_disabled` in `vision/tests/test_camera_management.py`).

Inference (`perception.py: inference_state`): `disabled` (setting off, no demand), `starting` (wanted, no frame yet
inferred since it was requested), `running` (a frame was inferred recently since the request), `paused` (source not
online, or budget exhausted — reason given), `failed` (model error). An operator disabling inference changes only
this state; the connection state and the raw video continue.

Frontend rules (`cameraState.ts`): boxes are drawn only for frames whose header says `inference.ran`; a frame older
than its stale limit is dimmed with grey dashed boxes and an "ÚLTIMO QUADRO HÁ X s" badge; FPS is shown only when
fresh; the inference button shows a pending state until the service reports the new state (`settled()`).

## 6. Raw-video and processed-video contracts

`WS /ws/v1/perception?source_id=…|robot_id=…&quality=auto|low|medium|high&fps=…&inference=on|off` — binary frames
`uint32 LE header length + JSON header + JPEG`. Header fields added in this phase: `label`, `mode`
(`inference | preview | probe`), `inference {enabled, state, ran, scheduled_fps, …}`, `connection_status`,
`published_wall`, `jpeg_width/height`, `replayed`, `replay_age_s`. A raw frame has `inference.ran = false` and no
detections; it is never published as a `vision_msgs/Detection2DArray`. `inference=on` on a viewer is an on-demand
request (tier "viewed") and ends with the connection. REST additions: `GET /api/v1/perception/sources[/{id}]` (all
state fields of §28 of the specification), `POST …/sources/{id}/settings` (admin; `version` = persisted settings
pushed by the Gateway, otherwise a runtime override, `reset: true` clears it), `GET …/sources/{id}/thumbnail.jpg`,
`GET …/coverage`, `GET …/profiles`. Gateway: `PUT /api/v1/config/sources/{id}/settings` (permission
`perception.config`, optimistic `version`, audited as `source_settings`, pushed to perception). Contracts:
`shared/schemas/perception.openapi.json` (new, generated by `vision/scripts/export_openapi.py`, drift-tested),
`shared/schemas/gateway.openapi.json`, `web/digital-twin/src/ops/cameraState.ts`; protocol table in
`COMMUNICATION_PROTOCOL.md`.

## 7. AMR frontend compatibility corrections

`VisionView.ts` opens the stream with `&quality=auto&inference=on` (on-demand inference even under the `low`
profile), draws boxes only from inferred frames with track id and confidence, distinguishes "VÍDEO SEM INFERÊNCIA",
shows the connection and inference states from the frame header, subtracts the replay age from the received time
and exposes what it drew as data attributes (`data-frame-robot`, `data-ran`, `data-detections`, `data-labels`) for
the browser tests. The same YOLO26n detections are visible for each AMR in the 3D twin and in the console.

## 8. Inference scheduling strategy and performance profiles

Budget = model frames per second over all sources (one GPU model, one executor). Demands are grouped by tier:
operational (inference + occupancy, feeds the occupancy map), viewed (a tile or the 3D panel asked for inference),
background (inference on, occupancy off, nobody watching). Tiers are served in order; inside a tier the budget is
water-filled fairly; a source that would get less than `min_fps` is paused with a reason rather than starved. The
render gate serves operational captures first but ages waiters (1.5 s) so previews are never starved.

| Profile | Budget | Defaults | Use |
|---|---|---|---|
| `low` | 8 FPS | CAM-06 inference 4 FPS; everything else raw video, inference on demand | weak hosts, demos with navigation load |
| `standard` (default) | 16 FPS | CAM-06 5 FPS + 3 onboard × 3 FPS continuous; other fixed cameras on demand | normal operation |
| `full` | 24 FPS | all 11 cameras continuous (fixed 2 FPS, onboard 3 FPS, CAM-06 4 FPS) | coverage-maximum runs |

Selection: `infrastructure/atlas.sh perception [low|standard|full]`, `ATLAS_PERCEPTION_PROFILE`, or
`--profile`. Per-camera settings (inference on/off, inference FPS 0.2–15, occupancy, preview quality and FPS, image
size, confidence threshold) are persisted per camera in the Gateway (`camera_sources.settings`, versioned and
audited) and survive restarts of both services.

## 9. Camera coverage analysis

Method (`vision/atlas_vision/coverage_map.py`, report `vision/scripts/coverage_report.py`, output
`evidence/phase15/coverage/report/`): 1 m grid of the free floor of the building (12 394 cells, heightmap < 0.15 m).
A cell is **geometrically visible** to a camera when its floor point is in the image, within range and has line of
sight to 0.3 m above the floor (racks 7.3 m, walls, docks occlude). It is **effectively covered** when, in addition,
a nominal 0.5 m object there has its contact point in the image, ≥ 10 px at the 960 px inference size, distance ≤
35 m (the validated projection envelope, not increased) and projected σ ≤ 1.2 m. The 3D overlay ("Cobertura das
câmeras" toggle in the twin) draws both classes in different colours with camera markers, directions, footprints,
overlaps and the onboard footprints, and labels geometric visibility as not guaranteeing detection.

Findings before the change: CAM-04 had **0** effectively covered cells and CAM-05 **24** (pitched 0.32/0.29 rad,
they looked over the floor into the racks); CAM-06 and CAM-07 had 8.5 m / 6.2 m near-field blind spots that hid
the spine segments where 4 of the 5 missed events of Phase 13 stood.

Changes (existing eight cameras only, no new position; pitch and look-at point in
`src/atlas_scene/compiler/campus_navigation.mjs`, scene recompiled, campus graph hash regenerated, calibration
derived from the scene as before):

| Camera | Pitch (rad) | Near-field blind (m) | Effective cells | Geometric cells |
|---|---|---|---|---|
| CAM-04 | 0.317 → 0.65 | 9.34 → 4.58 | 0 → 252 | 0 → 412 |
| CAM-05 | 0.287 → 0.65 | 9.91 → 4.58 | 24 → 367 | 26 → 557 |
| CAM-06 | 0.418 → 0.60 | 8.47 → 5.74 | 440 → 570 | 1182 → 1220 |
| CAM-07 | 0.459 → 0.56 | 6.23 → 5.02 | 486 → 543 | 826 → 841 |

Floor coverage: geometric 28.7 % → **36.4 %**, effective 14.6 % → **20.9 %** (no overlap between fixed cameras).
Corridor zones (148): 12 fully monitored (≥ 90 % of cells effective), 28 partially, **108 unmonitored** (the rack
aisles: occluded by 7.3 m racks from every fixed mount). Annotated blockage events of both evaluation sets (48):
geometric 45 → 47, effective 33 → 38. CAM-02 keeps only 39 effective cells (candidate for a future re-aim; not
changed because no evaluated event lies in its field). Selection criterion: effective floor cells and effective
coverage of the 24 **original** event positions, computed geometrically (no detector run); the independent set below
was not used to select anything.

## 10. Blockage-event evaluation

`vision/scripts/evaluate_blockage_events.py` unchanged (same definitions: detection window `[start − 0.5 s, end]`,
same or adjacent segment of the same corridor, a BLOCKED interval matching no event is a false operational alert;
same occupancy configuration, checkpoint, 960 px, confidence 0.35, CUDA). Four rendered sets, 12 sessions × 90 steps
× 2 cameras (CAM-06, CAM-07) each:

| Set | Scene | Events | Detected | Recall | Strict | Precision | F1 | False alerts | Static episodes | Latency p50 / max (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| original (seed 9001), Phase 13 | before | 24 | 19 | **0.79** | 0.77 | 1.00 | 0.88 | 0 | 23/28 | 4.42 / 4.42 |
| original (seed 9001), re-rendered | after | 24 | 22 | **0.92** | 0.91 | 1.00 | 0.96 | 0 | 26/28 | 4.42 / 4.42 |
| independent (seed 9101) | before | 24 | 22 | 0.92 | 0.91 | 0.96 | 0.94 | 1 | 23/25 | 4.42 / 4.42 |
| independent (seed 9101) | after | 24 | **24** | **1.00** | 1.00 | 0.92 | 0.96 | 2 | 24/25 | 4.42 / 6.46 |

The original set was re-rendered with the same seed and event population on the new scene (events identical: same
ids, zones, kinds and times). The independent set uses another seed with the event zones pinned
(`generate_fixed_dataset.py --event-zones`) so that both scenes are scored on the same events.

Target ≥ 90 %: **met on both sets** (0.92 original, 1.00 independent).

Missed events (exact):

| Set | Event | Zone | Kind | Interval (s) | Reason |
|---|---|---|---|---|---|
| original, after | `s008_e0` | spine_east#01 | box | 69.48–81.38 | visible to CAM-06 and CAM-07 (35 frames each) but beyond the 35 m validated projection range from both mounts |
| original, after | `s010_e0` | dock_aisle#03 | cone | 120.90–141.98 | not visible in any frame (occluded) |
| original, before | `s004_e1`, `s006_e1`, `s007_e1`, `s010_e0`, `s008_e0` | spine_east#03, dock_aisle#03, spine_east#03, dock_aisle#03, spine_east#01 | pallet, cone, pallet, cone, box | — | first four not visible in any frame (near-field blind spot / occlusion), `s008_e0` as above |
| independent, before | `s000_e0`, `s000_e1` | spine_east#03 | pallet, cone | 143.0–155.58, 144.02–163.74 | not visible in any frame (CAM-06 near-field blind spot) |

False operational alerts (exact, reported, not excluded):

| Set | Session | Zone | Interval (s) | Cause |
|---|---|---|---|---|
| independent, before and after | 3 | front_passage_w#02 | 138.10–141.16 (after: 137.76–141.16), open at the end of the session | pallet confirmed BLOCKED in the last 3 s of the session, no scripted event there |
| independent, after | 5 | receiving_01 | 91.36–117.54, open at the end | a real cone of the session (`obstacle_0007`, world (−43.74, −44.75), 1 039 px in CAM-07) standing on the RECEBIMENTO station, which the re-aimed CAM-07 now sees. It is a correct detection of a physical object, but the ground truth scripts events only in corridor zones, so under the unchanged definition it is a false operational alert |

Reports: `vision/runs/results/2026-12-06_001/reports/blockage_events_sequences_fixed{,_reaim,_indep_baseline,_indep_reaim}_cuda.json`;
generation logs `evidence/phase15/coverage/{gen,eval}_*.log`.

## 11. Start orders

Tool: `vision/scripts/check_startup_orders.py` (drives `infrastructure/atlas.sh` and a standalone Gateway node,
stops only its own process groups). Result: `evidence/phase15/startup_orders.json` (final result per order and the
run it comes from); every earlier attempt is archived next to it.

| Order | Scenario | Catalogue (11 expected) | Duplicates | Onboard online after registration | Other checks |
|---|---|---|---|---|---|
| C | perception before Gateway and fleet | consistent; 8 + 3 + 2 registered while `gateway_sync: unreachable` | no | 0.1 s | fleet ready 100.6 s after the runtime start |
| A | Gateway + simulation → perception → frontend | consistent | no | 4.1 s | — |
| B | simulation → Gateway (killed after launch, restarted 30 s later as a standalone node) → perception | consistent | no | 4.1 s | Gateway really down (no process left, port free); ready 8.2 s after restart, fleet ready 46.1 s |
| D | Gateway restarts, perception stays up | consistent during the outage (`unreachable` after 2 s) and after | no | 4.1 s | fleet ready 6.1 s after restart |
| E | simulation + Gateway restart, viewers stay connected | consistent | no | 0.1 s | two WebSockets kept open (CAM-06, AMR-01): never closed; first frame 11.9 s / 11.5 s after the restart; 274 / 168 inferred frames in the next 30 s |
| F | perception restarts during three missions | consistent | no | 4.2 s | 3/3 missions `succeeded` (219.8 s) |

Defects found by these runs, all fixed and re-run:

1. Camera worker never connected when perception started first (order C) — §1.
2. Order F, first run: amr_02 and amr_03 waited 10 minutes at the two junctions of the spines with the north cross
   aisle, each holding the junction the other needed. Cause (`world/traffic.py`, Phase 8 code, unrelated to cameras):
   a corridor hold kept the blocker recorded when it began (amr_01, which had since passed), so the existing
   mutual-hold rule ("the older mission goes") never matched. Holds now follow their current blocker (and update the
   mission's `blocking_robot`), and a robot released or dispatched in a round still occupies its junction for that
   round. Regression test `test_mutual_hold_at_adjacent_junctions_is_resolved_with_a_current_blocker`; F re-run:
   3/3 succeeded. The browser test J (§12) then hit a three-robot cycle on the same aisle (amr_01 → amr_03 → amr_02
   → amr_01, all `waiting`); the rule now follows the chain of holds and lets the oldest mission of any cycle go
   (`test_three_robot_hold_cycle_on_the_cross_aisle_lets_the_oldest_mission_go`). Held robots outside a cycle still
   wait without a time limit (a waiting alert is raised after 90 s); only driving robots are ever `blocked`.
3. Test-tool defects (not product defects): the standalone Gateway lacked the operations database settings, and
   SIGINT alone did not stop a Gateway with open WebSockets (the first B run therefore never had a Gateway outage).

## 12. Test results

Unit and contract tests (all passing when last run): `vision/tests/test_camera_management.py` (39 new: catalogue of
11, `--sources` pinning, discovery and reconciliation, start orders, Bug 03 regression, stale frames, settings
validation and precedence, profiles, scheduler tiers and fairness, render-gate aging, OpenAPI drift, TS contract
fields), `vision/tests/test_perception_pieces.py`, `web/digital-twin/test/cameras.test.ts` (9 new),
`src/digital_twin_gateway/test/test_ops.py` (settings PUT: validation, versioning, audit, push to perception; a
silent camera never frees its zones) and `test_traffic.py` (28, including the two hold-cycle regressions).

Browser tests on the live stack (real YOLO26n inference, objects placed through the Gateway API, nothing mocked;
screenshots and JSON in `evidence/phase15/e2e/`):

| Test | Result |
|---|---|
| A — 11 cameras registered (8 fixed, 3 onboard) | passed (`01`) |
| B — each fixed camera: video, state, real pallet detection, projection within 2.5 m | passed, 8/8 (`02`–`09`) |
| C, D, E — onboard YOLO26n overlay in the 3D twin for AMR-01/02/03 | passed (`10`–`12`) |
| F — camera switching, no stale or mismatched frame | passed (`13`) |
| G — inference off/on: raw video, labels, backend state, other cameras unaffected | passed (`14`, `15`) |
| H — 2×2 grid with fixed and onboard cameras, narrow viewport | passed (`16`) |
| I — settings saved, whole application restarted, 11 cameras, no duplicates, settings restored | passed |
| Coverage overlay (geometric vs effective) | passed (`17`) |
| J — three graph missions with inference active, onboard view follows AMR-01 | passed after the hold-cycle fix (§11); the lens check accounts for the twin's render lag (the headless page renders at 1–2 FPS and draws a state several simulated seconds old while robots drive) |
| K — pallets in front of CAM-06 → BLOCKED → visual restriction → route revision → Nav2 (perception mode `visual`) | the last run reached the visual replan (`18`, `18b`); final verdict in `evidence/phase15/e2e_part2.log` |
| L — CAM-06 failure and restoration | not run (stopped at the user's request after K) |

Two earlier K runs failed for test-design reasons, kept here because they show real behaviour: after J the robot's
route no longer used a spine (nothing to replan), and in the default `combined` mode the engine's known obstacle
closed the lane before the cameras confirmed it (revision source `SIMULATION_OBSTACLE`).

## 13. Performance

The workload tool `vision/scripts/measure_camera_workloads.py` (A–F: CPU, GPU, RAM, per-source FPS and latency,
model queue, RTF, Gateway latency) was written but **not run** in this phase. The profile budgets of §8 are design
values derived from the Phase 13 measurement (3 onboard cameras at 3 FPS + CAM-06 at 5 FPS on the GTX 1650, RTF
0.78, CPU ≈ 90 %). No claim is made that all eleven cameras sustain any rate under the `full` profile. Observed
during the browser runs (not a benchmark): RTF 0.70–0.74 with the console and the 3D twin open; onboard inference
1.3 FPS in the twin panel while three AMRs drove.

## 14. Known limitations

- Rack aisles: 108 of 148 corridor zones have no effective fixed-camera coverage (7.3 m racks); CAM-02 covers only
  39 effective cells. Additional or re-placed cameras would be needed; not done (only existing poses were changed).
- Independent evaluation set: 2 false operational alerts (§10), one of them a correct detection of a real cone
  outside the ground-truth event zones.
- Missed event `s008_e0` (beyond the 35 m validated range) and `s010_e0` (occluded) on the original set.
- Performance profiles not re-measured (§13); browser test L not run; the 30-step operations E2E was not re-run
  on the final code.
- Coordinator: held robots outside a cycle wait without a time limit (alert after 90 s).
- Everything is simulated: no physical camera, stream or robot.
