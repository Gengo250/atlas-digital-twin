# Perception and cameras

The perception subsystem turns rendered (or physical) camera images into evidence the operation can use. It owns
the camera catalogue (eight fixed industrial cameras, three onboard AMR cameras, optional file/USB/stream sources),
the production of frames, YOLO26n detection, ByteTrack tracking, projection of detections onto the floor and per-zone
camera coverage. It lives in the perception service ([`vision/`](../../vision/), FastAPI on `127.0.0.1:8100`) and in
the headless camera render worker ([`web/digital-twin/camera.html`](../../web/digital-twin/camera.html)). It does
**not** own occupancy, restrictions or motion: the Gateway fuses observations into zone states and graph closures,
and Nav2 plus the engine's safety logic stay in charge of motion. With the service stopped, the twin runs exactly as
without it.

```mermaid
flowchart TD
  subgraph input["Frames"]
    GW["Gateway world state<br/>WS /ws/v1/world"] --> RW["Render worker<br/>camera.html in Chromium"]
    PHY["file / usb / rtsp / http"]
  end
  subgraph svc["Perception service"]
    SRC["Sources<br/>sim_fixed · sim_onboard · physical"] --> SCH{"Scheduler mode"}
    SCH -->|"inference"| DET["YOLO26n (one shared model)<br/>+ ByteTrack per source"]
    SCH -->|"preview / probe"| RAW["Raw JPEG to viewers"]
    DET --> PRJ["Ground projection x, y, σ<br/>+ zone coverage"]
  end
  subgraph gw["Gateway"]
    OCC["OccupancyManager<br/>fusion + hysteresis"] -->|"BLOCKED objects"| RST["RestrictionRegistry<br/>VISUAL_OCCUPANCY"]
    RST -->|"effective(mode)"| CRD["Coordinator<br/>bounded replan → Nav2 goal"]
  end
  RW -->|"RGB + camera header"| SRC
  PHY --> SRC
  PRJ -->|"POST observations"| OCC
  DET --> OUT["WS /ws/v1/perception (JPEG + detections)<br/>optional ROS Image · Detection2DArray"]
```

## Camera catalogue

Every camera of [`vision/configs/sources.yaml`](../../vision/configs/sources.yaml) is **registered** at start,
whatever the command line says, without waiting for the Gateway or the fleet. Registration is not activation: what
runs on each camera (inference, rate, occupancy contribution, preview quality) is a separate per-camera setting.

| Id | Label | Kind | Capture | Detector input |
|---|---|---|---|---|
| `fixed:cam_01` … `fixed:cam_08` | CAM-01 Armazenagem N-O, CAM-02 Armazenagem N-L, CAM-03 Produção, CAM-04 Armazenagem S-O, CAM-05 Armazenagem S-L, CAM-06 Hall central, CAM-07 Expedição O, CAM-08 Expedição L | `sim_fixed` | 1280×720, 5 FPS target | 960 px |
| `onboard:amr_01` … `onboard:amr_03` | AMR-0n · Câmera embarcada | `sim_onboard` | 640×480, 3 FPS target | 640 px |
| `file:sample`, `usb:0` (examples, disabled) | recorded video, local camera | `file`, `usb` | native | 640 px |

Fixed camera poses are part of the authoritative scene
([`campus_navigation.mjs`](../../src/atlas_scene/compiler/campus_navigation.mjs)); `sources.yaml` only holds ids,
labels and capture sizes. Onboard cameras use the URDF mount `base_link → camera_optical_frame` (75° horizontal FOV),
exported to `web/digital-twin/public/robots/amr.cameras.json`. Physical sources (`file`, `usb`, `rtsp`, `http`) are
read with OpenCV in their own thread (newest frame only, reconnect backoff 1 s → 30 s); operators add them through the
Gateway catalogue (group `external`), and stream credentials are redacted from every API answer.

## How frames are produced: the render worker

The lite engine has no renderer, so the perception service starts its own: a Playwright Chromium process loading
`camera.html` ([`src/camera/`](../../web/digital-twin/src/camera/)). It reuses the twin's own drawing code
(`InstancedRenderer` with the ATLAS shaders, `buildStatic`, `LiveScene`, the rigs and `cameraPoses`), so there is no
second scene implementation. Per job it renders off screen an antialiased **RGB pass** and, on request, an
**instance-ID pass** of the same camera and geometry (flat per-instance codes, no antialiasing) used only for dataset
ground truth. Only physical things are drawn (no safety fields, routes, labels or HUD; the capturing robot's own body
is hidden). Each reply carries the exact pinhole camera of that frame, the simulation time and world sequence it
shows, and the engine session; that header is the calibration of simulated cameras.

Two modes: **jobs** (render exactly the state supplied: dataset generation, scenarios) and **LIVE** (render the
newest Gateway world state; refused, with no image, when that state is not online or the engine's scene hash
differs from the loaded scene). A missing or failed worker raises; there is never a substitute stream.

Browser modes (`--browser`, RGB + ID frame at 640×480): `nvidia`, the first choice of `auto` (headless, ANGLE over
EGL on the NVIDIA driver, ≈ 19 ms, leaves the display GPU to the twin page); `gpu` (minimised window on the display
GPU, ≈ 40 ms on Intel UHD); `headless` (SwiftShader on the CPU, ≈ 375 ms, too slow for live use). Identical states
rendered on the Intel UHD and the GTX 1650 differ by 0.04 grey levels on average, with identical ID passes.

The worker is a single process that renders sequentially. Requests go through a `PriorityGate`: fixed-camera
inference captures first, then onboard captures and previews, then probes, with **aging** (one level per 1.5 s
waited) so nothing starves. The page retries the scene fetch with back-off and reloads itself on channel close,
five consecutive scene mismatches or boot failure; the supervisor restarts a dead browser and replaces one alive
but unconnected for 90 s (`WORKER_STALL_S`).

## Source discovery lifecycle

`Catalogue` in [`serve_perception.py`](../../vision/scripts/serve_perception.py) reconciles every 3 s
(`SYNC_PERIOD_S`) with two Gateway endpoints, never blocking the service.

```mermaid
sequenceDiagram
  participant P as Perception service
  participant G as Gateway
  participant W as Render worker
  P->>P: register all cameras of sources.yaml
  P->>W: launch Chromium (camera.html)
  W->>G: fetch scene (retried with back-off)
  loop every 3 s
    P->>G: GET /api/v1/world (which AMRs exist)
    P->>G: GET /api/v1/config/sources (labels, active, settings)
    G-->>P: robots present, persisted settings
    P->>P: register discovered AMRs, apply settings, retire removed sources
  end
  P->>W: capture job (camera_id or robot_id)
  W-->>P: RGB frame + camera header
```

| Event | Behaviour |
|---|---|
| Perception starts, Gateway down | catalogue registered; `gateway_sync: unreachable`; onboard cameras `unavailable` (no alert); fixed cameras render once the Gateway serves the scene |
| AMR appears in the world state | onboard camera `connecting` → `online` within one sync period; an unknown id is registered with origin `discovered` (idempotent) |
| AMR absent from the world state | `unavailable` with a reason; inference paused, not failed; no `camera_disconnected` alert |
| Gateway source removed / deactivated | retired (loop stopped, viewers closed with 1001) / `disabled` |
| Gateway or perception restart | catalogue unchanged / re-registered; persisted settings re-applied on the next sync |
| Simulation restart | trackers reset with the engine session; sources go `stale`/`offline` and recover without restart |

`--sources` only **pins the inference set** (development, scenario runs; settings origin `cli`); `--robots`
filters onboard cameras (`--robots none` for runs without a fleet).

## Camera and inference states

Each source has three independent fields. Keeping them separate is deliberate: an earlier version stored one
`state` field and a stored `disabled` survived re-activation, so a running camera showed as disabled.

**Connection** ([`sources.py`](../../vision/atlas_vision/sources.py) `SourceStatus`):

| State | Meaning |
|---|---|
| `registered` | nothing captured yet |
| `connecting` | first capture requested (or render worker still starting, within a 30 s grace) |
| `online` | frames arriving |
| `stale` | no frame for `max(5 s, 3 × expected period)` (derived on read) |
| `offline` / `error` | worker not connected, stream lost, render error (with the error text); raises `camera_disconnected` in the Gateway |
| `unavailable` | onboard camera whose robot is not in the world state |
| `disabled` | the source itself is switched off; **derived** from `spec.enabled`, never stored |

**Inference** (`Perception.inference_state`):

| State | Meaning |
|---|---|
| `disabled` | inference not wanted (setting off and no viewer demand), source off, or perception disabled globally |
| `starting` | wanted, no frame inferred since the request |
| `running` | a frame was inferred recently, after the request |
| `paused` | wanted but the source is not online, or the profile budget gave it nothing (reason given) |
| `failed` | model error (CUDA, corrupted checkpoint); retried |

**Mode** (re-evaluated by the scheduler every 0.5 s): `inference` (wanted and granted a rate), `preview` (someone
watches, no inference: raw frames at the viewer's quality and rate), `probe` (registered, unwatched: one small
frame every 10 s for the connection state and the catalogue thumbnail), `idle` (source off). An operator disabling
inference changes only the inference state; connection and raw video continue.

## Inference scheduling and performance profiles

One YOLO26n instance serves every source, one inference at a time in a worker thread, one frame in flight per
source. A frame that waited longer than `max_frame_age_s` (1.0 s) for the model is dropped (`dropped_stale`), never
queued. Each source runs on a fixed cadence: the next frame starts one period after the previous one *started*, so a
slow frame is made up by a shorter wait, never by a burst.

The profile sets a total budget (model frames per second over all sources). `allocate()` in
[`camera_control.py`](../../vision/atlas_vision/camera_control.py) serves demands by tier, water-filling fairly
inside a tier; a source whose share would fall below `min_fps` (0.5) is **paused with a reason** rather than slowed
to a rate the tracker cannot follow.

| Tier | Who |
|---|---|
| 0 operational | inference enabled **and** occupancy on (feeds the Gateway) |
| 1 viewed | a viewer asked for inference (`inference=on`), or an enabled source someone watches |
| 2 background | inference enabled, no occupancy, nobody watching |

| Profile | Budget | Defaults |
|---|---|---|
| `low` | 8 FPS | CAM-06 inference 4 FPS; everything else raw video, inference on demand |
| `standard` (default) | 16 FPS | CAM-06 5 FPS + three onboard cameras 3 FPS; other fixed cameras on demand |
| `full` | 24 FPS | every camera continuous (fixed 2 FPS, CAM-06 4 FPS, onboard 3 FPS) |

Effective settings per camera = profile defaults (by kind, then id) ← settings persisted in the Gateway
(`PUT /api/v1/config/sources/{id}/settings`, permission `perception.config`, versioned, audited, pushed to the
service) ← runtime override (← `--sources` pin): `inference_enabled`, `inference_fps` (0.2–15), `occupancy`,
`preview_quality`, `preview_fps`, `image_size` (480–1280), `confidence_threshold` (0.05–0.95).

## Detection and tracking

- **Detector** (`Detector` in [`perception.py`](../../vision/atlas_vision/perception.py)): Ultralytics YOLO26n,
  classes `0 person, 1 forklift, 2 amr, 3 pallet, 4 box, 5 cone` (one mapping everywhere:
  [`configs/dataset.yaml`](../../vision/configs/dataset.yaml); a checkpoint with other classes is refused). Confidence
  0.35, NMS IoU 0.7, `device: auto`. The model is queried down to 0.1 so ByteTrack can use low-score detections;
  those below 0.35 are kept only when they continue a confirmed track. Checkpoints are activated through the Gateway
  model registry (SHA-256 checked, rollback available).
- **Tracking** ([`tracking.py`](../../vision/atlas_vision/tracking.py)): Ultralytics `BYTETracker` per source and
  session; ids `<source>:<session>:<n>` are never shared between cameras (cross-camera association happens in the
  world frame, in the Gateway). Tracks are `tentative` → `confirmed` after 2 hits, kept 3 s while lost; the class is
  the majority vote of the track's detections. Frames must arrive in order; a new engine session resets the tracker
  (simulation time restarts at zero); a disconnected source marks every track lost.

## Ground projection with uncertainty

[`projection.py`](../../vision/atlas_vision/projection.py) intersects the bottom-centre of each box (the visible
ground contact) with the floor through the calibrated camera, then moves half a class footprint further along the
viewing ray to estimate the object centre. σ is propagated numerically from the pixel uncertainty of the contact
point (vertical 2 px + 4 % of box height, horizontal 2 px + 10 % of box width) plus the class half-depth. An
observation is refused with a reason rather than guessed:

| Reason | When |
|---|---|
| `calibration_invalid` | no valid calibration (physical source without one, or renderer camera differing from the stored calibration by > 2 px) |
| `truncated` | box touches the bottom image border |
| `occluded` | contact point inside the box of a nearer detection |
| `no_ground` | contact ray at or above the horizon |
| `out_of_range` | beyond 35 m (fixed and physical) or 15 m (onboard) |
| `uncertain` | σ above 1.2 m (fixed and physical) or 1.0 m (onboard) |
| `outside_area` | outside the monitored area, when one is configured |

Simulated cameras are calibrated by the frame header. Physical cameras need a versioned record in
`vision/calibrations/<source>/` from [`calibrate_camera.py`](../../vision/scripts/calibrate_camera.py) (checkerboard
intrinsics, `solvePnP` floor pose; RMS ≤ 1 px, floor reprojection ≤ 3 px); without one they give detections only.

## Coverage and blind spots

Coverage is what makes absence evidence. [`coverage.py`](../../vision/atlas_vision/coverage.py) computes, per
frame, the fraction of each zone's sample points the camera sees: in front of it, inside the image (3 % margin),
within range, and with line of sight to 0.3 m above the floor over the 2.5D height map of
[`atlas_scene/visibility.py`](../../src/atlas_scene/atlas_scene/visibility.py) (racks treated as solid to 7.3 m,
walls, overhead bands for beams and mezzanines). Fixed cameras compute it once per calibration version; onboard
cameras per frame. Dynamic occluders are not part of it; the Gateway handles them (occlusion guard below).

Zones come from [`atlas_scene/zones.py`](../../src/atlas_scene/atlas_scene/zones.py): every navigation corridor,
split into ≤ 12 m segments (`<corridor>#NN`), plus a 1.5 m disc around every station, 164 zones in all (148 corridor
zones, 16 stations).

[`coverage_map.py`](../../vision/atlas_vision/coverage_map.py) is the planning view (1 m floor grid,
`GET /api/v1/perception/coverage`, the "Cobertura das câmeras" overlay in the 3D twin). It separates **geometric**
visibility from **effective** coverage (a nominal 0.5 m object also ≥ 10 px at 960 px, within 35 m, σ ≤ 1.2 m). The
fixed cameras see 36.4 % of the floor geometrically, 20.9 % effectively; of 148 corridor zones, 12 are fully
monitored, 28 partially, 108 not at all (rack aisles behind 7.3 m racks). CAM-04 to CAM-07 were re-aimed (steeper
pitch): they looked over the floor into the racks, and their near-field blind spots hid most missed blockage events.

## From observations to occupancy

Per inferred frame with `occupancy` on, the service posts a batch (source, engine session, frame sequence, simulation
and capture times, model and calibration versions, coverage per zone, tracked observations with σ) to
`POST /api/v1/perception/observations`: service token, off the frame loop, one request in flight per source (a batch
finding one in flight is counted `dropped_busy`, never queued). Every 2 s it also posts the status of every source.

`OccupancyManager` ([`world/occupancy.py`](../../src/digital_twin_gateway/digital_twin_gateway/world/occupancy.py))
reads only what cameras observed (plus robot poses from ROS telemetry, to attribute AMR detections). Its clock is
simulation time. It is evaluated by the fleet coordinator every 0.5 s.

- **Fusion**: an observation is accepted with σ ≤ 1.2 m and confidence ≥ 0.3. A track keeps its fused object; a new
  track joins an object of the same class within `max(1.2 m, 2σ)`, else starts one. Positions are fused by inverse
  variance with a forgetting factor; the association kind (`single_source` / `multi_source`) is reported.
- **Confirmation**: ≥ 3 observations, mean confidence ≥ 0.4, over ≥ 1 s.
- **Attribution**: an `amr` object within `max(1.2 m, 2σ)` of a fleet robot is that robot and never occupies zones;
  an unattributed one is logged as an inconsistency.

| Zone state | Rule (defaults) |
|---|---|
| UNKNOWN | never covered by any source |
| STALE | covered before, no source with coverage ≥ 0.3 for `observation_expiry_s` (3 s) |
| FREE | covered, no confirmed object, and cleared for `clearance_confirm_s` (3 s) |
| OCCUPIED | a confirmed object inside (moving person, forklift, unattributed AMR) |
| TEMPORARILY_BLOCKED | person/forklift stationary (< 0.15 m/s) ≥ 8 s; informational, no graph effect |
| BLOCKED | pallet/box/cone present ≥ `blockage_confirm_s` (4 s), or person/forklift stationary ≥ 45 s |

Hysteresis rules, all in code:

- A missing detection never frees a zone. An object is dropped only when a source **covering** its zone saw no
  matching observation for `track_expiry_s` (2.5 s; ×2.5 for a static object holding a zone BLOCKED), and the zone
  then needs 3 s of observed absence before it returns to FREE.
- Without coverage, a confirmed object stays (the zone shows STALE or keeps BLOCKED) until `restriction_expiry_s`
  (120 s), then expires with an `occupancy_expired` event instead of blocking forever. A BLOCKED → STALE transition
  leaves the `persistent_visual_obstacle` alert open.
- **Occlusion guard**: a blocking static object with a person, forklift or robot within `occlusion_guard_m` (2 m)
  counts as not covered, because that neighbour may stand between it and the camera. Without this a worker
  repeatedly hid a pallet long enough to release its restriction while the pallet was still there.
- Partial coverage: a zone counts as observed from 30 % on, so FREE may describe only the visible part. Each zone
  reports `coverage` (largest fraction one current source sees) and `partial_coverage` below 0.9; the state rules do
  not use it, the operations console lists such zones.

## From occupancy to restrictions and replanning

Objects holding a zone BLOCKED become **virtual obstacles**: a square of the class footprint's longest side plus 2σ.
The campus router closes the lanes they leave narrower than the robot's required width, with the same rule it uses
for known engine obstacles (`MissionRouting.closures`). [`RestrictionRegistry`](../../src/digital_twin_gateway/digital_twin_gateway/world/restrictions.py)
records each closure with its source, reason, confidence, blocking objects, zones and times; a visual restriction is
refreshed while its object blocks and removed (`CLEARED`) when the object is dropped.

| Perception mode (`PUT /api/v1/perception/mode`) | Closing sources |
|---|---|
| `telemetry` | SIMULATION_OBSTACLE, MANUAL_RESTRICTION |
| `visual` | VISUAL_OCCUPANCY, MANUAL_RESTRICTION |
| `combined` (default) | SIMULATION_OBSTACLE, VISUAL_OCCUPANCY, MANUAL_RESTRICTION |

STATIC_MAP is already excluded when the graph is built; TEMPORARY_TRAFFIC is informational. `visual` mode exists to
evaluate the cameras alone: engine obstacles still exist physically and Nav2's sensors still see them.

A graph mission whose remaining route crosses a newly closed connection is replanned with reason
`visual_occupancy` (at most `max_replans` per mission, one per `replan_cooldown_s` = 5 s); with no route left the
mission is `blocked` naming the closing restrictions. Each replan emits `replan_timing` with the stages from first
observation to the accepted Nav2 goal. Route planning and replanning are described in [routing.md](routing.md).

Three invariants follow from this design. **BLOCKED closes lanes.** **FREE never authorises motion**: no camera
state opens anything; restrictions only close, and Nav2 plus the engine's safety logic remain the authority on
motion. **Absence of observation never clears a restriction**: only a covering camera seeing the zone empty (or
the 120 s expiry of an unobserved object) removes it.

## Video contracts

`WS /ws/v1/perception?source_id=<id>` (or `robot_id=<amr>`, the onboard camera)
`&quality=auto|low|medium|high&fps=<cap>&inference=on|off`. Each binary message is `uint32 LE header length + JSON
header + JPEG`: image and detections in one message, so boxes and pixels cannot disagree. Per viewer: a one-slot
queue (slow browsers get only the newest frame), its own quality (`low` 640 px, `medium` 960, `high` 1920 wide) and
rate cap. On connect the newest frame is replayed with `replayed: true` and `replay_age_s`. Unknown sources are
closed with 1008, missing `cameras.read` permission with 4401, retired sources with 1001.

| Header field | Meaning |
|---|---|
| `source_id`, `source_kind`, `robot_id`, `camera_id`, `label` | which camera |
| `mode` | `inference`, `preview` or `probe` |
| `frame_id`, `stamp`, `clock`, `world_sequence`, `engine_session` | frame identity; `clock` is `sim` for rendered frames, `wall` for physical ones |
| `inference {enabled, state, ran, scheduled_fps, tier, …}` | `ran` is true only when this frame went through the model |
| `detections[]` | `class_id`, `label`, `confidence`, `bbox_xyxy` (image pixels), `track_id`, `track_state`, `world {x, y, sigma_m, distance_m}` or `rejected` |
| `model`, `device`, `confidence_threshold`, `calibration`, `coverage_zones` | provenance |
| `connection_status`, `published_wall`, `timing_ms`, `fps`, `jpeg_width/height` | health and timing |

The **raw-video contract**: a frame with `inference.ran = false` has an empty detection list that means "not
analysed", never "nothing there"; it is not published as a `vision_msgs/Detection2DArray`. Clients draw boxes only
for `ran` frames; a frame older than its stale limit is dimmed with grey dashed boxes and an age badge
([`cameraState.ts`](../../web/digital-twin/src/ops/cameraState.ts)). In the 3D twin
([`VisionView.ts`](../../web/digital-twin/src/atlas/vision/VisionView.ts)) the VISÃO COMPUTACIONAL panel opens the
selected AMR's stream with `quality=auto&inference=on` and drops frames from another robot or with an older
`frame_id`.

ROS output (when `rclpy` is importable): `<ns>/camera/image_raw` (`rgb8`, best effort), `<ns>/camera/camera_info`,
`<ns>/perception/detections`, stamped with the frame's simulation time; `<ns>` is empty for `amr_01`, `/amr_02`,
`/amr_03` for the others, `/cameras/<camera_id>` for fixed cameras. The REST and WebSocket contract is generated
into [`shared/schemas/perception.openapi.json`](../../shared/schemas/perception.openapi.json) (drift-tested) and
summarised in [protocol.md](../reference/protocol.md); fault injection (`POST …/sources/{id}/fail|restore`) is
accepted only in development and scenario runs.

## Synthetic data and the model

Labels never come from a model. Ground truth comes from the instance-ID pass: for each instance code, the visible
pixels give the box (occluded parts and parts outside the image do not count); instances under 25 px or with a box
side under 4 px are recorded as `ignored`. A frame gate rejects nearly uniform frames (grey std < 8) and frames
repeating the previous one (stuck robot). Splits are by session, never by frame.
[`validate_dataset.py`](../../vision/scripts/validate_dataset.py) must pass before training: among others it
recomputes every label from the saved mask and checks near-duplicates and session leakage across splits.

| Dataset | Views | Train / val / test | Generator |
|---|---|---|---|
| `data/synthetic` | onboard cameras, 640×480 | 2080 / 440 / 480 (3000 frames, seed 42) | `generate_dataset.py` |
| `data/fixed_curated` | 8 fixed cameras, 1280×720 | 1152 / 186 / 232 (seed 4242, 30 sessions) | `generate_fixed_dataset.py` + `curate_fixed_dataset.py` |
| blockage sequences | CAM-06 / CAM-07 | 24 annotated events per set | `generate_fixed_dataset.py --events` |

| Model | Training | Test mAP50, all classes (fixed / onboard) |
|---|---|---|
| A: COCO-pretrained YOLO26n | none | unsupported (only `person`: 0.37 / 0.18) |
| B1: run `2026-11-14_001` | onboard data, 640 px, 60 epochs, FP32 on a GTX 1650 | 0.27 / 0.84 |
| **B2: run `2026-12-06_001` (active)** | B1 fine-tuned on fixed + onboard data, 960 px, 40 epochs | **0.81 / 0.83** |

Selection used validation splits only (B2 0.88 / 0.82 mAP50). Augmentations exclude geometry a fixed camera cannot
produce (no rotation, shear, perspective or vertical flip). An experiment with real images is prepared
([`real_dataset.py`](../../vision/scripts/real_dataset.py): capture, import of CVAT/Label Studio exports, session
split) but blocked: no physical camera or recordings exist.

### Why the 3D world colours must never change

The detector has only ever seen the twin's flat ATLAS shading, and at run time it sees frames from the very same
renderer. Materials, colours, textures and lighting of the 3D world are therefore part of the model's input
distribution: changing them silently invalidates the trained checkpoint, the dataset, the blockage-event results
and the effective-coverage estimates. Such a change would require regenerating and validating the datasets,
retraining, and re-running the evaluations. Web interface styling (console panels, tokens) is separate and may
change freely. For the same reason the model is not expected to transfer to real camera images without real data.

## Configuration and commands

| Setting | Where | Default |
|---|---|---|
| `model_path` | `vision/configs/inference.yaml` | `runs/results/2026-12-06_001/checkpoints/best.pt` (B2) |
| `confidence_threshold`, `max_frame_age_s`, `fixed/onboard_max_range_m` | idem | 0.35, 1.0 s, 35 / 15 m |
| `profile` | idem, `--profile`, `ATLAS_PERCEPTION_PROFILE` | `standard` |
| `nice`, `browser` | idem (`--browser`) | 10 (service and render worker), `auto` |
| `OMP_NUM_THREADS` | exported by `atlas.sh perception` (`ATLAS_PERCEPTION_OMP_THREADS`) | 2 |
| `OccupancyConfig` | Gateway, `TWIN_OPS_OCCUPANCY` (JSON overriding defaults) | values in the tables above |
| `perception_mode` | Gateway, `TWIN_OPS_PERCEPTION_MODE` or `PUT /api/v1/perception/mode` | `combined` |

Two settings encode measured lessons. `nice 10`: at normal priority, with three Nav2 stacks saturating the CPU,
Nav2's BT navigator missed its 40 ms action-acknowledgement deadline and aborted missions. `OMP_NUM_THREADS=2`:
PyTorch's OpenMP runtime busy-waits, and with one thread per core the service took 3.5 cores for four sources and
slowed the simulation to RTF 0.8; limiting it recovered about 1.5 cores.

```bash
infrastructure/atlas.sh perception standard          # service in the background (low | standard | full)
infrastructure/atlas.sh cameras                      # catalogue and state per camera
cd vision && uv sync                                 # from here on: ROS sourced, inside vision/
uv run python scripts/serve_perception.py --sources fixed:cam_06,onboard --robots all   # foreground, pinned set
uv run python scripts/generate_dataset.py --samples 3000 --robots all --seed 42
uv run python scripts/validate_dataset.py && uv run python scripts/train.py --config configs/train.yaml
uv run python scripts/evaluate.py --run latest       # reserved test split
uv run python scripts/evaluate_blockage_events.py --run 2026-12-06_001
uv run python -m pytest -q tests
```

The render worker loads `camera.html` from the built bundle (`npm run build` in `web/digital-twin`). Operator use:
[user-guide.md](../guides/user-guide.md); start-up problems: [troubleshooting.md](../guides/troubleshooting.md).

## Measured behaviour

Host: 8 logical CPUs, GTX 1650 4 GB. Evaluation details and acceptance runs: [validation.md](../validation.md).

| Measure | Result |
|---|---|
| Inference latency, batch 1, 640 px | 10.6 ms p50 GPU; 47 ms p50 CPU |
| Reference: one 720p fixed camera at 5 FPS, three AMRs idle | 4.99 FPS, capture → published 97 / 120 ms p50 / p95, RTF 1.00 |
| Three AMRs on missions, CAM-06 + 3 onboard cameras | 5.02 FPS fixed, 2.99–3.01 FPS onboard, RTF 0.78, host CPU ≈ 90 % |
| Observation → console client | p95 0.11–0.49 s (target ≤ 2 s) |
| Projection error (live) | pallets ≈ 0.1 m (σ 0.22 m); people median 0.13 m, p95 0.31 m |
| Blockage events (B2, re-aimed cameras) | recall 0.92 (original set), 1.00 (independent set); precision 1.00 / 0.92; latency p50 4.4 s simulated, including the 4 s dwell |
| Onboard recall by distance (B1 test split) | 0.93–0.97 up to 10 m; 0.58 beyond 15 m; 0.55 for objects < 32 px |
| Start orders (perception before / after Gateway, restarts) | 11 cameras, no duplicates in every order |

Known limitations:

- One render worker serialises every simulated camera and capture waits dominate frame time; a second worker is the
  next step for more sources. Profiles `low` and `full` are design values, not measured.
- 108 of 148 corridor zones (rack aisles) have no effective coverage; CAM-02 covers only 39 effective cells. Misses
  left: one object beyond the 35 m projection range, one occluded from every mount; the independent set had two
  false operational alerts (one a real cone on a station outside the scripted event zones).
- Small, distant and heavily occluded objects (visible fill < 35 %) are detected poorly; racked loads are not labelled.
- Raw ROS images (`rgb8`, best effort) drop to about half rate under full CPU load; detections and WebSocket do not.
- Synthetic only: no physical camera has been calibrated or evaluated; the real-data experiment is blocked.

## Source files

| Concept | Path |
|---|---|
| Service entry point, catalogue sync, worker supervisor, HTTP/WS API | [vision/scripts/serve_perception.py](../../vision/scripts/serve_perception.py) |
| Per-source loop, detector, modes, inference state, video contract | [vision/atlas_vision/perception.py](../../vision/atlas_vision/perception.py) |
| Sources and connection states; settings, profiles, scheduler | [sources.py](../../vision/atlas_vision/sources.py), [camera_control.py](../../vision/atlas_vision/camera_control.py) |
| Render channel, priority gate, browser modes; worker page | [render_worker.py](../../vision/atlas_vision/render_worker.py), [web/digital-twin/src/camera/](../../web/digital-twin/src/camera/) |
| Tracking, projection, calibration | [tracking.py](../../vision/atlas_vision/tracking.py), [projection.py](../../vision/atlas_vision/projection.py), [calibration.py](../../vision/atlas_vision/calibration.py) |
| Zone coverage (live) / coverage map (planning) | [coverage.py](../../vision/atlas_vision/coverage.py), [coverage_map.py](../../vision/atlas_vision/coverage_map.py) |
| Catalogue, profiles, datasets, training, evaluation | [vision/configs/](../../vision/configs/), [vision/scripts/](../../vision/scripts/), tests in [vision/tests/](../../vision/tests/) |
| Zones and line of sight | [src/atlas_scene/atlas_scene/zones.py](../../src/atlas_scene/atlas_scene/zones.py), [visibility.py](../../src/atlas_scene/atlas_scene/visibility.py) |
| Occupancy, restrictions | [world/occupancy.py](../../src/digital_twin_gateway/digital_twin_gateway/world/occupancy.py), [world/restrictions.py](../../src/digital_twin_gateway/digital_twin_gateway/world/restrictions.py) |
| Occupancy defaults, perception mode; ingest, alerts, closures wiring | [ops/settings.py](../../src/digital_twin_gateway/digital_twin_gateway/ops/settings.py), [ops/runtime.py](../../src/digital_twin_gateway/digital_twin_gateway/ops/runtime.py) |
| Camera settings API (Gateway) | [ops/api.py](../../src/digital_twin_gateway/digital_twin_gateway/ops/api.py), [ops/configstore.py](../../src/digital_twin_gateway/digital_twin_gateway/ops/configstore.py) |
| Console camera views; 3D twin panel and coverage overlay | [cameraState.ts](../../web/digital-twin/src/ops/cameraState.ts), [views/cameras.ts](../../web/digital-twin/src/ops/views/cameras.ts), [VisionView.ts](../../web/digital-twin/src/atlas/vision/VisionView.ts), [CoverageOverlay.ts](../../web/digital-twin/src/atlas/coverage/CoverageOverlay.ts) |

*Replaces: PHASE_7_MULTI_AMR_VISION.md (sections 2–6), PHASE_9_PERCEPTION_INTEGRATION.md,
PHASE_15_CAMERA_MANAGEMENT_AND_AMR_VISION_FIX.md, PHASE_13_STABILITY_VALIDATION.md (sections 3–4).*
