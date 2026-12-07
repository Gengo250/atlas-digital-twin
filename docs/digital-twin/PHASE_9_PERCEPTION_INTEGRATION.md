# Phase 9 — Perception integrated into operations

Camera observations become map occupancy, occupancy becomes graph restrictions, restrictions replan missions. The
chain is observable end to end and every stage keeps its source, model and calibration version.

```
video source ─► detector (YOLO26n) ─► ByteTrack ─► ground projection (σ) ─► coverage ─┐   perception service
                                                                                       ▼   (vision/, :8100)
             Gateway: OccupancyManager (fusion, zones, hysteresis) ─► RestrictionRegistry ─► coordinator replan ─► Nav2
                                         └─► events, alerts (with evidence), history (PostgreSQL), metrics
```

## Video sources (`vision/atlas_vision/sources.py`, `vision/configs/sources.yaml`)

| Kind | What | Clock |
|---|---|---|
| `sim_onboard` | each AMR's onboard camera, rendered by the camera worker from the live world state | simulation |
| `sim_fixed` | the scene's 8 industrial cameras (1280×720, detector at 960 px) | simulation |
| `file`, `usb`, `rtsp`, `http` | recorded video, local camera, network streams (OpenCV/FFmpeg, newest frame only, exponential reconnection) | wall |

A source never fabricates a frame; a frame older than `max_frame_age_s` is refused. Status (`connecting`, `online`,
`stale`, `offline`, `error`, `disabled`) is reported to the Gateway every 2 s; `offline`/`error` raise
`camera_disconnected`, `disabled` is an operator action. Credentials in stream URLs are never exposed (redacted in
every API answer). Fault injection (`/sources/{id}/fail|restore`, development and scenario runs only) makes a source
behave as a disconnected camera.

## Calibration (`vision/atlas_vision/calibration.py`, `scripts/calibrate_camera.py`)

- Simulated cameras: intrinsics and pose from the renderer, verified against the projection reported in each frame
  header (max difference 7·10⁻¹² px over 16 frames).
- Physical cameras: OpenCV checkerboard intrinsics + `solvePnP` floor pose from ≥ 6 surveyed points; acceptance RMS
  ≤ 1 px and floor reprojection ≤ 3 px, otherwise the record is saved `valid: false`. Versioned per source
  (`CalibrationStore`), registered in the Gateway (`/api/v1/config/sources/{id}/calibrations`). Tested on synthetic
  checkerboards only: **no physical camera was calibrated** (no hardware).
- Without a valid calibration a source produces detections but no world positions (`calibration_invalid` alert).

## Detection and tracking

- YOLO26n (Ultralytics), classes person, forklift, amr, pallet, box, cone; confidence threshold 0.35; GPU when
  available (`device: auto`). Model selection and registry: `PHASE_13_STABILITY_VALIDATION.md`.
- ByteTrack (Ultralytics `BYTETracker`) per source, ids `<source>:<session>:<n>`; the class of a track is the vote of
  its detections; a disconnected source resets its tracker.

## Ground projection with uncertainty (`vision/atlas_vision/projection.py`)

The bottom-centre of each box is intersected with the floor. σ (m) comes from propagating the pixel uncertainty
(2 px + 4 % of the box height vertically, 2 px + 10 % of the width horizontally) through the camera model. Refused with
a reason: `truncated` (box on the image border), `occluded` (contact point inside a nearer box), `no_ground` (ray above
the horizon), `out_of_range` (35 m fixed, 15 m onboard), `uncertain` (σ above the limit), `calibration_invalid`. Live result (F9.2):
pallets estimated ≈ 0.1 m from their true position (σ 0.22 m); people (acceptance B): median error 0.13 m, p95 0.31 m.

## Coverage (`vision/atlas_vision/coverage.py`, `atlas_scene/visibility.py`)

For each frame the fraction of each zone's sample points that the camera sees (frustum + range + line of sight over a
2.5D height map and overhead bands of the scene). A zone is observed by a frame when coverage ≥ `min_coverage` (0.3).
Fixed cameras: computed once per calibration version; onboard: per frame.

Partial coverage (F9.7): a zone counts as observed from 30 % on, so FREE may describe only the visible part of it (4 of
the 5 blockage events missed in `PHASE_13` §4 were in such blind parts). Each zone in the world state reports
`coverage`, the largest fraction one current source sees (a lower bound of all sources together), and
`partial_coverage` when that is below `full_coverage` (0.9). The Operação view lists FREE zones with partial
coverage. The state rules do not use it, and recall is unchanged.

## Zones and occupancy (`atlas_scene/zones.py`, Gateway `world/occupancy.py`)

Zones: scene corridors split into ≤ 12 m segments (`<corridor>#NN`) plus station discs (r 1.5 m): 164 zones.
Observations are fused across tracks and cameras (association gate max(1.2 m, 2σ); association kind recorded).

| State | Meaning |
|---|---|
| UNKNOWN | never observed |
| STALE | observed before, no coverage for `observation_expiry_s` (3 s) |
| FREE | observed, no confirmed object for `clearance_confirm_s` (3 s) |
| OCCUPIED | a confirmed object inside (≥ 3 observations ≥ 0.4 over `occupancy_confirm_s` 1 s) |
| TEMPORARILY_BLOCKED | person/forklift stationary ≥ 8 s (traffic waits, no graph change) |
| BLOCKED | static object ≥ `blockage_confirm_s` (4 s), or person/forklift stationary ≥ 45 s |

Hysteresis: a missing detection never frees a zone; an object is dropped only when a covering source saw no matching
observation; without coverage it stays (unconfirmed) until `restriction_expiry_s` (120 s), then expires with an event
(`occupancy_expired`). A blocking static object with a person, forklift or robot within `occlusion_guard_m` (2 m) counts as not covered (that object may hide it from the camera), so occlusion is never taken as observed absence (F12.14). AMR detections are attributed to known robots from ROS telemetry and never block their own
zones. All thresholds: `OccupancyConfig` (`TWIN_OPS_OCCUPANCY`, a JSON object overriding the defaults).

## Graph restrictions (`world/restrictions.py`)

Sources: STATIC_MAP, SIMULATION_OBSTACLE, VISUAL_OCCUPANCY, MANUAL_RESTRICTION, TEMPORARY_TRAFFIC. Each restriction
keeps connection, reason, confidence, blocking objects, zones, created/confirmed/expiry times. The objects holding a
zone BLOCKED become virtual obstacles (class footprint enlarged by 2σ) and the campus router closes the lanes they
obstruct, with the same rule as known simulation obstacles (required width of the robot). Which sources close
connections depends on the evaluation mode:

| Mode | Closing sources |
|---|---|
| `telemetry` | SIMULATION_OBSTACLE, MANUAL_RESTRICTION (+ STATIC_MAP) |
| `visual` | VISUAL_OCCUPANCY, MANUAL_RESTRICTION (+ STATIC_MAP) |
| `combined` | all |

## Bounded replanning (`ros/world.py`, `world/routing.py`)

A graph mission whose remaining route crosses a newly closed connection is replanned (route revision with reason
`visual_occupancy`, `obstacle`, `manual`, `navigation_failed`); at most `max_replans` per mission and one per
`replan_cooldown_s` (5 s); when no route remains the mission is `blocked` with the closing restrictions named.
Each replan emits `replan_timing` with the stages (wall clock, `time.time()` of the Gateway host; the perception
service stamps capture on the same host):

| Stage | From → to |
|---|---|
| `observation_to_confirmation_s` | first observation (capture wall time) → object confirmed |
| `confirmation_to_restriction_s` | object confirmed → restriction created (includes the zone blockage hysteresis) |
| `restriction_to_decision_s` | restriction → replan decided by the coordinator (2 Hz loop) |
| `planning_s` | graph route computation |
| `decision_to_goal_s` | decision → new Nav2 goal accepted |
| `restriction_to_goal_s` | restriction → Nav2 goal accepted (the ≤ 2 s target) |

Capture → detection latency is measured by the perception service per source (`state_to_detection_ms`,
`latency_ms` p50/p95 in `/api/v1/perception/status` and Prometheus).

## Frontend

Operations console (`ops.html`): Câmeras view (annotated video, tracks, calibration, coverage, performance),
Operação (zones by state, FREE zones with partial coverage, restrictions with source and mode, perception mode), alerts with the annotated frame. The 3D
twin shows visual restrictions and zones. See `USER_GUIDE.md`.

## Validation

See `MVP_FINAL_VALIDATION.md`: blockage-event evaluation (recall 0.79, target 0.90 not met), acceptance B (person
crossing), C (persistent obstacle), F (camera failure), live visual replanning (F9.2), replanning stage timings.
