# ATLAS Digital Twin — Troubleshooting

Symptoms seen while building and validating the MVP (phases 9–14), with their cause and remedy. Commands assume the
repository root and the task runner `infrastructure/atlas.sh`.

## First checks

```bash
infrastructure/atlas.sh status        # runtime / perception / web process groups + containers
infrastructure/atlas.sh health        # HTTP codes of Gateway health/ready, perception, Prometheus, Grafana
curl -s 127.0.0.1:8000/api/v1/ready | python3 -m json.tool
infrastructure/atlas.sh logs runtime  # or perception | web
```

`/api/v1/ready` answers 200 only when ROS, the lite engine telemetry and the operational database are ready; each
check is listed (also object storage, perception, routing, every robot's interlock and Nav2 stack), so the failing
component is named. `fleet_ready` is true when every robot can take a mission now (interlock online, Nav2 stack
active); it is informational and not part of `ready`.

## Start-up

| Symptom | Cause | Remedy |
|---|---|---|
| `TWIN_DATABASE_URL is not set` from the CLI | `.env` not loaded | use `infrastructure/atlas.sh cli <command>` (exports the connection from `.env`) |
| `database unavailable` / `/ready` database offline | `atlas-operations` containers stopped | `infrastructure/atlas.sh infra-up`, then `infrastructure/atlas.sh migrate` |
| `/ready` `navigation_stack` `configuring` for minutes | a Nav2 lifecycle manager hung at start-up | the nav watchdog re-drives configure/activate after its grace period; check `/nav_watchdog/status`; restart the runtime if it persists |
| mission refused "navigation stack of amr_0N is starting/recovering/failed" (older builds: "Nav2 rejected the goal") right after start | the robot's Nav2 lifecycle nodes are not active yet; the nav watchdog completes the stack (~100 s after start for the third robot) | wait for `fleet_ready: true` in `/ready` (acceptance A and the scenario runner do); the refusal is immediate and nothing is sent to Nav2 (F12.20) |
| a zone FREE but marked "cobertura parcial" in Operação | the cameras see only part of that zone (`coverage` < 0.9) | FREE describes only the visible part; an obstacle in the blind part is not detected (F9.7). Add or re-aim a camera to cover it |
| `runtime already running` | a previous process group is alive | `infrastructure/atlas.sh stop` (stops only the groups the script started) |
| login page loops / 401 everywhere | `TWIN_AUTH_MODE=required` and no user yet | `infrastructure/atlas.sh seed-dev` (development) or `create-admin USER` |
| perception health 503 | model not loaded yet, or the camera render worker (headless Chrome) not connected | wait ~20 s; `infrastructure/atlas.sh logs perception`; check `worker_launch_error` in `/api/v1/perception/status` |

## Missions and fleet

| Symptom | Cause | Remedy |
|---|---|---|
| "Missão recusada: robot telemetry is stale" | the robot's last telemetry is older than 2 s (link fault, engine paused, overload) | missions are refused on stale data by design; restore the link / resume the engine |
| mission `waiting` with `waiting_for: corridor` and `waiting_on: junction:...` | another robot holds the junction of two wide corridors (capacity 1) | expected; the hold ends when that robot has left the junction |
| mission `blocked` "no operational route" | every route to the destination crosses a closed connection (restriction) | remove the obstacle / restriction; send a new mission (a blocked mission is never resumed silently) |
| mission `blocked` "persistent conflict with amr_xx" | two robots could not pass each other after the yield/swap budget | intervene: send one robot elsewhere; report if it happens without an obvious cause |
| excessive waiting alert | a robot waited more than the alert threshold for a station/corridor | check the owner of the station/corridor in the world state (`stations`, `corridors`) |

## Perception

| Symptom | Cause | Remedy |
|---|---|---|
| zones `STALE` everywhere | perception service down or silent (alert `inference_unavailable` after 20 s) | `infrastructure/atlas.sh perception`; check the GPU (`nvidia-smi`) |
| source `offline` + alert `camera_disconnected` | camera stream lost (or injected fault `injected fault: camera disconnected`) | physical: check the stream; development: `POST /api/v1/perception/sources/{id}/restore` |
| source `disabled` (no alert) | an operator deactivated the source in the Gateway catalogue (`active: false`) | reactivate it in Administração → Fontes de vídeo (`PATCH /api/v1/config/sources/{id}` with `active: true`) |
| fewer than 11 cameras in the console | an outdated perception service, or `--robots` restricting onboard cameras | `infrastructure/atlas.sh cameras` shows `registered` per group; start with `atlas.sh perception` (no `--sources` needed: it only pins the inference set) |
| onboard camera `Indisponível` | its AMR is not in the world state (fleet still initialising, or the robot was removed) | wait for the fleet (`fleet_ready` in `/api/v1/ready`); the camera becomes available within 3 s of the robot appearing |
| camera online, inference `pausada` (orçamento de inferência do perfil esgotado) | the profile's inference budget is taken by higher-priority cameras | lower other cameras' FPS, switch some off, or start with `atlas.sh perception full` (measure the load first) |
| inference button does not change | the change is applied by the perception service; the button waits for its state (`Ativando inferência…`) | if `perception.applied` was false the service was unreachable: it applies the saved settings at its next catalogue sync (3 s) |
| `gateway_sync: unreachable` in `/api/v1/perception/health` | Gateway down or restarting | cameras stay registered; settings and labels are re-applied once the Gateway answers |
| CAM-04 / CAM-05 views differ from older screenshots | the two cameras were re-aimed down their wall aisles (their old view showed only rack faces) | expected; see the coverage section of [perception](../subsystems/perception.md) |
| detections but no occupancy | observations outside every zone (e.g. a person on a pedestrian path), or calibration invalid (alert `calibration_invalid`) | check `/api/v1/history/observations` positions against `/api/v1/occupancy/zones` |
| visual restriction stays after the obstacle was removed | no source currently observes the zone (camera down, robot camera elsewhere): absence is never assumed | restore coverage; otherwise it expires after `restriction_expiry_s` (120 s) |
| low FPS / growing latency | CPU inference, or GPU shared with training | `device: cuda:0` in `vision/configs/inference.yaml`; the service runs at `nice 10` below navigation |
| sources `error` with `backend world state not online (disconnected, online)`, repeated `/ws/v1/world` connections in the Gateway log | the render worker's bundle validates world states against an older schema (a Gateway contract change without a web rebuild) | `infrastructure/atlas.sh build` (web bundle), then restart the perception service |
| sources online but no objects after a runtime restart (older versions) | trackers refused the restarted simulation clock (F9.6, fixed: trackers reset with the engine session) | restart the perception service; `frames_refused` / `tracker_resets` in `/api/v1/perception/status` |
| wrong model after restart | the service loads `model_path` from `configs/inference.yaml` | activate through the model registry (`/api/v1/models/{id}/activate`) and keep the config in sync |

## Storage and history

| Symptom | Cause | Remedy |
|---|---|---|
| alert `database_failure`, header "armazenamento" degraded | PostgreSQL unreachable | writes are queued (bounded) and flushed on reconnection; a gap beyond the queue is recorded as `storage_gap` |
| alert `storage_failure`, media 503 "object storage unavailable" | object store unreachable | restart the `objects` container; alert evidence is fetched again for new alerts only |
| history export empty | filters in UTC; `from`/`to` must be ISO-8601 | e.g. `from=2026-12-07T03:00:00Z` |

## Scenarios

| Symptom | Cause | Remedy |
|---|---|---|
| scenario run fails "infrastructure" | the isolated stack (own ROS domain + port) did not become ready | read `evidence/scenarios/<run>/` logs; ensure no other stack uses the scenario port |
| live stack slows down during a scenario | an isolated scenario runs a second full stack on the same CPU | run scenarios with the live stack idle, or on another host |

## Processes

Never kill processes by name (`pkill -f`): the task runner records each process group in `.runtime/atlas/*.pid` and
`infrastructure/atlas.sh stop` signals only those groups (SIGINT, then SIGTERM).
