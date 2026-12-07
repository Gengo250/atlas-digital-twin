# ATLAS Digital Twin — User Guide

The operations console (`http://127.0.0.1:5173/ops.html`, Portuguese interface) and the 3D twin
(`http://127.0.0.1:5173/index.html`) show one simulated campus: three AMRs driven by ROS 2 Nav2, forklifts and workers
simulated by the lite engine, and cameras analysed by the perception service. Everything shown is either **simulated**
(engine state, simulated battery) or **observed** (camera detections); the console says which.

Start the stack first: see `PHASE_14_DEPLOYMENT.md` (`infrastructure/atlas.sh infra-up`, `start`, `perception`, `web`).

## Profiles

| Profile | Can |
|---|---|
| VIEWER (Visualizador) | see the twin, cameras, missions, alerts, history, replay, indicators |
| OPERATOR (Operador) | + send/cancel missions, place/remove simulated obstacles, close/open graph connections, acknowledge alerts, run scenarios |
| ADMIN (Administrador) | + users and profiles, entities, cameras and calibration, zones and parameters, perception mode, model activation, audit, fault injection (development) |

Sessions use an HttpOnly cookie; they expire and can be revoked. Passwords are stored as argon2id hashes and never
appear in logs or audit records. A user created with "must change password" is asked to change it at first login.

## Views

### Operação
- **AMRs**: per robot, state, mission, destination, simulated battery, waiting reason (station, corridor/junction,
  robot, person) and the route revision.
- **Enviar missão**: robot, destination (stations of the scene) and strategy (`graph`: operational graph route with
  restrictions; `direct`: Nav2 only). A refused mission shows the Gateway's reason ("Missão recusada: …"), e.g. stale
  telemetry, no operational route, or the robot's Nav2 stack still starting ("navigation stack of amr_03 is
  starting …"; wait until every robot is ready).
- **Mapa operacional**: graph, robots, obstacles, closed connections (only those used in the current evaluation
  mode), zones by occupancy state.
- **Percepção e ocupação**: sources and their status, zones UNKNOWN / STALE / FREE / OCCUPIED / TEMPORARILY_BLOCKED /
  BLOCKED with reason, confidence and sources. "Cobertura parcial (livre só na parte visível)" lists FREE zones the
  cameras see only in part, with the visible percentage: an obstacle in the unseen part is not detected.
- **Restrições do grafo**: active restrictions with source (STATIC_MAP, SIMULATION_OBSTACLE, VISUAL_OCCUPANCY,
  MANUAL_RESTRICTION, TEMPORARY_TRAFFIC), reason and expiry; restrictions that the planner does not use in the current
  mode are marked "Fora do modo". An operator can close a connection manually (with a reason) and reopen it.
- **Modo de avaliação** (ADMIN): `telemetry` (simulation obstacles + manual), `visual` (camera occupancy + manual) or
  `combined` (all).

### Câmeras
Fixed cameras and the three onboard cameras: annotated video with detections and track ids, calibration status,
coverage, performance (FPS, latency). ADMIN can disable a source (an operator action, not a failure).

### Alertas
Open alerts with severity (Informativo / Atenção / Crítico), entity or zone, evidence (an annotated camera frame stored
in object storage for visual blockages) and history. **Reconhecer** (acknowledge, with comment) does not resolve: an
alert is resolved only when its condition ends (zone cleared, camera reconnected, storage back, …). Lifecycle:
OPEN → ACKNOWLEDGED → RESOLVED; repeated occurrences of one condition are counted on the same alert.

### Histórico
Missions (status history, route revisions with closed connections and planning time, distance, duration, waiting by
reason, replans), events, observations, occupancy changes and restrictions; filters by time, type, entity, session;
export CSV/JSON.

### Replay
A recorded session on a time line (speed 0.5×–10×): positions, missions and zones at each instant, and the events of the
window. Replay is read-only: it never changes the live operation.

### Simulação
Isolated scenarios (own ROS domain, own Gateway port; nothing reaches the live operation): choose scenario, variant and
seed, run, and read the checks and metrics of each run (A/B/C comparison of the corridor-blockage scenario).

### Indicadores
Missions completed, mean duration, distance, waiting by reason, replans by reason, restrictions by source, alerts by
type, per-robot figures. Prometheus/Grafana hold the technical metrics (latencies, queues, FPS).

### Administração
Users and profiles, entities (robots, chargers, stations, zones), video sources and calibrations (versioned; the scene
stays authoritative for geometry), configuration history, model registry (activate / roll back a validated model),
audit log.

## Typical workflows

1. **Send a mission**: Operação → Enviar missão → robot + destination + `graph` → the route appears on the map; follow
   the status (pending → active → succeeded). If the destination station is owned by another robot, the mission
   waits in a FIFO queue (`waiting_for: station`).
2. **A camera sees a blockage**: the zone turns OCCUPIED, then BLOCKED (static object present ≥ 4 s); in `visual` or
   `combined` mode the connection is closed (VISUAL_OCCUPANCY), affected missions are replanned (route revision with
   reason `visual_occupancy`) and an alert with an annotated frame is raised. When the camera observes the zone free
   for 3 s the restriction is removed and the alert resolved.
3. **No alternative route**: the mission becomes `blocked` with the reason naming the closing obstacles; remove the
   cause and send a new mission.
4. **Investigate an incident**: Alertas → evidence → Histórico (events around the time) → Replay of the session.

## Limits to keep in mind

- Visual FREE never authorizes motion: Nav2's own sensors and the engine's safety logic stay in charge.
- A zone counts as observed when ≥ 30 % of it is covered; an obstacle in an unseen part of an observed zone can be
  missed (see `MVP_FINAL_VALIDATION.md`, blockage-event evaluation).
- Battery values are simulated.
- No physical robot or camera has been validated (physical validation is BLOCKED by external dependency).
