# ATLAS Digital Twin — Demonstration Guide

A 20–30 minute demonstration of the MVP on one workstation (Ubuntu 24.04, ROS 2 Jazzy, NVIDIA GPU recommended for
perception). Every step below was executed during validation; the scripts that automate them are in
`evidence/acceptance/tools/` and their reports in `evidence/acceptance/<A–J>/`.

## 0. Preparation (once)

```bash
infrastructure/atlas.sh setup          # Python venv, vision env, web packages
infrastructure/atlas.sh init           # .env with generated secrets (never committed)
infrastructure/atlas.sh build          # before migrate: the database CLI runs from the built workspace
infrastructure/atlas.sh infra-up       # PostgreSQL, object storage, Prometheus, Grafana (loopback only)
infrastructure/atlas.sh migrate
infrastructure/atlas.sh seed-dev       # users admin / operador / visualizador; passwords in .dev-credentials.json (mode 600)
```

## 1. Start (2 min)

```bash
infrastructure/atlas.sh start          # lite engine + 3 Nav2 stacks + Gateway
infrastructure/atlas.sh perception     # all 11 cameras registered; standard profile: inference on CAM-06 + 3 onboard
infrastructure/atlas.sh cameras        # catalogue check: registered {fixed: 8, onboard: 3}, inference per camera
infrastructure/atlas.sh web
curl -s 127.0.0.1:8000/api/v1/ready    # wait for "ready": true and navigation_stack active for every robot
```

Open `http://127.0.0.1:5173/ops.html` (log in as `operador`) and, in a second tab, `index.html` (3D twin).

## 2. Normal operation with three AMRs (5 min) — scenario A

Operação → send `amr_01 → pick_north_w1`, `amr_02 → production_w`, `amr_03 → dock_05` (strategy `graph`).
Show: routes on the map, each robot's onboard camera (Câmeras), the junction hold when two robots reach the same turn
(`waiting_for: corridor`, `junction:…`), completion, and the missions in Histórico (status history, route revisions,
distance, duration). Automated: `evidence/acceptance/tools/a_normal_operation.py`.

## 3. Person crossing (3 min) — scenario B

Câmeras → `CAM-06 · Hall central` or an onboard camera following a robot into a rack aisle: workers detected as
`person` with a track id; the zone goes OCCUPIED (`moving_person`) and back to FREE when the person leaves; no graph
restriction is created for a moving person. Automated: `b_person_crossing.py`.

## 4. Persistent obstacle and visual replanning (5 min) — scenario C

As ADMIN set Modo de avaliação = `visual`. Send `amr_01 → pick_south_e1`; place two pallets on its route inside
CAM-06's view (3D twin `index.html`: obstacle tool, click on the floor; or `c_persistent_obstacle.py`). Show: detections → zone BLOCKED → restriction
VISUAL_OCCUPANCY → route revision `visual_occupancy` → alert "Bloqueio confirmado pela visão" with the annotated frame →
mission completes on the alternative route. Remove the pallets: the zone clears, the restriction disappears, the alert
is resolved. Restore the mode.

## 5. No alternative route (2 min) — scenario D

Send `amr_01 → dock_07` (a dead end) and close its only connection with pallets: the mission becomes `blocked` naming
the obstacles, an alert is raised, a new mission is refused with the reason; after removal a new mission completes.

## 6. Failures (5 min) — scenarios F, G, H

- Camera: `POST 127.0.0.1:8100/api/v1/perception/sources/fixed:cam_06/fail` (service token; development only) →
  alert "Câmera desconectada", zones STALE, a visual restriction is **not** released without observation; `/restore`.
- Communication: `PUT /api/v1/faults/link` `{"channel": "world", "delay_s": 3}` → robots shown stale, missions
  refused; `DELETE` to clear.
- Storage: `docker stop atlas-operations-database-1` → alert, writes queued; `docker start` → flushed, no gap.

## 7. Replay and isolation (3 min) — scenarios I, J

Replay → choose the session → play the window of the earlier missions (read-only). Simulação → run
`abc_corridor_blockage` variant C with a seed: it runs in its own ROS domain and Gateway port; the live operation is
untouched.

## 7b. Camera management (5 min) — Phase 15

1. Câmeras: the catalogue lists CAM-01 … CAM-08 and AMR-01 … AMR-03 with thumbnails, connection and inference state.
2. Open CAM-02: badge `VÍDEO SEM INFERÊNCIA` (raw video; the standard profile does not run the model on it). As ADMIN,
   **Ativar inferência**: the button waits for the service, then the badge becomes `INFERÊNCIA` and boxes appear;
   **Desativar inferência**: raw video again, CAM-06 is unaffected. (Any user: *Detecção sob demanda* instead.)
3. Grade 2 × 2 with CAM-06, CAM-02, AMR-01 and AMR-02: four independent streams, each footer naming its source.
4. In the 3D twin: select AMR-02 → Câmera embarcada → Detecção de objetos: that robot's processed frames and boxes;
   switch to AMR-03 and back: the panel names the robot of every frame. Place a pallet in front of the robot
   (Simulação → obstáculos, or `POST /api/v1/obstacles`) to see it detected.
5. 3D twin → **Cobertura das câmeras**: effective vs geometric floor coverage, camera directions and the onboard
   footprints; *Monitorando agora* shows only the cameras whose observations feed occupancy.
6. Failure (development): `POST :8100/api/v1/perception/sources/fixed:cam_06/fail` → CAM-06 `Desconectada`, the tile
   shows `ÚLTIMO QUADRO HÁ n s`, zones it observed turn stale, alert `Câmera desconectada`; `/restore` recovers it.

## 8. Indicators and observability (2 min)

Indicadores (missions, waiting by reason, replans by reason); Grafana `http://127.0.0.1:3000` (Prometheus metrics:
replanning latency, perception FPS, queues); `/api/v1/ready`.

## Reset

```bash
infrastructure/atlas.sh stop           # web, perception, runtime (own process groups only)
infrastructure/atlas.sh infra-down     # containers stopped; volumes kept
```
