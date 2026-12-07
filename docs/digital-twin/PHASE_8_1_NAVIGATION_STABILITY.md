# Phase 8.1 — Multi-agent navigation stability (people, forklifts, AMRs)

Scope: persistent navigation conflicts between AMRs and simulated workers (the open limitation of
FLEET_COORDINATION.md §6 and FORKLIFT_AMR_TRAFFIC.md §6), without weakening any safety mechanism.
Baseline: `b2ac02d` on `feature/phase6-lite-runtime`. Nav2 parameters, the map, the robot and forklift
dimensions, the command guard and collision checking are unchanged.

## 1. Reproduction

### 1.1 Full stack (Nav2 + Gateway, original code)

New runner scenario `worker_aisle` (`run_fleet_missions.py`): `amr_01` parks at `pick_north_e1`
(39, 36) — a station on COL-07's walking line inside the 2.26 m rack aisle x = 39 — and, as soon as
COL-07 passes beside it (person disc within 0.9 m of the footprint), is sent to `dock_07`, which
needs a half turn in the aisle.

| Run | RTF | `dock_07` | Recoveries | Robot | Person |
|---|---|---|---|---|---|
| `base_worker_aisle` | 1.0 | succeeded | 3 (5 in the setup leg) | rotation refused, protective stop | COL-07 turned back twice; person–footprint gap 0.05 m |
| `base_worker_aisle_rtf05` #1 | 0.5 | succeeded | 6 (7 in the setup leg) | 5 protective stops | 3 turn-backs, gap 0.05 m |
| `base_worker_aisle_rtf05` #2 | 0.5 | **failed** | **10** | **never left (38.95, 35.89)** | turned back every ~10 s, never cleared the swept disc |

Run #2 is the reported standoff: Nav2 exhausted its recoveries and failed the mission while the robot
never moved. It matches the earlier evidence `evidence-fleet/rtf05_head_on_aborted_person_amr_standoff.json`.

### 1.2 Engine only (deterministic)

`World` with `amr_01` at the pick_north_e1 parking pose and a scripted in-place turn (what RPP's
rotate-to-heading commands), workers active, no Nav2:

* the robot's rotation stop refused the turn 22 times in 280 s; COL-07 stood beside it, inside the
  swept disc, in 10 s episodes ending in `turned_back` at the same spot;
* COL-07's published state changed up to **180 times per 10 s** (`waiting → idle → walking → waiting`
  every 0.06 s) while squeezed between the robot and the rack.

## 2. Confirmed root cause

A combination of four facts, each confirmed in the code and the runs above:

1. **Geometry.** In a 2.26 m aisle a person passing a robot is always inside its rotation reach: the
   person's centre is at most 0.88 m from the aisle axis, the rotation stop reaches
   0.61 (circumscribed radius) + 0.15 (margin) + 0.25 (person radius) = 1.01 m. The station
   `pick_north_e1` lies on COL-07's walking line, so every pass happens there.
2. **The robot cannot leave while the person is there, by design.** RPP rotates to the path heading
   first (`use_rotate_to_heading`, no reversing); the engine's safety scanner refuses an in-place turn
   with a person inside the swept disc. This is correct safety behaviour and was kept.
3. **The person had no notion of giving room.** The worker model only (a) waited for *moving*
   vehicles, (b) side-stepped up to 1.5 m for a *stopped* one — a target inside the rack in a 2.26 m
   aisle, so the person steered into the rack face and stood there — and (c) after 10 s turned back
   along its line, which in the pocket between a partly turned robot and the rack still ended inside
   the swept disc. Nothing made the person leave the disc.
4. **No hysteresis.** A blocked step set `waiting`, the next step accelerated again, the next was
   blocked: the state flickered every 0.06 s and the person crept along the robot body.

Nav2's progress checker (20 s) then started recoveries (spin, refused too; wait; clear costmaps) until
the behaviour tree failed the goal. The Gateway coordinator handled only AMR and forklift conflicts.

## 3. Changes

### 3.1 Worker yielding (engine, `amr_lite_sim/agents.py`, `world.py`)

The existing `Worker` is extended; no second movement system.

* **Who asks.** Only the simulated safety scanner, and only for the people that actually stop the
  robot (`World._yield_requests`): every person inside the swept disc while an in-place turn is
  refused (`rotation`), every person in the standstill warning field while a protective stop holds
  the robot (`path`). Head-on in a capacity-1 corridor, a person with a robot driving towards them
  (> 0.25 m/s, ≤ 8 m, person inside its path lane) asks themselves (`YieldContext.anticipate`), so the
  robot does not have to stop first.
* **Need zone** of a robot: its rotation disc + `YIELD_MARGIN` (0.2 m) and, for `path`, the lane ahead
  (robot width + 2 × 0.3 m, 3 m long, or up to the far end of the narrow corridor it drives along). A robot inside
  a capacity-1 corridor, or with its front + 3 m inside one, heading along its axis, needs that corridor ahead of it
  wall to wall (`YieldContext.aisles_ahead`, F12.19, 2026-12-07): a person never side-steps inside a 2.26 m rack
  aisle the robot is entering, they leave it.
* **Spot search** (`YieldContext.find_spot`), deterministic: candidates on rings around the person
  (0.3–6 m, 24 directions), on the person's walking line and at both exits of the narrow corridor the
  person is in (reached along its axis first); sorted by distance, then position; the first one that is
  outside every asking robot's need zone, free of structure (human band), ≥ 0.35 m from vehicle bodies
  and reachable in 0.1 m steps without touching anything (the same `blocked` test as walking) wins.
* **Episode.** `search → moving (≤ 0.9 m/s, never above the person's own top speed) → holding`
  (state `waiting`, reason `yield`, facing the robot). Blocked on the way for 1 s: search again (at most
  6 searches, then only every 3 s). No valid spot: `no_space` — the person stands still (no unsafe
  movement), event `yield_no_space`, retried every 3 s.
* **Release with hysteresis.** The person resumes only after the space has been unneeded for 2 s:
  nobody asks, the person is outside the robot's need zone, and the robot is not moving within 2 m;
  a robot stationary with a zero command for 8 s needs nothing (parked). A task in progress is paused
  (kept with its progress) and continued afterwards; the person walks back to the task spot first.
  Events `yield_start` / `yield_end`.
* **Hysteresis while walking.** A blocked step makes the person stand 0.6 s before trying again; a
  passing-vehicle wait lasts 0.5 s after the vehicle stops qualifying; the published state changes only
  after persisting 0.3 s (`Worker.state()`, reason likewise).
* **Side-steps fit the structure.** The lateral offset for a stopped vehicle or an object is clamped to
  the free room beside the walking line (`YieldContext.lateral_room`), so it no longer targets a rack.

Unchanged: the rotation stop, the protective/warning fields, contact handling, the forklift traffic,
the 10 s turn-back (outside yield episodes), and the rule that people never step into structure,
objects or vehicles.

### 3.2 Gateway coordinator (`digital_twin_gateway/world/traffic.py`)

People are added to the existing persistent-conflict step (no second fleet manager): a driving robot
stalled for 12 s of simulation time, with **no vehicle conflict**, whose cause is a person (its engine
reason names the person — `rotation_stop:` / `protective_stop:` — or a floor person within 1.0 m of the
footprint) is **held** (`waiting`, `waiting_for: person`, `waiting_on: COL-xx`): its Nav2 goal is
cancelled, so recoveries are not spent against a person. It is sent again once that person is more than
1.0 m from the footprint. Bounds: at most 3 person holds per mission; a hold lasting 60 s, or one hold
too many, ends as `blocked` with the person named. Priorities stay deterministic: contact/AMR/forklift
conflicts first, then people; older mission first.

Contract: `Mission.waiting_for` gains `person` (Pydantic model, JSON Schemas regenerated, TypeScript
types regenerated). Frontend texts: "Aguardando COL-07 abrir passagem (pessoa no caminho)",
"Bloqueio persistente: COL-07 sem espaço para abrir passagem", events "COL-07 abrindo passagem para
AMR 01", "… retomou a atividade …", "… sem espaço livre …", person reasons "abrindo passagem para um AMR".

### 3.3 Costmaps

People are seen only by the scanners; both obstacle layers mark *and clear* (`clearing: true`,
`observation_persistence: 0`), so a person who walks away is ray-traced out of the costmap; the static
map is never modified. Observed in the runs: after each yield the robot's plan went through the space
the person had left.

### 3.4 Two further defects found during validation (fixed)

* **Spot beyond an aisle end, no way back** (run `p81_a_rtf1`, second `worker_aisle`): COL-07 yielded to
  a spot past the north end of aisle x = 39; after the release its normal walking (straight towards its
  line) hit the rack-end corner and it turned back every 10 s for 400 s. The person now walks back along
  the yield legs (each checked reachable; a block on the way back can only be a body, so after 0.5 s the
  person walks on from there). Test `test_person_returns_the_way_it_came_and_walks_on`.
* **Walking into a moving AMR** (run `p81_a2_rtf1`, first `worker_aisle`, at `dock_07`): the inherited
  ATLAS escape "after 6 s waiting for a vehicle, ignore vehicles for 3 s" made COL-12 walk into the path
  of the arriving robot (0.05 m from its footprint; the safety field stopped the robot and Nav2 counted 4
  recoveries). The escape now applies to forklifts only: people never ignore a moving AMR (it either
  passes or its safety field stops it, and then the yield applies). Engine case: the original engine let
  the person reach 0.09 m of the moving robot, the fixed one keeps 0.38 m
  (`test_person_never_walks_into_an_approaching_amr`).

### 3.5 Addition found during the Phase 8.2 runs: the coordinator asks too

Run `p82_d0_rtf1` (graph missions, before this addition): `amr_01` stopped at the south mouth of aisle
x = 39 with COL-07 at its task spot 5 cm from the robot body. Nav2's controller treats a person against
the footprint as a collision and fails at once, so the robot never *commands* motion — and only commanded
motion makes the engine's safety scanner ask. The coordinator correctly held the robot for COL-07
(`waiting_for: person`) and blocked it after 60 s, but nothing told COL-07; every later mission of the
robot failed at the same spot. Same root cause class as §2, with direct or graph missions alike.

* Engine service `/lite_sim/request_room` (`amr_lite_interfaces/srv/RequestRoom`): the coordinator asks a
  person for room for a robot; handled exactly like the robot's own `path` request (same spot search and
  release rules), valid 3 s, repeated by the coordinator every step while its person hold lasts; the
  robot still needs the room for 10 s after the last request (it is stationary while held, then Nav2
  restarts).
* Gateway: while a person hold lasts the coordinator sends the request each 2 Hz step; a Nav2 failure of
  a graph route with a person at the robot becomes a person hold (bounded as in §3.2) instead of a replan.
* Tests: `test_fleet_room_request_moves_a_person_from_a_robot_nav2_will_not_move`,
  `test_nav2_failure_next_to_a_person_becomes_a_bounded_person_hold`.

## 4. Validation

Evidence (git-ignored, local): `docs/digital-twin/evidence-phase8/p81/` — one JSON report per chain,
the engine harness outputs and the scripts. Runner: `run_fleet_missions.py` (new scenarios
`worker_aisle`, `worker_crossing`, `worker_task`, `multiple_workers`; every scenario now also records
the minimum person–footprint gap and the people's state transitions within 4 m of an AMR). Each chain
starts a fresh stack and verifies that all six Nav2 lifecycle managers are active before running (an
`initial_pose`/AMCL activation timeout under load is a known pre-existing bring-up flake: it happened
once, `p81_a_rtf1` attempt 0, and the stack was relaunched).

### 4.1 Engine (deterministic, scripted robot standing in for Nav2)

`evidence-phase8/p81/tools/harness.py`, same seed, original (`b2ac02d`) vs final engine:

| Case | Original: done after / stationary / person gap / state changes | Final |
|---|---|---|
| B pick_north_e1 half turn, COL-07 beside | 49.4 s / 4.6 s / 0.05 m / 80 | 46.5 s / 1.2 s / 0.27 m / 4 |
| B' COL-07 2.5 m away | 50.8 s / 6.0 s / 0.05 m / 121 | 46.5 s / 1.2 s / 0.26 m / 4 |
| Head-on in aisle x = 27 (COL-05) | 45.8 s / 3.8 s / 0.05 m / 510 | 34.3 s / **0.0 s** / 0.05 m* / 14 |
| A crossing COL-08's line | 51.0 s / 0 / 0.69 m / 3 | identical |
| Continuous in-place turn at pick_north_e1 (280 s) | 22 refused turns, up to 180 state changes / 10 s | 0 refused turns, ≤ 3 / 10 s, person waits at 1.20 m |

\* after the robot had parked on COL-05's line: the person walking past a parked robot (5 cm is the
person's own walking margin to bodies).

### 4.2 Full stack (Nav2 + Gateway + engine, 3 AMRs, 3 forklifts, 16 workers)

| Chain | RTF | Scenario | Result | Nav2 recoveries | Min person gap | Notes |
|---|---|---|---|---|---|---|
| base (original) | 1.0 | worker_aisle | passed* | 3 (+5 setup) | 0.05 m | rotation refused, 2 turn-backs |
| base (original) | 0.5 | worker_aisle ×2 | **failed ×2** | 6 / **10** | 0.05 m | #2: robot never left, mission failed |
| A3 (final) | 1.0 | worker_aisle ×3 | **passed ×3** | **0** (whole missions) | 0.62 / 0.51 / 0.58 m | one yield per run |
| A3 (final) | 1.0 | worker_crossing (A) | passed | 0 | 0.38 m | |
| A3 (final) | 1.0 | worker_task (C) | passed | 0 | 0.36 m | COL-14 working beside production_w |
| A3 (final) | 1.0 | multiple_workers (D) | passed | 0 | 0.05 m† | COL-02/09/11 |
| C (final) | 0.5 | worker_aisle ×2 | **passed ×2** | 0 at departure | 0.20 / 0.81 m | yield 1–2 per run |
| C (final) | 0.5 | head_on (3 AMRs) | passed | 0 | 0.47 m | |
| C (final) | 0.5 | forklift_parked_reassign | passed | 0 | 0.46 m | EMP-1 waited at 125.8, 1 restart |
| B (final) | 1.0 | forklift_parked_reassign | passed | 0 | — | first end-to-end run of this scenario |
| B (final) | 1.0 | shared_destination | passed | 0 | — | |
| B (final) | 1.0 | reassign | passed | **0** (was 6–7 per robot, FORKLIFT_AMR_TRAFFIC §4.3) | 0.05 m† | |
| B (final) | 1.0 | head_on | passed | 0 | 0.26 m | |
| B (final) | 1.0 | three_missions | passed | 0 | 0.05 m† | |
| B (final) | 1.0 | occupied_station | passed | 0 | 0.05 m† | |
| B (final) | 1.0 | cancellation | passed | 0 | 0.58 m | |

\* the original "passed" with a 0.05 m person gap during a protective stop and 3 recoveries.
† a person walking past a **parked** robot (robot speed 0 at that sample); never a moving one.

No contact of any kind (robot, person, forklift, structure) in any final run; no blocked time; no
`blocked` mission; RTF mean 0.99–1.0 (target 1.0) and 0.50 (target 0.5). Intermediate chains (`p81_a_rtf1`,
`p81_a2_rtf1`, before the fixes of §3.4) are kept in the evidence: 10 of 12 passed, the 2 failures are
the two defects of §3.4.

"Oscillation" check: people's state changes within 4 m of an AMR stay ≤ 40 per scenario; the largest
counts (COL-14: 32, COL-02: 11) are normal work cycles (walk → kneel → idle) next to a parked robot.

### 4.3 Unit tests

* `amr_lite_sim`: 52 passed (40 existing + 12 in `test_worker_yield.py`: swept-disc yield, release
  hysteresis, departing robot, no free spot keeps the person still and the rotation stop active, task
  paused and resumed, several people, head-on lane clearance, return path, no walking into a moving AMR,
  determinism, margins).
* `digital_twin_gateway`: 77 passed (4 new person-coordination tests in `test_traffic.py`; one bug
  found by them — a person block was reported as a robot block — fixed).
* Frontend: `tsc --noEmit` clean, 30 vitest passed; schema/type drift checks clean.
* After the Phase 8.2 additions (§3.5 and graph missions): `amr_lite_sim` 53, `digital_twin_gateway` 81,
  `amr_route_planner` 34, `amr_navigation` 35, frontend 30 — all passed.

## 5. Performance

* Engine `World.step` (operations profile, 3 robots, 300 s, one robot turning half the time, 30 Hz):
  2.33–2.35 ms original, 2.64–2.83 ms final. Profiling attributes ≈ 3 % of the step to the new logic
  (anticipation 0.17 s, yield episodes 0.05 s, state debounce 0.03 s, requests 0.01 s over 60 s); the
  rest of the difference comes from where the people are (people next to robots cost more field and
  contact checks), not from new per-step work. Spot searches run only when a robot asks.
* Runtime: RTF mean 0.99–1.0 at target 1.0 in every chain (3 AMRs, 3 Nav2 stacks, Gateway, no browser),
  0.50 at target 0.5.
* Gateway: the person rule reuses the existing 2 Hz step; person gaps are computed only for robots
  already stalled 12 s.

## 6. Limitations

* **No free spot.** A person boxed in (e.g. by user objects) stays still (`no_space`); the robot keeps
  its rotation/protective stop, is held by the coordinator after 12 s and reported `blocked` after 60 s
  (unit-tested; not observed at runtime: every runtime request found a spot).
* **Long aisles.** In a 33 m south rack aisle a person met head-on may have to walk to the aisle end
  ahead of the robot (the robot follows at the warning-field speed). Side pockets between racks are not
  modelled as yield spots (the scene has none at body width).
* **People walking past parked robots** keep their 5 cm walking margin to bodies (unchanged); a parked
  robot is not moving, so no safety field applies.
* **Engine-only knowledge.** Requests come from the simulated safety scanner and the robot's motion,
  not from Nav2 plans: a person does not anticipate a robot that is about to start from standstill
  towards them; the robot's protective field then asks (one short stop).
* Pre-existing and unchanged: the `initial_pose`/AMCL activation timeout during three-stack bring-up
  under load (seen once in 9 launches here; the chain relaunched).

## 7. Commands

```bash
ros2 launch amr_lite_sim lite_navigation.launch.py [real_time_factor:=0.5]
python3 src/amr_lite_sim/scripts/run_fleet_missions.py --scenario worker_aisle --scenario worker_crossing \
    --scenario worker_task --scenario multiple_workers --output people.json
python3 src/amr_lite_sim/scripts/run_fleet_missions.py --scenario forklift_parked_reassign --scenario shared_destination \
    --scenario reassign --scenario head_on --scenario three_missions --scenario occupied_station --scenario cancellation --output fleet.json
.venv/bin/python -m pytest src/amr_lite_sim/test/test_worker_yield.py src/digital_twin_gateway/test/test_traffic.py
```

