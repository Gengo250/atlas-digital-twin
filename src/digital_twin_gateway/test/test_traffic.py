"""Fleet coordinator (world/traffic.py): station reservations, narrow corridors, persistent conflicts.

Pure, deterministic decision logic: poses, missions, plans and simulation time are given explicitly.
"""
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
from digital_twin_gateway.world.models import Mission
from digital_twin_gateway.world.traffic import Corridor, Hold, Traffic, footprint_gap

T0 = datetime(2026, 11, 15, tzinfo=timezone.utc)
STATIONS = {'charger_01': (63.4, 27., 0.), 'dock_03': (-24., -49.5, -1.57), 'pick_north_e1': (39., 36., 1.57)}
AISLE = Corridor('charger_aisle', 61.8, 65.0, 22., 46., 1)
WIDE = Corridor('north_cross_aisle', -69., 69., 19., 26., 3)


def amr(robot, x, y, yaw=0., reason=None):
    return SimpleNamespace(id=robot, type='amr', x=x, y=y, yaw=yaw, reason=reason)


def mission(robot, destination, status='active', order=0, remaining=None):
    return Mission(id=f'm_{robot}_{destination}', robot_id=robot, destination=destination, strategy='direct', status=status,
                   detail=None, goal=(0., 0., 0.), distance_remaining_m=remaining, recoveries=0,
                   created_at=T0+timedelta(seconds=order), updated_at=T0)


def amrs(*robots):
    return {r.id: r for r in robots}


def test_shared_destination_one_owner_fifo_queue():
    t = Traffic(STATIONS)
    world = amrs(amr('amr_01', 2, 0), amr('amr_02', -5, 0), amr('amr_03', 9, 0))
    assert t.request('amr_01', 'charger_01', world) == ('dispatch', None)
    d2, w2 = t.request('amr_02', 'charger_01', world)
    d3, w3 = t.request('amr_03', 'charger_01', world)
    assert (d2, w2.kind, w2.on, w2.position, w2.blocker) == ('queue', 'station', 'charger_01', 1, 'amr_01')
    assert (d3, w3.position) == ('queue', 2)
    stations, _ = t.describe(list(world.values()))
    assert stations == [dict(id='charger_01', owner='amr_01', occupants=(), queue=('amr_02', 'amr_03'))]


def test_station_occupied_until_the_robot_physically_leaves():
    t = Traffic(STATIONS)
    t.request('amr_01', 'charger_01', {})
    missions = {'amr_01': mission('amr_01', 'charger_01', order=0), 'amr_02': mission('amr_02', 'charger_01', 'waiting', 1)}
    t.request('amr_02', 'charger_01', {})
    # amr_01 arrived and its mission succeeded: ownership ends, but it is still parked on the station.
    missions['amr_01'] = mission('amr_01', 'charger_01', 'succeeded')
    parked = [amr('amr_01', 63.4, 27.), amr('amr_02', 40, 22)]
    for sim in (1., 2., 30.):
        actions, waiting = t.step(sim, parked, missions, {})
        assert actions == [] and waiting['amr_02'].blocker == 'amr_01'
    # Still inside the occupancy disc (1.4 m from the pose): occupied.
    assert t.step(31., [amr('amr_01', 63.4, 28.4), amr('amr_02', 40, 22)], missions, {})[0] == []
    # Outside: the queue head goes, and becomes the owner.
    actions, _ = t.step(32., [amr('amr_01', 63.4, 28.6), amr('amr_02', 40, 22)], missions, {})
    assert actions == [('dispatch', 'amr_02')] and t.owners == {'charger_01': 'amr_02'}


def test_parked_robot_without_mission_blocks_the_station():
    t = Traffic(STATIONS)
    world = amrs(amr('amr_01', 63.5, 27.2), amr('amr_02', 40, 22))
    decision, info = t.request('amr_02', 'charger_01', world)
    assert decision == 'queue' and info.blocker == 'amr_01'


def test_cancel_and_replace_update_the_queue():
    t = Traffic(STATIONS)
    t.request('amr_01', 'charger_01', {})
    t.request('amr_02', 'charger_01', {})
    t.request('amr_03', 'charger_01', {})
    t.withdraw('amr_02')                                  # queued mission cancelled
    assert t.queues['charger_01'] == ['amr_03']
    assert t.request('amr_03', 'dock_03', {}) == ('dispatch', None)   # replaced by another destination
    assert t.queues['charger_01'] == [] and t.owners == {'charger_01': 'amr_01', 'dock_03': 'amr_03'}
    t.mission_ended('amr_01')
    assert 'charger_01' not in t.owners


def test_queue_is_bounded():
    t = Traffic(STATIONS, queue_limit=1)
    t.request('amr_01', 'charger_01', {})
    assert t.request('amr_02', 'charger_01', {})[0] == 'queue'
    decision, reason = t.request('amr_03', 'charger_01', {})
    assert decision == 'reject' and 'queue full' in reason


def test_station_swap_cycle_is_broken_by_priority():
    """amr_01 parked on charger_01 wants pick_north_e1, where amr_03 is parked and wants charger_01."""
    t = Traffic(STATIONS)
    world = [amr('amr_01', 63.4, 27.), amr('amr_03', 39., 36.)]
    assert t.request('amr_01', 'pick_north_e1', amrs(*world))[0] == 'queue'
    assert t.request('amr_03', 'charger_01', amrs(*world))[0] == 'queue'
    missions = {'amr_01': mission('amr_01', 'pick_north_e1', 'waiting', 0), 'amr_03': mission('amr_03', 'charger_01', 'waiting', 1)}
    actions, _ = t.step(1., world, missions, {})
    assert actions == [('dispatch', 'amr_01')]            # older mission first; amr_03 still waits
    missions['amr_01'] = mission('amr_01', 'pick_north_e1', 'active', 0)
    assert t.step(2., world, missions, {})[0] == []      # amr_01 not out of charger_01 yet
    actions, _ = t.step(3., [amr('amr_01', 61.0, 25.0), amr('amr_03', 39., 36.)], missions, {})
    assert actions == [('dispatch', 'amr_03')]


def test_corridor_hold_before_entrance_and_resume_when_clear():
    t = Traffic(STATIONS, [AISLE, WIDE])
    missions = {'amr_01': mission('amr_01', 'pick_north_e1', order=0), 'amr_02': mission('amr_02', 'charger_01', order=1)}
    plan_in = (0.5, [(58., 22.5), (60., 22.5), (62.5, 22.5), (63.4, 24.), (63.4, 27.)])
    # amr_01 drives out of the charger aisle; amr_02's plan enters it 4 m ahead: held before the entrance.
    world = [amr('amr_01', 63.4, 25.), amr('amr_02', 58., 22.5)]
    actions, _ = t.step(1., world, missions, {'amr_01': (0.5, [(63.4, 25.), (63.4, 21.)]), 'amr_02': plan_in})
    assert actions[0][0] == 'hold' and actions[0][1] == 'amr_02' and actions[0][2].on == 'charger_aisle' and actions[0][2].blocker == 'amr_01'
    missions['amr_02'] = mission('amr_02', 'charger_01', 'waiting', 1)
    assert t.step(2., world, missions, {'amr_02': plan_in})[0] == []
    # amr_01 has left the aisle: amr_02 claims it and resumes.
    world = [amr('amr_01', 63.0, 20.5), amr('amr_02', 58.3, 22.5)]
    actions, _ = t.step(4., world, missions, {'amr_02': plan_in})
    assert actions == [('resume', 'amr_02')] and t.claims == {'charger_aisle': 'amr_02'}


def test_parked_robot_in_corridor_holds_nobody():
    t = Traffic(STATIONS, [AISLE])
    missions = {'amr_01': mission('amr_01', 'charger_01', 'succeeded'), 'amr_02': mission('amr_02', 'pick_north_e1', order=1)}
    world = [amr('amr_01', 63.4, 27.), amr('amr_02', 58., 22.5)]
    actions, _ = t.step(1., world, missions, {'amr_02': (0.5, [(58., 22.5), (62.5, 22.5), (63.4, 25.)])})
    assert actions == [] and t.claims == {'charger_aisle': 'amr_02'}


def test_simultaneous_corridor_approach_priority_claims():
    t = Traffic(STATIONS, [AISLE])
    missions = {'amr_01': mission('amr_01', 'x', order=0), 'amr_03': mission('amr_03', 'y', order=1)}
    world = [amr('amr_01', 63.4, 19.), amr('amr_03', 63.4, 49.)]
    plans = {'amr_01': (0.5, [(63.4, 19.), (63.4, 23.)]), 'amr_03': (0.5, [(63.4, 49.), (63.4, 45.)])}
    actions, _ = t.step(1., world, missions, plans)
    assert t.claims == {'charger_aisle': 'amr_01'} and actions == [('hold', 'amr_03', actions[0][2])]
    assert actions[0][2].blocker == 'amr_01'


def test_head_on_stall_lower_priority_yields_after_stall_time_only():
    t = Traffic(STATIONS, stall_seconds=12.)
    missions = {'amr_01': mission('amr_01', 'a', order=0, remaining=20.), 'amr_03': mission('amr_03', 'b', order=1, remaining=20.)}
    world = [amr('amr_01', 0., 22.5, 0.), amr('amr_03', 1.6, 22.5, 3.14159)]
    assert footprint_gap(world[0], world[1]) < 1.
    for sim in (0., 5., 11.):                             # a brief stop is not a deadlock
        assert t.step(sim, world, missions, {})[0] == []
    actions, _ = t.step(12.5, world, missions, {})
    assert [(a[0], a[1], a[2].kind, a[2].on) for a in actions] == [('hold', 'amr_03', 'robot', 'amr_01')]
    missions['amr_03'] = mission('amr_03', 'b', 'waiting', 1)
    # amr_01 passes: once it is more than 2 m away, amr_03 resumes.
    actions, _ = t.step(20., [amr('amr_01', 4.5, 21.0, 0.), amr('amr_03', 1.6, 22.5, 3.14159)], missions, {})
    assert actions == [('resume', 'amr_03')]


def test_stall_detection_runs_on_simulation_time():
    """Same simulation history, any wall-clock pace (RTF): same decision."""
    world = [amr('amr_01', 0., 22.5, 0.), amr('amr_03', 1.6, 22.5, 3.14159)]
    decisions = []
    for samples in ((0., 6., 12.5), (0., 1., 2., 3., 4., 5., 6., 7., 8., 9., 10., 11., 12., 12.5)):
        t = Traffic(STATIONS)
        missions = {'amr_01': mission('amr_01', 'a', order=0), 'amr_03': mission('amr_03', 'b', order=1)}
        decisions.append([a[:2] for sim in samples for a in t.step(sim, world, missions, {})[0]])
    assert decisions[0] == decisions[1] == [('hold', 'amr_03')]


def test_yield_swap_then_block_when_no_safe_resolution():
    t = Traffic(STATIONS, stall_seconds=10., max_yields=2)
    missions = {'amr_01': mission('amr_01', 'a', order=0), 'amr_03': mission('amr_03', 'b', order=1)}
    world = [amr('amr_01', 0., 22.5, 0.), amr('amr_03', 1.2, 22.5, 3.14159)]
    t.step(0., world, missions, {})
    assert [a[:2] for a in t.step(10.5, world, missions, {})[0]] == [('hold', 'amr_03')]
    missions['amr_03'] = mission('amr_03', 'b', 'waiting', 1)
    # amr_01 cannot pass the yielded amr_03: roles swapped once.
    t.step(11., world, missions, {})
    actions = t.step(21., world, missions, {})[0]
    assert [a[:2] for a in actions] == [('resume', 'amr_03'), ('hold', 'amr_01')]
    missions['amr_03'] = mission('amr_03', 'b', 'active', 1)
    missions['amr_01'] = mission('amr_01', 'a', 'waiting', 0)
    t.step(21.5, world, missions, {})
    # Still no way through: both stopped and reported, no further attempts.
    actions = t.step(32., world, missions, {})[0]
    assert sorted(a[:2] for a in actions) == [('block', 'amr_01'), ('block', 'amr_03')]


def test_contact_counts_as_conflict_and_parked_blocker_leads_to_block():
    t = Traffic(STATIONS, stall_seconds=12., block_seconds=30.)
    missions = {'amr_01': mission('amr_01', 'a', order=0), 'amr_02': mission('amr_02', 'b', 'succeeded')}
    world = [amr('amr_01', 0., 0., 0., reason='contact:amr_02'), amr('amr_02', 3.0, 0., 0.)]
    assert t._blocker(world[0], amrs(*world)) == 'amr_02'
    t.step(0., world, missions, {})
    assert t.step(20., world, missions, {})[0] == []      # behind a parked robot: wait for Nav2 first
    actions = t.step(30.5, world, missions, {})[0]
    assert [(a[0], a[1], a[2].on) for a in actions] == [('block', 'amr_01', 'amr_02')]


def test_progress_resets_stall_timer():
    t = Traffic(STATIONS, stall_seconds=12.)
    missions = {'amr_01': mission('amr_01', 'a', order=0, remaining=10.), 'amr_03': mission('amr_03', 'b', order=1, remaining=10.)}
    near = lambda x: [amr('amr_01', x, 22.5), amr('amr_03', x+1.4, 22.5, 3.14)]
    t.step(0., near(0.), missions, {})
    t.step(8., near(0.5), missions, {})                    # moved 0.5 m: progress
    assert t.step(15., near(0.5), missions, {})[0] == []  # only 7 s since the last progress


FORK = {'EMP-1': (4.55, 1.98, 0.8)}


def forklift(x, y, yaw=0., speed=0.):
    return SimpleNamespace(id='EMP-1', type='forklift', x=x, y=y, yaw=yaw, speed=speed, reason=None)


def test_robot_stalled_by_a_stopped_forklift_yields_and_resumes_when_it_has_passed():
    t = Traffic(STATIONS, vehicles=FORK)
    missions = {'amr_01': mission('amr_01', 'dock_03')}
    robot = amr('amr_01', 60.5, 22.9, -1.57)
    stopped = forklift(62.3, 21.0)                       # body 0.4 m from the robot, standing
    for sim in (0., 6., 11.9):
        assert t.step(sim, [robot, stopped], missions, {})[0] == []      # a brief stop never qualifies
    actions, _ = t.step(12.1, [robot, stopped], missions, {})
    assert actions == [('hold', 'amr_01', actions[0][2])] and actions[0][2].blocker == 'EMP-1'
    missions['amr_01'] = mission('amr_01', 'dock_03', 'waiting')
    assert t.step(14.5, [robot, stopped], missions, {})[0] == []          # still in the way
    gone = forklift(56.0, 24.0, 3.14, 1.2)                                 # passed and drove on
    assert t.step(16., [robot, gone], missions, {})[0] == [('resume', 'amr_01')]


def test_passing_forklift_is_temporary_and_a_forklift_that_cannot_leave_ends_in_block():
    t = Traffic(STATIONS, vehicles=FORK)
    missions = {'amr_01': mission('amr_01', 'dock_03')}
    robot = amr('amr_01', 60.5, 22.9, -1.57)
    t.step(0., [robot, forklift(62.3, 21.0, speed=.5)], missions, {})
    assert t.step(13., [robot, forklift(62.3, 21.0, speed=.5)], missions, {})[0] == []
    stopped = forklift(62.3, 21.0)
    assert t.step(13.5, [robot, stopped], missions, {})[0][0][0] == 'hold'
    missions['amr_01'] = mission('amr_01', 'dock_03', 'waiting')
    assert t.step(30., [robot, stopped], missions, {})[0] == []
    actions, _ = t.step(43.6, [robot, stopped], missions, {})               # held block_seconds, no way out
    assert [(a[0], a[1], a[2].on) for a in actions] == [('block', 'amr_01', 'EMP-1')]


def test_forklift_box_gap_uses_its_own_dimensions():
    robot, f = amr('amr_01', 60.5, 22.9, -1.57), forklift(62.3, 21.0)
    assert abs(footprint_gap(robot, f, dims_b=FORK['EMP-1']) - footprint_gap(robot, f)) > .5


# ---------------------------------------------------------------------------------- people (Phase 8.1)
def person(pid, x, y, z=0.03, state='waiting', reason=None):
    return SimpleNamespace(id=pid, type='human', x=x, y=y, z=z, yaw=0., speed=0., state=state, reason=reason)


def test_robot_stopped_by_a_person_is_held_after_the_stall_time_and_resumes_when_clear():
    t = Traffic(STATIONS)
    missions = {'amr_01': mission('amr_01', 'dock_03')}
    robot = amr('amr_01', 39.0, 36.0, 1.57, reason='rotation_stop:COL-07')
    beside = person('COL-07', 38.2, 36.0)
    assert t.step(0., [robot, beside], missions, {})[0] == []
    assert t.step(11., [robot, beside], missions, {})[0] == []            # a brief stop is not a conflict
    actions, _ = t.step(12.5, [robot, beside], missions, {})
    assert actions == [('hold', 'amr_01', t.holds['amr_01'] and actions[0][2])]
    info = actions[0][2]
    assert (info.kind, info.on, info.blocker) == ('person', 'COL-07', 'COL-07')
    missions['amr_01'] = mission('amr_01', 'dock_03', 'waiting')
    # Still beside the robot: stays held (no cancel/resend loop).
    assert t.step(15., [amr('amr_01', 39.0, 36.0, 1.57), beside], missions, {})[0] == []
    # The person stepped aside: resumed.
    aside = person('COL-07', 39.0, 38.0, reason='yield')
    actions, _ = t.step(16., [amr('amr_01', 39.0, 36.0, 1.57), aside], missions, {})
    assert actions == [('resume', 'amr_01')]


def test_person_that_cannot_make_room_ends_in_an_explicit_block():
    t = Traffic(STATIONS, person_block_seconds=60.)
    missions = {'amr_01': mission('amr_01', 'dock_03')}
    robot = amr('amr_01', 39.0, 36.0, 1.57, reason='rotation_stop:COL-07')
    stuck = person('COL-07', 38.2, 36.0, reason='no_space')
    t.step(0., [robot, stuck], missions, {})
    actions, _ = t.step(12.5, [robot, stuck], missions, {})
    assert actions[0][0] == 'hold'
    missions['amr_01'] = mission('amr_01', 'dock_03', 'waiting')
    assert t.step(60., [robot, stuck], missions, {})[0] == []
    actions, _ = t.step(72.6, [robot, stuck], missions, {})
    assert [(a[0], a[1], a[2].kind, a[2].on) for a in actions] == [('block', 'amr_01', 'person', 'COL-07')]


def test_person_holds_are_bounded_per_mission():
    t = Traffic(STATIONS, max_person_holds=1)
    missions = {'amr_01': mission('amr_01', 'dock_03')}
    robot = amr('amr_01', 39.0, 36.0, 1.57, reason='protective_stop:COL-07')
    near = person('COL-07', 39.0, 34.9)
    t.step(0., [robot, near], missions, {})
    assert t.step(12.5, [robot, near], missions, {})[0][0][0] == 'hold'
    missions['amr_01'] = mission('amr_01', 'dock_03', 'waiting')
    t.step(15., [robot, person('COL-07', 39.0, 31.0)], missions, {})      # resumed
    missions['amr_01'] = mission('amr_01', 'dock_03', 'active')
    t.step(16., [robot, near], missions, {})
    actions, _ = t.step(29., [robot, near], missions, {})
    assert [(a[0], a[2].kind) for a in actions] == [('block', 'person')]


def test_vehicle_conflicts_take_precedence_over_people_and_office_people_are_ignored():
    t = Traffic(STATIONS)
    missions = {'amr_01': mission('amr_01', 'charger_01', order=0), 'amr_02': mission('amr_02', 'dock_03', order=1)}
    a, b = amr('amr_01', 63.4, 30.0, 1.57), amr('amr_02', 63.4, 31.4, -1.57)
    office = person('COL-15', 63.4, 30.5, z=5.13)                       # on the mezzanine, not in the way
    floor = person('COL-07', 62.3, 30.7)
    t.step(0., [a, b, office, floor], missions, {})
    actions, _ = t.step(12.5, [a, b, office, floor], missions, {})
    assert [(x[0], x[1], x[2].kind) for x in actions] == [('hold', 'amr_02', 'robot')]
    t2 = Traffic(STATIONS)
    lone = {'amr_01': mission('amr_01', 'charger_01')}
    t2.step(0., [a, office], lone, {})
    assert t2.step(12.5, [a, office], lone, {})[0] == []


# ---------------------------------------------------------------------------------- operational routes (Phase 8.2)
def test_corridor_claims_follow_the_operational_route_without_a_nav2_plan():
    """A graph mission claims (or is held before) the capacity-1 corridor its route enters, even
    before Nav2 has published a plan or when the plan is stale."""
    t = Traffic(STATIONS, [AISLE])
    missions = {'amr_01': mission('amr_01', 'charger_01', order=0), 'amr_02': mission('amr_02', 'charger_01', order=1)}
    inside = amr('amr_01', 63.4, 30.0, 1.57)                      # driving through the charger aisle
    approaching = amr('amr_02', 63.4, 17.0, 1.57)
    route = [(63.4, 17.0+0.5*k) for k in range(20)]               # densified route, enters the aisle at y = 22
    actions, _ = t.step(0., [inside, approaching], missions, {}, {'amr_02': route})
    assert [(a[0], a[1], a[2].kind, a[2].on) for a in actions] == [('hold', 'amr_02', 'corridor', 'charger_aisle')]
    # The same robot with only a stale plan and no route is not held (no current intent known).
    t2 = Traffic(STATIONS, [AISLE])
    assert t2.step(0., [inside, approaching], missions, {'amr_02': (10., route)})[0] == []


def test_nav2_failure_next_to_a_person_becomes_a_bounded_person_hold():
    t = Traffic(STATIONS, max_person_holds=2)
    robot = amr('amr_01', 39.6, 27.4, 1.47)
    people = [robot, person('COL-07', 38.95, 27.36), person('COL-15', 39.6, 27.9, z=5.13)]
    assert t.person_blocker('amr_01', people) == 'COL-07'                    # mezzanine person ignored
    assert t.hold_for_person('amr_01', 'COL-07', 10., 'm1')[0] == 'hold'
    assert t.person_holds_now() == {'amr_01': 'COL-07'}
    t.holds.clear()
    assert t.hold_for_person('amr_01', 'COL-07', 20., 'm1')[0] == 'hold'
    kind, robot_id, info = t.hold_for_person('amr_01', 'COL-07', 30., 'm1')
    assert (kind, info.kind, info.on) == ('block', 'person', 'COL-07') and t.person_holds_now() == {}


def test_person_hold_resumes_when_the_person_reports_having_made_room():
    """A person standing at a yield spot beside the robot (0.4 m, out of its disc and lane) has made
    room: the hold ends without waiting for 1 m of distance (the p82_d_rtf1 worker_aisle block)."""
    t = Traffic(STATIONS)
    missions = {'amr_01': mission('amr_01', 'pick_north_e1', 'waiting')}
    robot = amr('amr_01', 38.35, 27.03, 1.57)
    t.hold_for_person('amr_01', 'COL-07', 0., missions['amr_01'].id)
    beside_working = person('COL-07', 37.55, 27.0, state='working')
    assert t.step(5., [robot, beside_working], missions, {})[0] == []
    beside_yielding = person('COL-07', 37.55, 27.0, state='waiting', reason='yield')
    assert t.step(6., [robot, beside_yielding], missions, {})[0] == [('resume', 'amr_01')]


def test_junctions_of_wide_corridors_on_the_campus_scene():
    import json
    from pathlib import Path
    from digital_twin_gateway.world.traffic import junctions
    scene = Path(__file__).resolve().parents[2]/'atlas_scene/config/atlas_campus.scene.json'
    corridors = [Corridor.from_scene(c) for c in json.loads(scene.read_text())['navigation']['corridors']]
    found = {j.id: (j.x_min, j.x_max, j.y_min, j.y_max) for j in junctions(corridors)}
    assert found['junction:spine_west/north_cross_aisle'] == (-3., 1., 19., 26.)
    assert {'junction:spine_east/north_cross_aisle', 'junction:spine_west/south_cross_aisle', 'junction:spine_east/south_cross_aisle',
            'junction:front_passage_c/south_cross_aisle', 'junction:front_passage_c/dock_aisle'} <= set(found)
    assert all(j.capacity == 1 for j in junctions(corridors))
    # narrow corridors never make junctions (they are gated already); disabled with junction_gap=None
    assert not junctions([AISLE, WIDE])
    assert not [c for c in Traffic(STATIONS, corridors, junction_gap=None).corridors if c.id.startswith('junction:')]


def test_side_by_side_robots_are_serialized_at_the_junction():
    """Regression (acceptance A, 2026-12-07): amr_01 and amr_02 left their chargers together, drove side by side up
    the 4 m spine_west (capacity 2) and both turned west at its junction with the north cross aisle: their paths
    merged and they touched. The junction is a capacity-1 zone: the second robot is held before it."""
    spine = Corridor('spine_west', -3., 1., -15.5, 18.5, 2)
    t = Traffic(STATIONS, [spine, WIDE])
    missions = {'amr_01': mission('amr_01', 'pick_north_w1', order=0), 'amr_02': mission('amr_02', 'production_w', order=1)}
    route = lambda x: [(x, y) for y in range(13, 23)]+[(-1.-k, 22.5) for k in range(1, 20)]
    world = [amr('amr_01', .5, 14., 1.6), amr('amr_02', -2.5, 14., 1.5)]
    actions, _ = t.step(1., world, missions, {}, routes={'amr_01': route(.5), 'amr_02': route(-2.5)})
    assert t.claims == {'junction:spine_west/north_cross_aisle': 'amr_01'}
    assert actions[0][:2] == ('hold', 'amr_02') and actions[0][2].on == 'junction:spine_west/north_cross_aisle' and actions[0][2].blocker == 'amr_01'
    missions['amr_02'] = mission('amr_02', 'production_w', 'waiting', 1)
    # amr_01 is inside the junction: amr_02 stays held
    world = [amr('amr_01', -.5, 22., 3.), amr('amr_02', -2.5, 14.3, 1.5)]
    assert t.step(5., world, missions, {}, routes={'amr_01': [(-.5, 22.)]+route(.5)[10:], 'amr_02': route(-2.5)})[0] == []
    # amr_01 has left it (westwards): amr_02 claims the junction and resumes
    world = [amr('amr_01', -6., 22.5, 3.14), amr('amr_02', -2.5, 14.3, 1.5)]
    actions, _ = t.step(9., world, missions, {}, routes={'amr_01': [(-6. - k, 22.5) for k in range(10)], 'amr_02': route(-2.5)})
    assert actions == [('resume', 'amr_02')] and t.claims.get('junction:spine_west/north_cross_aisle') == 'amr_02'


def test_mutual_hold_at_adjacent_junctions_is_resolved_with_a_current_blocker():
    """Regression (Phase 15, start order F, 2026-12-07): amr_03 was held before junction spine_west/north_cross_aisle
    while amr_01 was passing it; amr_01 left, amr_02 (older mission) drove into that junction and was held before
    junction spine_east/north_cross_aisle, where amr_03 stood. amr_03's hold still named amr_01, so the rule "two
    robots each held for the other's corridor: the higher-priority one goes" never matched and both waited for ten
    minutes. The hold now follows its current blocker, and the older mission goes."""
    west = Corridor('spine_west', -3., 1., -15.5, 18.5, 2)
    east = Corridor('spine_east', 3., 7., -15.5, 18.5, 2)
    t = Traffic(STATIONS, [west, east, WIDE])
    jw, je = 'junction:spine_west/north_cross_aisle', 'junction:spine_east/north_cross_aisle'
    missions = {'amr_01': mission('amr_01', 'a', order=0), 'amr_02': mission('amr_02', 'charger_01', order=1),
                'amr_03': mission('amr_03', 'pick_south_w2', order=2)}
    west_bound = [(5. - k*.5, 21.) for k in range(30)]            # amr_03: through je, then jw
    east_bound = [(-1. + k*.5, 21.5) for k in range(30)]          # amr_02: through jw, then je
    # amr_01 is in jw; amr_03 (inside je) approaches jw: held, blocker amr_01.
    world = [amr('amr_01', -1., 22.5, 3.14), amr('amr_02', -1., 10., 1.57), amr('amr_03', 5.5, 21., 3.14)]
    actions, _ = t.step(1., world, missions, {}, routes={'amr_01': [(-1. - k, 22.5) for k in range(10)], 'amr_03': west_bound})
    assert ('hold', 'amr_03') in [a[:2] for a in actions] and t.holds['amr_03'].blocker == 'amr_01'
    missions['amr_03'] = mission('amr_03', 'pick_south_w2', 'waiting', 2)
    # amr_01 has gone west; amr_02 drove into jw and now approaches je, where amr_03 stands: held for amr_03.
    missions['amr_01'] = mission('amr_01', 'a', 'succeeded', 0)
    world = [amr('amr_01', -30., 22.5), amr('amr_02', -1.1, 21.3, 0.), amr('amr_03', 5.5, 21.1, 3.14)]
    routes = {'amr_02': east_bound, 'amr_03': west_bound}
    actions, _ = t.step(5., world, missions, {}, routes=routes)
    assert ('hold', 'amr_02') in [a[:2] for a in actions]
    assert t.holds['amr_03'].blocker == 'amr_02' and ('waiting', 'amr_03') in [a[:2] for a in actions]
    missions['amr_02'] = mission('amr_02', 'charger_01', 'waiting', 1)
    # Next round: the mutual hold is recognised; the older mission (amr_02) claims je and resumes, amr_03 waits.
    actions, _ = t.step(8., world, missions, {}, routes=routes)
    assert actions == [('resume', 'amr_02')] and t.claims.get(je) == 'amr_02' and 'amr_03' in t.holds


def test_three_robot_hold_cycle_on_the_cross_aisle_lets_the_oldest_mission_go():
    """Regression (Phase 15 E2E J, 2026-12-07): on the north cross aisle between the two spine junctions, amr_01
    (oldest mission, eastbound, between the junctions) waited for amr_03 standing in the east junction, amr_03
    (westbound) waited for amr_02 in the west junction, and amr_02 (eastbound) waited for the east junction amr_01 had
    claimed: a three-robot cycle. The oldest mission of a hold cycle goes."""
    west = Corridor('spine_west', -3., 1., -15.5, 18.5, 2)
    east = Corridor('spine_east', 3., 7., -15.5, 18.5, 2)
    t = Traffic(STATIONS, [west, east, WIDE])
    jw, je = 'junction:spine_west/north_cross_aisle', 'junction:spine_east/north_cross_aisle'
    missions = {'amr_01': mission('amr_01', 'pick_south_e1', 'waiting', 0), 'amr_02': mission('amr_02', 'charger_01', 'waiting', 1),
                'amr_03': mission('amr_03', 'pick_south_w2', 'waiting', 2)}
    east_bound = lambda x0: [(x0 + k*.5, 22.5) for k in range(40)]
    routes = {'amr_01': east_bound(2.), 'amr_02': east_bound(-1.), 'amr_03': [(5. - k*.5, 21.5) for k in range(30)]}
    world = [amr('amr_01', 2.08, 22.44, .15), amr('amr_02', -1.14, 21.32, 1.54), amr('amr_03', 5.37, 21.64, 1.89)]
    t.holds = {'amr_01': Hold('corridor', je, 'amr_03', 0.), 'amr_02': Hold('corridor', je, 'amr_01', 0.),
               'amr_03': Hold('corridor', jw, 'amr_02', 0.)}
    t.claims = {jw: 'amr_02', je: 'amr_01'}
    actions, _ = t.step(10., world, missions, {}, routes=routes)
    assert [a for a in actions if a[0] == 'resume'] == [('resume', 'amr_01')]
    assert t.claims[je] == 'amr_01' and {'amr_02', 'amr_03'} <= set(t.holds)
    # without a cycle (amr_03 waits for nobody held) nothing changes: amr_01 keeps waiting for amr_03
    t2 = Traffic(STATIONS, [west, east, WIDE])
    t2.holds = {'amr_01': Hold('corridor', je, 'amr_03', 0.), 'amr_03': Hold('corridor', jw, 'amr_09', 0.)}
    actions, _ = t2.step(10., world, missions, {}, routes={'amr_01': routes['amr_01'], 'amr_03': routes['amr_03']})
    assert ('resume', 'amr_01') not in actions
