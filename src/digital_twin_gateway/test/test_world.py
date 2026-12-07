import json
from pathlib import Path
import math
from datetime import datetime, timezone
import pytest
from fastapi.testclient import TestClient
from digital_twin_gateway.api.app import create_app
from digital_twin_gateway.config import Settings
from digital_twin_gateway.world.models import CommandResult, WorldObstacle
from digital_twin_gateway.world.registration import Registration
from digital_twin_gateway.world.store import WorldStore
from conftest import Runtime, Timer

ROOT = Path(__file__).resolve().parents[3]
from test_state import assert_schema

REG = Registration('reg', 0., 2., -math.pi/2, 'sha')  # campus: map origin at the spawn (2, 0, pi/2)


def engine(**changes):
    entity = dict(id='amr_01', type='amr', x=2., y=0., z=0., yaw=math.pi/2, vx=0., vy=.4, wz=0., speed=.4,
                  state='moving', activity=None, activity_progress=0., carrying=False, look=0.,
                  field_state='warning', field_length=.46, reason=None)
    worker = dict(entity, id='COL-01', type='human', state='working', activity='scan', activity_progress=.5,
                  field_state='free', field_length=0.)
    return {'session_id': 'engine-a', 'sim_time': 12.5, 'rtf': 1.0, 'target_rtf': 1.0, 'paused': False,
            'overruns': 0, 'scene_sha256': 'abc', 'entities': [entity, worker],
            'obstacles': [dict(id='obstacle_0001', kind='box', origin='user', x=5., y=1., yaw=0.,
                               length=.62, width=.52, height=.5)], **changes}


@pytest.fixture
def store():
    timer = Timer()
    s = WorldStore(Settings(), REG, timer, lambda: datetime(2026, 10, 31, tzinfo=timezone.utc), lambda: 1.0)
    s.set_ros_initialized(True)
    return s, timer


def test_snapshot_matches_contract_and_ages(store):
    s, timer = store
    first = s.snapshot().model_dump(mode='json')
    assert_schema(first, 'world-state.v1')
    assert first['simulation']['backend'] == 'none' and first['entities'] == []
    s.update_engine(engine())
    s.add_event(dict(seq=1, sim_time=12., kind='obstacle_added', entity='obstacle_0001', other='', detail='box', x=5., y=1.))
    s.add_event(dict(seq=1, sim_time=12., kind='duplicate', entity='', other='', detail='', x=0., y=0.))
    live = s.snapshot().model_dump(mode='json')
    assert_schema(live, 'world-state.v1')
    assert live['simulation']['status'] == 'running' and live['connection']['registration'] == 'verified'
    assert [e['kind'] for e in live['events']] == ['obstacle_added']
    assert live['robots'][0]['id'] == 'amr_01' and live['sequence'] > first['sequence']
    timer.value = 3.
    assert s.snapshot().simulation.status == 'stalled'
    timer.value = 11.
    stale = s.snapshot()
    # Last values are kept but explicitly offline; nothing is invented.
    assert stale.simulation.status == 'offline' and stale.entities[0].x == 2.


def test_new_engine_session_resets_events(store):
    s, _ = store
    s.update_engine(engine())
    s.add_event(dict(seq=5, sim_time=1., kind='contact', entity='amr_01', other='structure', detail='', x=0., y=0.))
    s.update_engine(engine(session_id='engine-b'))
    s.add_event(dict(seq=1, sim_time=1., kind='resumed', entity='simulation', other='', detail='', x=0., y=0.))
    assert [e.kind for e in s.snapshot().events] == ['resumed']


def test_plan_converted_to_world_or_omitted(store):
    s, _ = store
    s.update_engine(engine())
    s.update_plan('amr_01', [(0., 0.), (10., 0.)], 'map')
    path = s.snapshot().robots[0].path
    assert path[0] == pytest.approx((2., 0.)) and path[1] == pytest.approx((2., 10.))
    s.update_plan('amr_01', [(0., 0.)], 'odom')
    robot = s.snapshot().robots[0]
    assert robot.path == () and 'unsupported' in robot.path_omitted_reason
    s.update_plan('amr_01', [(float(i), 0.) for i in range(1000)], 'map')
    assert len(s.snapshot().robots[0].path) <= 256


def test_registration_round_trip():
    for wx, wy in [(2., 0.), (-55., 36.), (63.4, 33.)]:
        assert REG.map_to_world(*REG.world_to_map(wx, wy)) == pytest.approx((wx, wy))
    assert REG.world_to_map(2., 0.) == pytest.approx((0., 0.))
    assert REG.world_yaw_to_map(math.pi/2) == pytest.approx(0.)


class FakeCommands:
    def __init__(self):
        self.calls = []

    async def add_obstacle(self, request):
        self.calls.append(('add', request.kind))
        if request.x > 100:
            return CommandResult(accepted=False, reason='outside the building')
        return CommandResult(accepted=True, reason=None, obstacle=WorldObstacle(
            id='obstacle_0001', kind=request.kind, origin='user', x=request.x, y=request.y, yaw=0., length=1., width=1., height=1.))

    async def remove_obstacle(self, identifier=''):
        self.calls.append(('remove', identifier))
        return CommandResult(accepted=True, reason=None, removed=1)


def test_world_routes_commands_and_socket(tmp_path):
    scene = tmp_path/'scene.json'
    scene.write_text('{"stations": [{"id": "dock_01", "pose": [1, 2, 0, 0, 0, 0]}]}')
    fake = FakeCommands()

    class CommandRuntime(Runtime):
        commands = fake
    settings = Settings(world_scene_path=str(scene), world_publication_hz=50)
    with TestClient(create_app(settings, Runtime)) as client:
        assert client.post('/api/v1/obstacles', json={'kind': 'cone', 'x': 1, 'y': 2}).status_code == 503
    with TestClient(create_app(settings, CommandRuntime)) as client:
        assert_schema(client.get('/api/v1/world').json(), 'world-state.v1')
        assert client.get('/api/v1/world/scene').json()['stations'][0]['id'] == 'dock_01'
        created = client.post('/api/v1/obstacles', json={'kind': 'cone', 'x': 1, 'y': 2})
        assert created.status_code == 201 and created.json()['obstacle']['kind'] == 'cone'
        assert_schema(created.json(), 'command-result.v1')
        rejected = client.post('/api/v1/obstacles', json={'kind': 'box', 'x': 500, 'y': 2})
        assert rejected.status_code == 409 and rejected.json()['reason'] == 'outside the building'
        assert client.post('/api/v1/obstacles', json={'kind': 'piano', 'x': 1, 'y': 2}).status_code == 422
        assert client.post('/api/v1/obstacles', json={'kind': 'cone', 'x': 1, 'y': 2, 'extra': 1}).status_code == 422
        assert client.delete('/api/v1/obstacles').json()['removed'] == 1
        preflight = client.options('/api/v1/obstacles', headers={'Origin': 'http://localhost:5173',
                                   'Access-Control-Request-Method': 'POST', 'Access-Control-Request-Headers': 'content-type'})
        assert preflight.status_code == 200
        with client.websocket_connect('/ws/v1/world?protocol_version=1.0') as socket:
            first = socket.receive_json()
            assert_schema(first, 'world-state.v1')
            assert socket.receive_json()['sequence'] > first['sequence']
    assert ('remove', '') in fake.calls


def test_fleet_navigation_is_per_robot(store):
    """Each AMR has its own interlock, plan and availability; nothing is shared or reattributed."""
    s, timer = store
    amr = engine()['entities'][0]
    s.update_engine(engine(entities=[amr, dict(amr, id='amr_02', x=-5.), dict(amr, id='amr_03', x=9.)]))
    s.update_interlock('amr_02', 'ready')
    s.update_plan('amr_03', [(0., 0.), (0., 4.)], 'map')
    snap = s.snapshot()
    assert_schema(snap.model_dump(mode='json'), 'world-state.v1')
    robots = {r.id: r for r in snap.robots}
    assert set(robots) == {'amr_01', 'amr_02', 'amr_03'}
    assert robots['amr_02'].interlock_ready and robots['amr_02'].interlock_availability == 'online'
    assert robots['amr_01'].interlock is None and not robots['amr_01'].interlock_ready
    assert robots['amr_03'].path and robots['amr_01'].path == () and robots['amr_02'].path == ()
    # Fleet navigation availability is the least available robot's (amr_01/amr_03 never reported).
    assert snap.connection.navigation == 'unknown'
    for robot in ('amr_01', 'amr_03'):
        s.update_interlock(robot, 'Missing or stale scan')
    assert s.snapshot().connection.navigation == 'online'
    timer.value = 3.
    s.update_interlock('amr_01', 'ready')
    snap = s.snapshot()
    assert {r.id: r.interlock_availability for r in snap.robots} == {'amr_01': 'online', 'amr_02': 'stale', 'amr_03': 'stale'}
    assert snap.connection.navigation == 'stale'


def test_fleet_settings_reject_duplicates():
    from pydantic import ValidationError
    from digital_twin_gateway.config import FleetRobot
    assert [r.topic('plan') for r in Settings().fleet] == ['/plan', '/amr_02/plan', '/amr_03/plan']
    with pytest.raises(ValidationError):
        Settings(fleet=(FleetRobot(id='amr_01'), FleetRobot(id='amr_01', namespace='x')))
    with pytest.raises(ValidationError):
        Settings(fleet=(FleetRobot(id='amr_01'), FleetRobot(id='amr_02')))   # both on the root topics


def test_missions_go_to_the_robots_own_nav2(store):
    """start_mission sends the goal to the requested robot's NavigateToPose client only."""
    import asyncio
    from types import SimpleNamespace
    pytest.importorskip('nav2_msgs')
    from nav2_msgs.action import NavigateToPose
    from digital_twin_gateway.ros.world import Commands
    from digital_twin_gateway.world.models import MissionRequest
    s, _ = store
    s.update_engine(engine())          # fresh telemetry: missions are refused without it
    sent = []

    class Client:
        def __init__(self, robot):
            self.robot = robot

        def server_is_ready(self):
            return True

        def send_goal_async(self, goal, feedback_callback=None):
            sent.append((self.robot, goal.pose.pose.position.x, goal.pose.pose.position.y))
            future = SimpleNamespace(add_done_callback=lambda cb: cb(future), exception=lambda: None,
                                     result=lambda: SimpleNamespace(accepted=False))
            return future

    commands = object.__new__(Commands)
    from builtin_interfaces.msg import Time
    commands.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)))
    commands.store, commands.settings, commands.NavigateToPose, commands.goals = s, Settings(), NavigateToPose, {}
    commands.stations = {'dock_01': {'pose': [2., 4., 0, 0, 0, 0]}}
    from digital_twin_gateway.world.traffic import Traffic
    commands.traffic, commands.tokens, commands.intent, commands.recovery_mark = Traffic({'dock_01': (2., 4., 0.)}), {}, {}, {}
    commands.navigate = {r.id: Client(r.id) for r in Settings().fleet}
    commands.routing, commands.routes, commands.replan_requests = None, {}, {}
    commands.dirty, commands.last_replan, commands.pending_timing = set(), {}, {}

    async def run(robot):
        return await commands.start_mission(MissionRequest(robot_id=robot, destination='dock_01', strategy='direct'))
    result = asyncio.run(run('amr_02'))
    assert sent == [('amr_02', pytest.approx(4.), pytest.approx(0.))]   # world (2, 4) → map (4, 0)
    assert not result.accepted and s.mission('amr_02').status == 'rejected' and s.mission('amr_01') is None
    unknown = asyncio.run(run('amr_09'))
    assert not unknown.accepted and 'unknown robot' in unknown.reason and len(sent) == 1


def test_graph_missions_send_route_objectives_to_the_robots_own_navigate_through_poses(store):
    """A graph mission (the default strategy) plans the operational route from the robot's engine pose
    and sends its objectives (map frame) to that robot's NavigateThroughPoses client only; without a
    usable graph it is refused with the reason, and direct missions are unaffected."""
    import asyncio
    from types import SimpleNamespace
    pytest.importorskip('nav2_msgs')
    pytest.importorskip('amr_route_planner')
    from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
    from digital_twin_gateway.ros.world import Commands
    from digital_twin_gateway.world.models import MissionRequest
    from digital_twin_gateway.world.routing import RoutingUnavailable, MissionRouting
    from digital_twin_gateway.world.registration import load as load_registration
    from digital_twin_gateway.world.traffic import Traffic
    s, _ = store
    s.update_engine(engine())          # fresh telemetry: missions are refused without it
    registration = load_registration(ROOT/'src/amr_navigation/maps/campus_registration.json')
    try:
        routing = MissionRouting(ROOT/'src/atlas_scene/config/atlas_campus.scene.json', registration)
    except RoutingUnavailable as error:
        pytest.skip(f'campus routing unavailable here: {error}')
    s.registration = registration
    sent = []

    class Client:
        def __init__(self, robot, kind):
            self.robot, self.kind = robot, kind

        def server_is_ready(self):
            return True

        def send_goal_async(self, goal, feedback_callback=None):
            poses = goal.poses if self.kind == 'through' else [goal.pose]
            sent.append((self.kind, self.robot, [(p.pose.position.x, p.pose.position.y) for p in poses]))
            future = SimpleNamespace(add_done_callback=lambda cb: cb(future), exception=lambda: None,
                                     result=lambda: SimpleNamespace(accepted=False))
            return future

    commands = object.__new__(Commands)
    from builtin_interfaces.msg import Time
    commands.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)))
    commands.store, commands.settings, commands.goals = s, Settings(), {}
    commands.NavigateToPose, commands.NavigateThroughPoses = NavigateToPose, NavigateThroughPoses
    stations = json.loads((ROOT/'src/atlas_scene/config/atlas_campus.scene.json').read_text())['stations']
    commands.stations = {st['id']: st for st in stations}
    commands.traffic = Traffic({st['id']: tuple(st['pose'][:2])+(st['pose'][5],) for st in stations})
    commands.tokens, commands.intent, commands.recovery_mark = {}, {}, {}
    commands.routes, commands.replan_requests, commands.closed = {}, {}, {}
    commands.dirty, commands.last_replan, commands.pending_timing = set(), {}, {}
    commands.navigate = {r.id: Client(r.id, 'to_pose') for r in Settings().fleet}
    commands.through = {r.id: Client(r.id, 'through') for r in Settings().fleet}
    commands.routing, commands.routing_error = routing, None
    poses = {'amr_01': (2., 0., 1.5708), 'amr_02': (-5., 0., 1.5708), 'amr_03': (9., 0., 1.5708)}
    entities = [SimpleNamespace(id=r, type='amr', x=p[0], y=p[1], yaw=p[2], reason=None) for r, p in poses.items()]
    commands._amrs = lambda: {e.id: e for e in entities}

    async def run(robot, destination, strategy='graph'):
        return await commands.start_mission(MissionRequest(robot_id=robot, destination=destination, strategy=strategy))
    asyncio.run(run('amr_03', 'pick_north_e1'))
    assert [(k, r) for k, r, _ in sent] == [('through', 'amr_03')]
    mission = s.mission('amr_03')
    assert mission.strategy == 'graph' and mission.route is not None and mission.route.revision == 1
    assert mission.route.waypoints[-1][:2] == pytest.approx((39., 36.)) and 'aisle_n_e39' in mission.route.narrow_corridors
    last = sent[0][2][-1]
    assert last == pytest.approx(registration.world_to_map(39., 36.), abs=1e-3)      # objectives in the map frame
    asyncio.run(run('amr_01', 'dock_05', 'direct'))
    assert [(k, r) for k, r, _ in sent][1:] == [('to_pose', 'amr_01')]
    commands.routing, commands.routing_error = None, 'campus graph is stale'
    refused = asyncio.run(run('amr_02', 'dock_03'))
    assert not refused.accepted and 'graph routing unavailable: campus graph is stale' in refused.reason and len(sent) == 2


def test_battery_block_from_engine_entity():
    from types import SimpleNamespace
    from digital_twin_gateway.ros.world import battery_of
    from digital_twin_gateway.world.models import Battery
    amr = SimpleNamespace(type='amr', battery_pct=22.4, battery_charging=False, battery_energy_wh=224., battery_capacity_wh=1000.,
                          battery_remaining_s=-1.)
    b = battery_of(amr, 12.5)
    assert b['level'] == 'low' and b['remaining_s'] is None and Battery(**b).percent == 22.4
    assert battery_of(SimpleNamespace(**{**vars(amr), 'battery_pct': 9.}), 1.)['level'] == 'critical'
    assert battery_of(SimpleNamespace(**{**vars(amr), 'battery_pct': 60.}), 1., 70., 20.)['level'] == 'low'
    assert battery_of(SimpleNamespace(type='human'), 1.) is None               # no battery fields
    assert battery_of(SimpleNamespace(**{**vars(amr), 'battery_capacity_wh': 0.}), 1.) is None
    with pytest.raises(ValueError):
        battery_of(SimpleNamespace(**{**vars(amr), 'battery_pct': float('nan')}), 1.)


def test_missions_refused_on_stale_telemetry(store):
    """Acceptance G: no command acts on stale data. Without telemetry, or with telemetry older than the stale
    threshold, start_mission is refused with the reason before anything reaches Nav2."""
    import asyncio
    from digital_twin_gateway.ros.world import Commands
    from digital_twin_gateway.world.models import MissionRequest
    s, timer = store
    commands = object.__new__(Commands)
    commands.store, commands.settings = s, Settings()
    commands.stations = {'dock_01': {'pose': [2., 4., 0, 0, 0, 0]}}
    commands.navigate = {r.id: object() for r in Settings().fleet}
    commands.routing = None

    def start():
        return asyncio.run(commands.start_mission(MissionRequest(robot_id='amr_01', destination='dock_01', strategy='direct')))
    assert 'telemetry is unknown' in start().reason
    s.update_engine(engine())
    timer.value += 2.5                                           # stale_seconds = 2
    r = start()
    assert not r.accepted and 'telemetry is stale (2.5 s old)' in r.reason
    assert s.mission('amr_01') is None                         # nothing recorded, nothing sent


def test_mission_refused_with_the_stack_state_while_nav2_is_not_active(store):
    """2026-12-07 (acceptance A run right after a runtime restart): amr_03's Nav2 was still being completed by the
    nav_watchdog; the goal went to the inactive bt_navigator and the operator saw only 'Nav2 rejected the goal'. A
    mission is now refused up front, naming the stack state; once the watchdog reports it active, it is accepted."""
    import asyncio
    from types import SimpleNamespace
    from digital_twin_gateway.ros.world import Commands
    from digital_twin_gateway.world.models import MissionRequest
    s, timer = store
    sent = []
    commands = object.__new__(Commands)
    commands.store, commands.settings = s, Settings()
    commands.stations = {'dock_01': {'pose': [2., 4., 0, 0, 0, 0]}}
    ready = SimpleNamespace(server_is_ready=lambda: True)
    commands.navigate = {r.id: ready for r in Settings().fleet}
    commands.through = dict(commands.navigate)
    commands.routing = None
    commands._battery_refusal = lambda request: None
    commands.traffic = SimpleNamespace(request=lambda *a: ('reject', 'reached the traffic decision'))
    commands._amrs = lambda: {}
    commands._mission = lambda mission, **f: mission.model_copy(update=f)

    def start():
        return asyncio.run(commands.start_mission(MissionRequest(robot_id='amr_01', destination='dock_01', strategy='direct')))
    s.update_engine(engine())
    s.update_nav_stack('amr_01', 'starting', 'amcl inactive')
    r = start()
    assert not r.accepted and r.reason == 'navigation stack of amr_01 is starting (amcl inactive): mission refused until Nav2 is active'
    assert s.mission('amr_01') is None
    s.update_nav_stack('amr_01', 'active', '')
    assert start().reason == 'reached the traffic decision'       # past the stack check
    timer.value += 31.                                           # no current report (no watchdog): not refused for it
    s.update_engine(engine())
    s.update_nav_stack('amr_02', 'failed', 'x')
    assert start().reason == 'reached the traffic decision'


def test_link_faults_delay_counts_as_stale_and_keep_order(store):
    """Injected delay is part of the data age; delayed states are delivered in order and never step back."""
    import time as _time
    from digital_twin_gateway.world.link_faults import LinkFaults
    s, timer = store
    faults = LinkFaults(timer)
    delivered = []
    faults.set('world', delay_s=3.0, loss=0.0)
    assert faults.submit('world', lambda received, v: delivered.append((received, v)), 'a') == 'delayed'
    timer.value += 1.0
    faults.submit('world', lambda received, v: delivered.append((received, v)), 'b')
    timer.value += 3.1
    for _ in range(100):
        if len(delivered) == 2:
            break
        faults.lock.acquire(); faults.lock.notify(); faults.lock.release()
        _time.sleep(.01)
    assert [v for _, v in delivered] == ['a', 'b'] and delivered[0][0] < delivered[1][0]
    # the store measures the age from arrival: a state that arrived 4.1 s ago is stale once applied
    state = engine()
    assert s.update_engine(state, received=delivered[0][0]) is True
    assert s.telemetry_freshness()[0] == 'stale'
    assert s.update_engine(state, received=delivered[0][0]-1) is False     # older than what is shown: ignored


def test_link_faults_loss_is_seeded_and_counted():
    from digital_twin_gateway.world.link_faults import LinkFaults
    def run():
        f = LinkFaults(seed=0)
        f.set('perception', loss=0.5, seed=11)
        out = [f.submit('perception', lambda r, v: None, i) for i in range(200)]
        return out, f.state()['channels']['perception']
    a, sa = run()
    b, _ = run()
    assert a == b and 60 < sa['dropped'] < 140 and sa['received'] == 200
    f = LinkFaults()
    with pytest.raises(ValueError):
        f.set('world', delay_s=31)
    with pytest.raises(ValueError):
        f.set('radio')
