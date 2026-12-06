"""People giving room to AMRs (Phase 8.1), engine only.

The robot is driven by scripted commands, which stand in for Nav2 (rotate-to-heading, then drive).
The known standoff: an AMR parked at pick_north_e1 (on COL-07's walking line in the 2.26 m rack aisle
x = 39) cannot turn while COL-07 stands inside its swept disc, and the person used to stand there.
"""
import math
from pathlib import Path
import pytest
from atlas_scene.scene import Scene
from amr_lite_sim import robot_model
from amr_lite_sim.agents import STATE_DWELL, YIELD_RELEASE_DWELL, Worker
from amr_lite_sim.geometry import circle_overlaps_polygon
from amr_lite_sim.world import (ROBOT_IDLE_RELEASE, ROTATION_SAFETY_MARGIN, YIELD_MARGIN, World, footprint,
                                rotation_radius)

SCENE = Path(__file__).resolve().parents[2]/'atlas_scene/config/atlas_campus.scene.json'
PICK_NORTH_E1 = (39.01, 36.01, math.pi/2)        # where Nav2 parks the robot at pick_north_e1


@pytest.fixture(scope='module')
def scene():
    return Scene.load(SCENE)


@pytest.fixture(scope='module')
def model():
    return robot_model.load()


def aisle_world(scene, model, people=('COL-07',), person=(38.25, 36.0)):
    w = World(scene, model, 'operations', robots=['amr_01'])
    w.workers = [k for k in w.workers if k.id in people]
    w.forklifts, w.traffic.forklifts = [], []
    d = w.robots['amr_01'].drive
    d.x, d.y, d.yaw = PICK_NORTH_E1
    if person is not None:
        k = w.workers[0]
        k.x, k.y = person                            # beside the parked robot, inside its swept disc
    return w, d


def step(w, seconds, v=0., wz=0., record=None):
    for _ in range(int(round(seconds/.01))):
        w.command('amr_01', v, wz)
        w.step(.01)
        if record is not None:
            record(w)


def disc_reach(model):
    return rotation_radius(model)+ROTATION_SAFETY_MARGIN+Worker.RADIUS


def test_person_beside_a_turning_robot_steps_out_of_the_swept_disc(scene, model):
    w, d = aisle_world(scene, model)
    k = w.workers[0]
    states, stops, gaps = [], [], []

    def record(w):
        states.append(k.state())
        stops.append(w.robots['amr_01'].reason.startswith('rotation_stop'))
        body = footprint(model, d.x, d.y, d.yaw)
        gaps.append(circle_overlaps_polygon(k.x, k.y, Worker.RADIUS, body))
        assert not w.human_static.circle_collides(k.x, k.y, Worker.RADIUS-.01)      # never inside structure
    step(w, 20., wz=.35, record=record)            # Nav2 rotate-to-heading, kept up for 20 s
    kinds = [e['kind'] for e in w.drain_events()]
    assert 'yield_start' in kinds and 'contact' not in kinds
    assert not any(gaps)                            # the person's disc never touched the robot
    assert math.hypot(k.x-d.x, k.y-d.y) >= disc_reach(model)       # outside the swept disc
    assert not any(stops[-1500:])                   # the robot turns freely for the last 15 s
    assert k.state() == 'waiting' and k.reason == 'yield'
    changes = sum(a != b for a, b in zip(states, states[1:]))
    assert changes <= 4                             # walk to the spot, then wait: no flicker


def test_person_resumes_once_the_robot_no_longer_needs_the_room(scene, model):
    w, d = aisle_world(scene, model)
    k = w.workers[0]
    step(w, 6., wz=.35)
    assert k.yielding is not None
    step(w, 2.)                                     # the robot stops turning but is still near
    assert k.yielding is not None                   # hysteresis: stays aside while the robot may go on
    step(w, ROBOT_IDLE_RELEASE+YIELD_RELEASE_DWELL+1.)
    kinds = [e['kind'] for e in w.drain_events()]
    assert k.yielding is None and 'yield_end' in kinds


def test_person_waits_aside_until_a_departing_robot_has_passed(scene, model):
    """The robot turns south and drives out of the aisle; the person comes back only afterwards."""
    w, d = aisle_world(scene, model)
    k = w.workers[0]
    released_at = None
    for i in range(6000):
        h = math.atan2(math.sin(-math.pi/2-d.yaw), math.cos(-math.pi/2-d.yaw))
        cmd = (0., .35*math.copysign(1, h)) if abs(h) > .1 and d.y > 30. else ((.6, 0.) if d.y > 24. else (0., 0.))
        w.command('amr_01', *cmd)
        w.step(.01)
        if released_at is None and k.yielding is None and i > 100:
            released_at = (d.x, d.y)
    assert d.y <= 24.5                               # the robot left the aisle
    assert released_at is not None and released_at[1] < 34.  # released only after the robot had moved on
    assert not [e for e in w.drain_events() if e['kind'] == 'contact']


def test_no_free_spot_keeps_the_person_still_and_the_rotation_stop(scene, model):
    w, d = aisle_world(scene, model)
    k = w.workers[0]
    for y in (34.5, 37.5):                          # pallets close the aisle around robot and person
        for x in (38.45, 39.55):
            obstacle, reason = w.add_obstacle('pallet', x, y, math.pi/2)
            assert obstacle, reason
    start = (k.x, k.y)
    step(w, 15., wz=.35)
    kinds = [e['kind'] for e in w.drain_events()]
    assert 'yield_no_space' in kinds
    assert math.hypot(k.x-start[0], k.y-start[1]) < .05          # no unsafe movement
    assert k.state() == 'waiting' and k.reason == 'no_space'
    assert w.robots['amr_01'].reason == f'rotation_stop:{k.id}'   # safety stop kept
    assert abs(d.yaw-math.pi/2) < 1e-6
    w.remove_obstacle()                             # room appears: the person yields, the turn proceeds
    step(w, 10., wz=.35)
    assert math.hypot(k.x-d.x, k.y-d.y) >= disc_reach(model) and abs(d.yaw-math.pi/2) > .5


def test_working_person_pauses_the_task_and_continues_it_afterwards(scene, model):
    w, d = aisle_world(scene, model, person=None)
    k = w.workers[0]
    k.x, k.y = 38.25, 36.0
    k.queue, k.act = [], {'type': 'inspect', 't': 1., 'dur': 4.2, 'ready': True, 'done': False}
    k.act_goal, k.act_face = (k.x, k.y), math.pi
    step(w, 6., wz=.35)
    assert k.act is None and k.yielding['act']['type'] == 'inspect'
    for _ in range(int((ROBOT_IDLE_RELEASE+YIELD_RELEASE_DWELL+1.)/.01)):
        w.command('amr_01', 0., 0.)
        w.step(.01)
        if k.yielding is None:
            break
    assert k.yielding is None and k.act is not None and k.act['type'] == 'inspect' and k.act['t'] >= 1.
    assert not k.act['ready']                       # walks back to the task spot first
    step(w, 8.)
    assert k.act is None or k.act['type'] != 'inspect' or k.act['t'] > 1.   # the task went on


def test_several_people_all_leave_the_swept_disc(scene, model):
    w, d = aisle_world(scene, model, people=('COL-07', 'COL-06'), person=None)
    a, b = w.workers
    a.x, a.y = 38.25, 36.3
    b.x, b.y, b.path = 39.8, 35.7, a.path        # a second person on the same aisle line
    b.wp, b.dir = a.wp, a.dir
    step(w, 20., wz=.35)
    for k in (a, b):
        assert math.hypot(k.x-d.x, k.y-d.y) >= disc_reach(model)
    assert not [e for e in w.drain_events() if e['kind'] == 'contact']
    assert not w.robots['amr_01'].reason.startswith('rotation_stop')


def test_path_request_clears_the_lane_ahead_in_a_narrow_aisle(scene, model):
    """Head-on in the aisle: the robot's protective field stops it for the person, who leaves the
    aisle ahead of the robot (the lane up to the aisle end) instead of standing in it; the robot
    then drives through."""
    w, d = aisle_world(scene, model, person=None)
    k = w.workers[0]
    d.yaw = -math.pi/2                              # facing south, the person ahead in the aisle
    k.x, k.y, k.wp, k.dir = 39.0, 33.4, 1, 1        # walking north towards the robot
    step(w, 8., v=.3)
    assert k.yielding is not None and k.yielding['robots'] == {'amr_01': 'path'}
    x0, x1, y0, y1 = next(b for b in w.narrow_boxes if b[0] <= 39 <= b[1] and b[2] <= 36 <= b[3])
    for _ in range(4000):
        if d.y < 28.:
            break
        w.command('amr_01', .3, 0.)
        w.step(.01)
    assert d.y < 28.                                # the robot drove through the aisle
    assert k.y < y0 or not x0 <= k.x <= x1          # the person had left the aisle ahead of it
    assert not [e for e in w.drain_events() if e['kind'] == 'contact']


def test_published_state_is_debounced():
    assert 0 < STATE_DWELL < .5


def test_yield_is_deterministic(scene, model):
    def trace():
        w, d = aisle_world(scene, model)
        k = w.workers[0]
        out = []
        step(w, 12., wz=.35, record=lambda w: out.append((round(k.x, 6), round(k.y, 6), k.state())))
        return out
    assert trace() == trace()


def test_margins_are_consistent(model):
    # The yield spot is outside the rotation stop's reach with YIELD_MARGIN to spare.
    assert YIELD_MARGIN > 0 and disc_reach(model) < rotation_radius(model)+ROTATION_SAFETY_MARGIN+YIELD_MARGIN+Worker.RADIUS


def test_person_returns_the_way_it_came_and_walks_on(scene, model):
    """A spot beyond the aisle end is off the walking line, behind the rack corner: on release the
    person walks back along the yield legs and continues the route instead of standing there."""
    w, d = aisle_world(scene, model, person=None)
    k = w.workers[0]
    d.yaw = -math.pi/2
    k.x, k.y, k.wp, k.dir = 39.0, 33.4, 1, 1
    step(w, 8., v=.3)
    assert k.yielding is not None
    for _ in range(4000):                           # the robot drives out of the aisle and away
        if d.y < 20.:
            break
        w.command('amr_01', .3, 0.)
        w.step(.01)
    released = None
    for i in range(int(40/.01)):
        w.command('amr_01', 0., 0.)
        w.step(.01)
        if released is None and k.yielding is None:
            released = i
    kinds = [e['kind'] for e in w.drain_events()]
    assert released is not None and 'yield_end' in kinds
    assert kinds.count('turned_back') <= 1          # not stuck behind a rack corner
    assert abs(k.x-39.) < .6                        # back on its walking line in the aisle


def test_person_never_walks_into_an_approaching_amr(scene, model):
    """The ATLAS 'ignore vehicles for 3 s after 6 s of waiting' escape no longer applies to AMRs: a
    person an AMR slowly drives towards keeps waiting while it moves (dock_07 close call: the original
    engine let the person walk to 0.09 m of the moving robot here)."""
    w = World(scene, model, 'operations', robots=['amr_01'])
    k = next(x for x in w.workers if x.id == 'COL-12')            # dock signaller, walks y = -48
    w.workers = [k]
    w.forklifts, w.traffic.forklifts = [], []
    d = w.robots['amr_01'].drive
    k.x, k.y, k.act, k.queue, k.wp, k.dir = 30.0, -48.0, None, [], 1, 1   # walking east along the dock line
    d.x, d.y, d.yaw = 37.5, -47.8, math.pi                        # AMR driving west along the same line
    moving_gaps = []
    for _ in range(4000):
        w.command('amr_01', .3 if d.x > 22. else 0., 0.)
        w.step(.01)
        if abs(d.v) > .05:
            body = footprint(model, d.x, d.y, d.yaw)
            moving_gaps.append(0. if circle_overlaps_polygon(k.x, k.y, Worker.RADIUS, body) else
                               min(math.dist((k.x, k.y), p) for p in body)-Worker.RADIUS)
    kinds = [e['kind'] for e in w.drain_events()]
    assert 'contact' not in kinds and 'yield_start' in kinds
    assert min(moving_gaps) > .25                  # never close to a moving robot
    assert d.x < 30.                               # the robot got past the person's spot


def test_fleet_room_request_moves_a_person_from_a_robot_nav2_will_not_move(scene, model):
    """The pick_north_e1 south mouth case: a person stands 5 cm from a robot that Nav2 does not move
    (no command: the safety scanner never asks). The coordinator's request makes the person leave the
    robot's disc and path lane; unknown ids are refused; the request expires by itself."""
    w, d = aisle_world(scene, model, person=(38.27, 36.0))
    k = w.workers[0]
    k.vmax = max(k.vmax, 1.)
    assert w.request_room('amr_09', k.id).startswith('unknown robot')
    assert w.request_room('amr_01', 'COL-99').startswith('no floor person')
    step(w, 3.)                                     # no command, no request: the person stays put
    assert k.yielding is None
    assert w.request_room('amr_01', k.id) == ''
    step(w, 6.)
    kinds = [e['kind'] for e in w.drain_events()]
    assert 'yield_start' in kinds and k.yielding is not None
    assert math.hypot(k.x-d.x, k.y-d.y) >= disc_reach(model)
    step(w, 4.)                                     # request expired (3 s), grace (10 s) still keeps the room
    assert k.yielding is not None
