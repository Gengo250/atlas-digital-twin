"""Campus operational graph and router (Phase 8.2): artifact integrity, map validation, routing,
obstacle closures, attachment of robots parked off the lanes."""
import copy
import json
import math
from pathlib import Path
import pytest
from atlas_scene.scene import Scene
from amr_lite_sim.geometry import StaticIndex, oriented_box
from amr_route_planner import campus_graph as cg
from amr_route_planner.campus_router import CampusRouter, blocked_connections
from amr_route_planner.route_planner import RoutingError

ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT/'config/campus_graph.json'
SCENE = ROOT.parent/'atlas_scene/config/atlas_campus.scene.json'


@pytest.fixture(scope='module')
def scene():
    return Scene.load(SCENE)


@pytest.fixture(scope='module')
def artifact(scene):
    return cg.load(ARTIFACT, scene_sha256=scene.scene_sha256)


@pytest.fixture(scope='module')
def router(artifact):
    t = artifact['registration']['transform']
    return CampusRouter(artifact, (t['x'], t['y'], t['yaw']))


@pytest.fixture(scope='module')
def connector_ok(scene):
    static = StaticIndex(scene.band_polygons(0.035, 0.505))

    def ok(pose, world):
        (x0, y0), (x1, y1) = pose[:2], world
        n = max(1, int(math.dist((x0, y0), (x1, y1))/.1))
        yaw = math.atan2(y1-y0, x1-x0)
        return not any(static.collides(oriented_box(x0+(x1-x0)*i/n, y0+(y1-y0)*i/n, yaw, 1.055, .78, .0125), .05)
                       for i in range(n+1))
    return ok


def stations(scene):
    return {s['id']: (s['pose'][0], s['pose'][1], s['pose'][5]) for s in scene.section('stations')}


def test_committed_artifact_is_current_and_deterministic(scene):
    paths = cg.default_paths()
    built = cg.artifact(scene, json.loads(paths['registration'].read_text()), paths['map'], paths['nav2_params'])
    assert json.dumps(built, indent=1, sort_keys=True)+'\n' == ARTIFACT.read_text()


def test_tampered_or_stale_artifact_is_rejected(tmp_path, artifact):
    bad = copy.deepcopy(artifact)
    bad['edges'][0]['base_cost'] = 0.
    (tmp_path/'g.json').write_text(json.dumps(bad))
    with pytest.raises(cg.StaleGraphError, match='hash'):
        cg.load(tmp_path/'g.json')
    with pytest.raises(cg.StaleGraphError, match='scene_sha256'):
        cg.load(ARTIFACT, scene_sha256='0'*64)
    with pytest.raises(cg.StaleGraphError, match='registration_id'):
        cg.load(ARTIFACT, registration_id='other')


def test_structure_and_map_validation(artifact):
    v = artifact['validation']
    assert v['errors'] == [] and v['stations_validated'] == v['stations'] == 16
    for e in artifact['edges']:
        assert e['base_cost'] >= e['distance']-1e-9                      # admissible A* lower bound
        if e['status'] != 'validated':
            assert 'unknown' in e['reason'] or 'occupied' in e['reason']
    # Only unsurveyed or occupied spots are excluded, each with its reason.
    excluded = {n['id'] for n in artifact['nodes'] if n['status'] != 'validated'}
    assert excluded == {'n063', 'n069', 'n131', 'n135'}


def test_every_station_pair_routes_and_algorithms_agree(scene, router, connector_ok):
    st = stations(scene)
    for a, b in [('charger_01', 'dock_07'), ('pick_north_e1', 'dock_07'), ('receiving_01', 'pick_south_e1'),
                 ('production_w', 'charger_04'), ('dock_01', 'pick_north_w1')]:
        ra = router.plan(st[a], b, connector_ok=connector_ok, algorithm='astar')
        rd = router.plan(st[a], b, connector_ok=connector_ok, algorithm='dijkstra')
        assert ra.cost == pytest.approx(rd.cost) and ra.expanded_states <= rd.expanded_states
        last = ra.waypoints[-1]
        assert last['node'] == b and last['reason'] == 'destination'
        assert last['world'][2] == pytest.approx(st[b][2], abs=1e-6)     # dock yaw of the station
        wx, wy = last['world'][:2]
        mx, my = router.transform.apply(wx, wy)
        assert last['map'][:2] == pytest.approx([mx, my], abs=1e-3)


def test_robot_on_the_spawn_row_attaches_by_a_checked_projection(router, connector_ok):
    route = router.plan((2., 0., math.pi/2), 'pick_north_e1', connector_ok=connector_ok)
    assert route.start_connector['kind'] == 'projection' and route.start_connector['offset_m'] <= 12.
    assert route.path[0] == (2., 0.)
    assert 'aisle_n_e39' in route.corridors and router.narrow_corridors(route)[-1] == 'aisle_n_e39'


def test_unknown_destination_is_rejected(router):
    with pytest.raises(RoutingError) as error:
        router.plan((2., 0., 0.), 'nowhere')
    assert error.value.code == 'unknown_location'


def pallet(x, y, yaw=0., length=1.22, width=1.02):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+c*u-s*v, y+s*u+c*v) for u, v in ((-length/2, -width/2), (length/2, -width/2), (length/2, width/2), (-length/2, width/2))]


def test_pallet_closes_a_rack_aisle_but_not_a_cross_aisle(router):
    lanes = router.lanes()
    closed = blocked_connections(lanes, [('obstacle_0001', pallet(39., 31.))], 1.08)
    assert closed and all(lanes[c][3] == 'aisle_n_e39' for c in closed)
    assert blocked_connections(lanes, [('obstacle_0002', pallet(20., 22.5))], 1.08) == {}


def test_closed_aisle_is_avoided_and_a_fully_closed_destination_has_no_route(scene, router, connector_ok):
    st = stations(scene)
    start = st['charger_01']
    open_route = router.plan(start, 'pick_south_e1', connector_ok=connector_ok)
    lanes = router.lanes()
    closed = blocked_connections(lanes, [('o', pallet(27., 10.))], 1.08)           # aisle x = 27, north part
    assert closed
    rerouted = router.plan(start, 'pick_south_e1', blocked_connections=closed, connector_ok=connector_ok)
    assert not set(rerouted.connections) & set(closed)
    assert rerouted.signature() != open_route.signature() or not set(open_route.connections) & set(closed)
    both = blocked_connections(lanes, [('o1', pallet(27., 10.)), ('o2', pallet(27., -10.))], 1.08)
    with pytest.raises(RoutingError) as error:
        router.plan(start, 'pick_south_e1', blocked_connections=both, connector_ok=connector_ok)
    assert error.value.code == 'no_route'
