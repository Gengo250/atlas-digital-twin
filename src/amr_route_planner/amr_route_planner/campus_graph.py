"""ATLAS campus operational graph for the mission pipeline (Phase 8.2).

The circulation graph is generated from the compiled campus scene (the same scene the engine, the
Gateway and the browser load) by the generator first written for the Nav2 Route Server evaluation
(``amr_lite_sim/scripts/build_campus_graph.py``, Phase 6), moved here unchanged so both use one
implementation: nodes at corridor crossings/T-junctions, corridor ends and stations (plus an access
node on the nearest corridor centreline), edges between consecutive nodes along each centreline and
station accesses, every edge validated by sweeping the padded footprint plus clearance against the
scene geometry (rejected edges are recorded).

This module turns that graph into the artifact format of ``route_planner`` (``Graph``, ``search``,
``objectives``, ``exclusions``), validates every node and edge against the navigation map through the
verified world→map registration (``map_validation.classify``, the Phase 5 check), and records its
sources (scene hash, Nav2 footprint, map content version, registration id) so a stale artifact is
rejected at load time. Generation is deterministic: the same inputs give a byte-identical file.

Usage: python3 -m amr_route_planner.campus_graph [--check] [--output PATH]
"""
import argparse
import json
import math
from pathlib import Path
import yaml
from . import map_validation as mv
from .coordinate_registration import SE2
from .graph_model import Edge, Graph, Node, canonical_hash, components, validate_structure

ARTIFACT_SCHEMA = 'campus-graph.v1'
FOOTPRINT = (0.975+0.08, 0.70+0.08, 0.0125)   # scene sweep: collision box + Nav2 footprint padding (both sides)
CLEARANCE = 0.30                               # m beyond the padded footprint (route_planner.yaml required_clearance_m)
# Capacity-1 corridors (rack aisles, charger aisle, wall aisles, production access) are exclusive fleet
# resources: a robot entering one may have to wait for its reservation, and people work in them. Their
# edges cost 1.5 × length so a route uses one only when the detour through the shared cross aisles is
# longer than half its length (Phase 6 graph, PHASE_6_LITE_RUNTIME.md "Graph and Nav2 Route Server").
NARROW_PENALTY = 1.5
JUNCTION_REACH = 6.0   # a centreline may be extended this far to meet a perpendicular one (T-junction)
ACCESS_WIDTH = FOOTPRINT[1]+2*CLEARANCE        # lane width of a station access edge
# Nav2's global planner does not plan the robot centre through unknown cells (nav2_params.yaml
# GridBased.allow_unknown: false) and does not inflate them; the campus SLAM map leaves isolated unknown
# cells inside surveyed aisles (sparse long-range returns). An element is therefore usable when no cell
# under the padded footprint or its clearance band is occupied and the robot-centre corridor
# (± CENTRE_TOLERANCE, every 0.05 m) has a known free cell in every cross-section.
CENTRE_TOLERANCE = 0.20
NODE_TYPES = {'intersection': 'INTERSECTION', 'corridor_end': 'CORRIDOR_POINT', 'access': 'CORRIDOR_POINT',
              'station': 'STATION'}


# ---------------------------------------------------------------------------------- scene graph
def centreline(c):
    (cx, cy), (sx, sy) = c['centre'], c['size']
    return ((cx-sx/2, cy), (cx+sx/2, cy)) if sx >= sy else ((cx, cy-sy/2), (cx, cy+sy/2))


def along(c, p, reach=0.):
    """p lies on c's centreline span (extended by ``reach`` at both ends)."""
    (cx, cy), (sx, sy) = c['centre'], c['size']
    return abs(p[0]-cx) <= sx/2+reach if sx >= sy else abs(p[1]-cy) <= sy/2+reach


def swept_free(index, a, b, step=.2):
    from amr_lite_sim.geometry import oriented_box
    length = math.dist(a, b)
    yaw = math.atan2(b[1]-a[1], b[0]-a[0])
    n = max(1, int(length/step))
    for i in range(n+1):
        x, y = a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n
        if index.collides(oriented_box(x, y, yaw, FOOTPRINT[0]+2*CLEARANCE, FOOTPRINT[1]+2*CLEARANCE, FOOTPRINT[2])):
            return False
    return True


def build(scene):
    """(nodes, edges, rejected, stations) of the campus circulation graph (scene world frame)."""
    from amr_lite_sim.geometry import StaticIndex
    corridors = scene.section('navigation')['corridors']
    index = StaticIndex(scene.band_polygons(0.035, 0.505))
    nodes, on_corridor = {}, {c['id']: [] for c in corridors}

    def node(p, kind, name=None):
        key = (round(p[0], 2), round(p[1], 2))
        for nid, n in nodes.items():
            if math.dist(n['xy'], key) < .3:
                return nid
        nid = name or f'n{len(nodes):03d}'
        nodes[nid] = {'xy': key, 'kind': kind}
        return nid
    lines = {c['id']: centreline(c) for c in corridors}
    for i, a in enumerate(corridors):
        (a0, a1) = lines[a['id']]
        for b in corridors[i+1:]:
            (b0, b1) = lines[b['id']]
            horizontal_a, horizontal_b = a0[1] == a1[1], b0[1] == b1[1]
            if horizontal_a == horizontal_b:
                continue
            p = (b0[0], a0[1]) if horizontal_a else (a0[0], b0[1])
            # Crossing or T-junction: the point is on one span and within reach of the other.
            if (along(a, p) and along(b, p, JUNCTION_REACH)) or (along(b, p) and along(a, p, JUNCTION_REACH)):
                nid = node(p, 'intersection')
                on_corridor[a['id']].append(nid)
                on_corridor[b['id']].append(nid)
    for c in corridors:   # dead ends keep their end points
        for end in lines[c['id']]:
            if not any(math.dist(nodes[n]['xy'], end) < 1. for n in on_corridor[c['id']]):
                on_corridor[c['id']].append(node(end, 'corridor_end'))
    stations = {}
    for s in scene.section('stations'):
        x, y = s['pose'][0], s['pose'][1]
        best = None
        for c in corridors:
            (p0, p1) = lines[c['id']]
            px, py = (min(max(x, p0[0]), p1[0]), p0[1]) if p0[1] == p1[1] else (p0[0], min(max(y, p0[1]), p1[1]))
            d = math.hypot(px-x, py-y)
            if best is None or d < best[0]:
                best = (d, c['id'], (px, py))
        sid = node((x, y), 'station', s['id'])
        stations[s['id']] = sid
        if best[0] > .3:
            access = node(best[2], 'access')
            on_corridor[best[1]].append(access)
            stations[s['id']+'__access'] = access
        else:
            on_corridor[best[1]].append(sid)
    edges, rejected = [], []
    capacity = {c['id']: c['capacity'] for c in corridors}

    def add(a, b, corridor):
        pa, pb = nodes[a]['xy'], nodes[b]['xy']
        if a == b:
            return
        if not swept_free(index, pa, pb):
            rejected.append({'source': a, 'target': b, 'corridor': corridor})
            return
        length = math.dist(pa, pb)
        cost = length*(NARROW_PENALTY if capacity.get(corridor, 2) == 1 else 1.)
        for s, t in ((a, b), (b, a)):
            edges.append({'id': len(edges), 'source': s, 'target': t, 'corridor': corridor, 'length': length, 'cost': cost})
    for cid, members in on_corridor.items():
        (p0, p1) = lines[cid]
        axis = 0 if p0[1] == p1[1] else 1
        # Ends that are not junctions stay as corridor_end nodes; junction nodes may lie on the
        # extension of the centreline, which the swept-footprint check then validates.
        ordered = sorted(set(members), key=lambda n: nodes[n]['xy'][axis])
        for a, b in zip(ordered, ordered[1:]):
            add(a, b, cid)
    for s in scene.section('stations'):
        if s['id']+'__access' in stations:
            add(stations[s['id']+'__access'], stations[s['id']], 'station_access')
    return nodes, edges, rejected, stations


# ---------------------------------------------------------------------------------- artifact
def centre_passable(occupancy, a, b=None):
    """Every cross-section of the robot-centre corridor from a to b (map frame) has a free cell."""
    b = b or a
    length = math.dist(a, b)
    ux, uy = ((b[0]-a[0])/length, (b[1]-a[1])/length) if length > 1e-9 else (1., 0.)
    res, (ox, oy, _) = occupancy.resolution, occupancy.origin
    h, w = occupancy.shape
    k = int(CENTRE_TOLERANCE/res)
    for i in range(int(length/.05)+1):
        cx, cy = a[0]+ux*i*.05, a[1]+uy*i*.05
        ok = False
        for j in range(-k, k+1):
            px, py = cx-uy*j*res, cy+ux*j*res
            ci, cj = math.floor((px-ox)/res), math.floor((py-oy)/res)
            if 0 <= ci < w and 0 <= cj < h and occupancy.grid[cj, ci] == mv.FREE:
                ok = True
                break
        if not ok:
            return False
    return True


def classify(occupancy, core, full, centre):
    """Phase 5 map classification; unknown cells are accepted only off the robot-centre corridor."""
    status, reason, detail = mv.classify(occupancy, core, full)
    if status != 'unmapped' or detail['with_clearance']['outside']:
        return status, reason
    f = detail['with_clearance']
    if centre_passable(occupancy, *centre):
        return 'validated', f'no occupied cell; {f["unknown"]} unknown cells off the robot-centre corridor'
    return status, 'unknown map cells on the robot-centre corridor (Nav2 allow_unknown: false)'



def nav2_footprint(nav2_params_path):
    return mv.Footprint.from_nav2(yaml.safe_load(Path(nav2_params_path).read_text()))


def artifact(scene, registration_record, map_yaml, nav2_params):
    """Route-planner artifact of the campus graph, validated against the navigation map."""
    if not registration_record.get('verified'):
        raise ValueError('campus registration is not verified')
    t = registration_record['transform']
    transform = SE2(float(t['x']), float(t['y']), float(t['yaw']))
    occupancy = mv.OccupancyMap.from_yaml(map_yaml)
    footprint = nav2_footprint(nav2_params)
    raw_nodes, raw_edges, rejected, stations = build(scene)
    corridors = {c['id']: c for c in scene.section('navigation')['corridors']}
    station_specs = {s['id']: s for s in scene.section('stations')}
    member = {}
    for e in raw_edges:
        if e['corridor'] != 'station_access':
            member.setdefault(e['source'], set()).add(e['corridor'])
    nodes = []
    for nid in sorted(raw_nodes):
        n = raw_nodes[nid]
        world = tuple(float(v) for v in n['xy'])
        mx, my = transform.apply(*world)
        status, reason = classify(occupancy, *mv.node_shapes((mx, my), footprint, CLEARANCE), ((mx, my),))
        spec = station_specs.get(nid)
        nodes.append({'id': nid, 'type': NODE_TYPES[n['kind']], 'position': [round(world[0], 6), round(world[1], 6)],
                      'frame_id': 'world', 'yaw': round(float(spec['pose'][5]), 9) if spec else None,
                      'entity': nid if spec else None, 'corridors': sorted(member.get(nid, ())),
                      'status': status, 'reason': reason})
    edges = []
    for e in sorted(raw_edges, key=lambda e: (e['source'], e['target'])):
        a, b = raw_nodes[e['source']]['xy'], raw_nodes[e['target']]['xy']
        ma, mb = transform.apply(*a), transform.apply(*b)
        status, reason = classify(occupancy, *mv.edge_shapes(ma, mb, footprint, CLEARANCE), (ma, mb))
        access = e['corridor'] == 'station_access'
        corridor = None if access else e['corridor']
        width = ACCESS_WIDTH if access else float(min(corridors[e['corridor']]['size']))
        edges.append({'id': f"{e['source']}->{e['target']}", 'source': e['source'], 'target': e['target'],
                      'connection': '--'.join(sorted((e['source'], e['target']))),
                      'kind': 'station_access' if access else 'corridor', 'corridor_id': corridor,
                      'distance': round(e['length'], 6), 'base_cost': round(e['cost'], 6), 'width': round(width, 6),
                      'direction': 'bidirectional', 'zones': [], 'status': status, 'reason': reason})
    station_list = []
    for sid in sorted(station_specs):
        node = next(n for n in nodes if n['id'] == sid)
        station_list.append({'id': sid, 'dock_node': sid, 'yaw': node['yaw'], 'status': node['status'], 'reason': node['reason']})
    narrow = {cid: {'capacity': int(c.get('capacity', 1)),
                    'bounds': [c['centre'][0]-c['size'][0]/2, c['centre'][0]+c['size'][0]/2,
                               c['centre'][1]-c['size'][1]/2, c['centre'][1]+c['size'][1]/2]}
              for cid, c in sorted(corridors.items())}
    body = {
        'schema_version': ARTIFACT_SCHEMA, 'frame_id': 'world', 'nodes': nodes, 'edges': edges, 'stations': station_list,
        'zones': [], 'corridors': narrow, 'rejected_connections': rejected,
        'map': {'version': occupancy.version(), 'yaml': Path(map_yaml).name},
        'registration': {'id': registration_record['id'], 'transform': {k: float(t[k]) for k in ('x', 'y', 'yaw')}},
        'sources': {'scene_sha256': scene.scene_sha256, 'map_version': occupancy.version(),
                    'registration_id': registration_record['id'],
                    'footprint': {'front': footprint.front, 'back': footprint.back, 'half_width': footprint.half_width},
                    'clearance_m': CLEARANCE, 'narrow_penalty': NARROW_PENALTY, 'centre_tolerance_m': CENTRE_TOLERANCE},
    }
    body['validation'] = summary(body)
    return {'graph_version': canonical_hash(body)[:16], **body}


def summary(body):
    graph = Graph.from_dict(body)
    errors, warnings = validate_structure(graph)
    usable = [Edge(**{k: v for k, v in e.items() if k not in ('status', 'reason')} | {'zones': ()})
              for e in body['edges'] if e['status'] == 'validated']
    counts = {}
    for kind in ('nodes', 'edges'):
        for item in body[kind]:
            counts.setdefault(kind, {}).setdefault(item['status'], 0)
            counts[kind][item['status']] += 1
    return {'errors': errors, 'warnings': warnings, 'status_counts': counts,
            'validated_components': len(components(graph, usable)),
            'stations_validated': sum(s['status'] == 'validated' for s in body['stations']), 'stations': len(body['stations'])}


class StaleGraphError(ValueError):
    """The campus graph artifact does not match the running scene, map or registration."""


def load(path, scene_sha256=None, registration_id=None, map_version=None):
    """Load and verify the artifact: schema, content hash, and (when given) its sources."""
    data = json.loads(Path(path).read_text())
    if data.get('schema_version') != ARTIFACT_SCHEMA:
        raise StaleGraphError('unsupported campus graph schema')
    if canonical_hash({k: v for k, v in data.items() if k != 'graph_version'})[:16] != data['graph_version']:
        raise StaleGraphError('campus graph content hash mismatch (edited or corrupted)')
    src = data['sources']
    for name, expected in (('scene_sha256', scene_sha256), ('registration_id', registration_id), ('map_version', map_version)):
        if expected is not None and src[name] != expected:
            raise StaleGraphError(f'campus graph is stale: {name} changed; rebuild with python3 -m amr_route_planner.campus_graph')
    if data['validation']['errors']:
        raise StaleGraphError('campus graph has structural errors: '+'; '.join(data['validation']['errors'][:3]))
    return data


def default_paths():
    from ament_index_python.packages import get_package_share_directory
    nav = Path(get_package_share_directory('amr_navigation'))
    here = Path(__file__).resolve().parent.parent
    return {'map': nav/'maps/campus.yaml', 'registration': nav/'maps/campus_registration.json',
            'nav2_params': nav/'config/nav2_params.yaml', 'output': here/'config/campus_graph.json'}


def main(argv=None):
    from atlas_scene.scene import Scene
    paths = default_paths()
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--output', type=Path, default=paths['output'])
    p.add_argument('--check', action='store_true', help='fail when the committed artifact differs from a rebuild')
    a = p.parse_args(argv)
    built = artifact(Scene.load(), json.loads(paths['registration'].read_text()), paths['map'], paths['nav2_params'])
    text = json.dumps(built, indent=1, sort_keys=True)+'\n'
    if a.check:
        current = a.output.read_text() if a.output.is_file() else ''
        if current != text:
            raise SystemExit(f'{a.output} is stale: rebuild with python3 -m amr_route_planner.campus_graph')
        print(f'{a.output}: up to date ({built["graph_version"]})')
        return
    a.output.write_text(text)
    print(json.dumps({'graph_version': built['graph_version'], **built['validation'], 'rejected': len(built['rejected_connections'])}))


if __name__ == '__main__':
    main()
