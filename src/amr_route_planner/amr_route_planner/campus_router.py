"""Operational routes on the campus graph for the mission pipeline (Phase 8.2).

Thin adapter around the Phase 5 planner: ``route_planner.plan`` (start attachment, A*/Dijkstra over
(node, incoming edge) states with turn costs, exclusions, Nav2 objectives) runs unchanged on the
campus artifact (``campus_graph``). Added here only what the campus needs:

* the robot's current world pose becomes the plan origin (map pose through the verified registration);
* robots parked off the corridor centrelines (spawns, open floor) attach with the planner's own
  straight connector to the nearest validated node, up to ``max_connector_m`` and only when
  ``connector_ok`` (the Gateway's swept-footprint check against the scene geometry) accepts it;
* connections closed by known obstacles (``blocked_connections``) are passed as restrictions, so a
  closure removes the corridor instead of adding a large cost;
* a compact route description for the Gateway (world-frame polyline, Nav2 objectives in the map frame,
  the corridors in travel order, planning statistics).
"""
from dataclasses import dataclass
import math
from pathlib import Path
import yaml
from .coordinate_registration import SE2
from .cost_model import Restrictions
from .route_planner import ALGORITHMS, RoutingError, plan

DEFAULTS = Path(__file__).resolve().parent.parent/'config/campus_routing.yaml'


@dataclass(frozen=True)
class Route:
    id: str
    algorithm: str
    graph_version: str
    destination: str
    nodes: tuple
    edges: tuple
    connections: tuple
    corridors: tuple            # corridor ids in travel order (consecutive duplicates removed)
    path: tuple                 # world-frame polyline through the selected nodes, from the attachment
    waypoints: tuple            # Nav2 objectives: dicts node, reason, world (x, y, yaw), map (x, y, yaw)
    distance_m: float
    cost: float
    planning_s: float
    expanded_states: int
    start_connector: dict

    def signature(self):
        """Identity of the operational route (same nodes in the same order): no resend for a same route."""
        return tuple(n for n in self.nodes if n != 'robot_start')


def load_settings(path=None):
    """Planner settings: route_planner.yaml (costs, objectives) with the campus overrides."""
    base = yaml.safe_load((Path(__file__).resolve().parent.parent/'config/route_planner.yaml').read_text())
    campus = yaml.safe_load(Path(path or DEFAULTS).read_text())
    for section, values in campus.get('overrides', {}).items():
        base.setdefault(section, {}).update(values)
    base['campus'] = campus['campus']
    return base


class CampusRouter:
    def __init__(self, artifact, registration_transform, settings=None):
        """``registration_transform``: (x, y, yaw) of map = R(yaw)·world + (x, y)."""
        self.artifact = artifact
        self.transform = SE2(*registration_transform)
        self.settings = settings or load_settings()
        self.algorithm = self.settings['campus']['algorithm']
        if self.algorithm not in ALGORITHMS:
            raise ValueError(f'unknown algorithm {self.algorithm}')
        self.capacity = {c: v['capacity'] for c, v in artifact['corridors'].items()}
        self.stations = {s['id'] for s in artifact['stations']}

    @property
    def graph_version(self):
        return self.artifact['graph_version']

    def plan(self, pose_world, destination, blocked_connections=(), connector_ok=None, algorithm=None, route_id=None):
        """Route from the robot's world pose (x, y, yaw) to a station. Raises RoutingError
        (codes: unknown_location, location_unavailable, robot_off_graph, trivial_route, no_route)."""
        algorithm = algorithm or self.algorithm
        start_map = self.transform.apply_pose(*pose_world)
        # route_planner asks the connector check with the candidate node's world position.
        ok = None if connector_ok is None else (lambda world: connector_ok(pose_world, world))
        restrictions = Restrictions(blocked_connections=frozenset(blocked_connections))
        projection = None
        try:
            report, graph = plan(self.artifact, self.transform, self.settings, 'current', destination, algorithm,
                                 restrictions, start_pose_map=start_map, route_id=route_id, connector_ok=ok)
        except RoutingError as error:
            if error.code != 'robot_off_graph':
                raise
            # Off every lane and no node within reach: attach at the nearest point of a usable lane
            # that a straight, swept-footprint-checked connector reaches (Nav2 plans that leg itself).
            projection = self._projection(pose_world, blocked_connections, connector_ok)
            if projection is None:
                raise
            at = self.transform.apply_pose(projection[0], projection[1], pose_world[2])
            report, graph = plan(self.artifact, self.transform, self.settings, 'current', destination, algorithm,
                                 restrictions, start_pose_map=at, route_id=route_id, connector_ok=ok)
        if not report['found']:
            raise RoutingError('no_route', f'no route to {destination}'+(
                f' with {len(blocked_connections)} closed connection(s)' if blocked_connections else ''))
        corridors = []
        for e in report['selected_edges']:
            c = graph.edges[e].corridor_id
            if c and (not corridors or corridors[-1] != c):
                corridors.append(c)
        start = graph.nodes[report['selected_nodes'][0]].position
        path = [tuple(start)]+[tuple(p) for p in report['path_world'][1:]]
        connector = report['start_connector'] or {}
        if projection is not None:
            path.insert(0, tuple(pose_world[:2]))
            connector = {'kind': 'projection', 'point': list(projection), 'offset_m': round(math.dist(pose_world[:2], projection), 3),
                         'then': connector}
        return Route(id=report['route_id'], algorithm=algorithm, graph_version=report['graph_version'], destination=destination,
                     nodes=tuple(report['selected_nodes']), edges=tuple(report['selected_edges']),
                     connections=tuple(report['connections']), corridors=tuple(corridors), path=tuple(path),
                     waypoints=tuple(report['waypoints']), distance_m=report['distance_m'], cost=report['cost'],
                     planning_s=report['planning_time_s'], expanded_states=report['expanded_states'],
                     start_connector=connector)

    def _projection(self, pose_world, blocked, connector_ok):
        x, y = pose_world[:2]
        reach = self.settings['executor']['max_connector_m']
        best = []
        for conn, (a, b, _, _) in self.lanes().items():
            if conn in blocked:
                continue
            length = math.dist(a, b)
            t = max(0., min(1., ((x-a[0])*(b[0]-a[0])+(y-a[1])*(b[1]-a[1]))/length**2))
            p = (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
            d = math.dist((x, y), p)
            if d <= reach:
                best.append((round(d, 6), conn, p))
        for _, _, p in sorted(best):
            if connector_ok is None or connector_ok(pose_world, p):
                return p
        return None

    def narrow_corridors(self, route):
        return [c for c in route.corridors if self.capacity.get(c, 2) == 1]

    def lanes(self):
        """World-frame lane rectangles of every usable connection: connection → (a, b, width)."""
        nodes = {n['id']: n['position'] for n in self.artifact['nodes']}
        out = {}
        for e in self.artifact['edges']:
            if e['status'] == 'validated' and e['connection'] not in out:
                out[e['connection']] = (tuple(nodes[e['source']]), tuple(nodes[e['target']]), e['width'], e['corridor_id'])
        return out


def blocked_connections(lanes, obstacles, needed_width, step=.25):
    """Connections whose lane has a cross-section where no gap ``needed_width`` wide is left by the
    given obstacle polygons (world frame, lists of (x, y)). Only obstacles can close a lane here;
    people, forklifts and robots are temporary and are handled by waiting, not by closing corridors."""
    closed = {}
    for conn, (a, b, width, corridor) in lanes.items():
        length = math.dist(a, b)
        if length < 1e-6:
            continue
        ux, uy = (b[0]-a[0])/length, (b[1]-a[1])/length
        near = []
        for oid, poly in obstacles:
            # Obstacle extent in lane coordinates (along, across).
            al = [(x-a[0])*ux+(y-a[1])*uy for x, y in poly]
            ac = [-(x-a[0])*uy+(y-a[1])*ux for x, y in poly]
            if max(al) < 0 or min(al) > length or min(ac) > width/2 or max(ac) < -width/2:
                continue
            near.append((oid, min(al), max(al), min(ac), max(ac)))
        if not near:
            continue
        s = 0.
        while s <= length+1e-9:
            intervals = sorted((lo_c, hi_c) for _, lo_a, hi_a, lo_c, hi_c in near if lo_a <= s <= hi_a)
            if intervals:
                edge, best = -width/2, 0.
                for lo_c, hi_c in intervals:
                    best = max(best, lo_c-edge)
                    edge = max(edge, hi_c)
                best = max(best, width/2-edge)
                if best < needed_width:
                    closed[conn] = sorted(oid for oid, lo_a, hi_a, *_ in near if lo_a <= s <= hi_a)
                    break
            s += step
    return closed
