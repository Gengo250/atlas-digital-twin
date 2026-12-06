"""Graph-based operational routes for missions (Phase 8.2): the Gateway side.

Loads the campus graph artifact (``amr_route_planner.campus_graph``) and verifies it against the
running scene, the verified world→map registration and the navigation map; plans with the existing
planner (``amr_route_planner.campus_router`` → ``route_planner.plan``); closes lanes that known
obstacles leave too narrow; and turns a route into the mission's ``route`` field. No ROS here: the
mission commands (ros/world.py) send the route's objectives to Nav2 ``NavigateThroughPoses``.
"""
import math
from pathlib import Path
from .models import MissionRoute

MAX_PATH_POINTS = 256


class RoutingUnavailable(RuntimeError):
    """Graph routing cannot be used (artifact missing, stale or inconsistent)."""


class MissionRouting:
    def __init__(self, scene_path, registration, map_yaml=None, artifact_path=None):
        """``registration``: the Gateway's verified world→map Registration (id, x, y, yaw)."""
        try:
            from amr_route_planner import campus_graph as cg
            from amr_route_planner import map_validation as mv
            from amr_route_planner.campus_router import CampusRouter, blocked_connections, load_settings
            from amr_lite_sim.geometry import StaticIndex, oriented_box
            from atlas_scene.scene import Scene
        except ImportError as error:
            raise RoutingUnavailable(f'route planner packages unavailable: {error}') from error
        if registration is None:
            raise RoutingUnavailable('world/map registration unavailable')
        paths = cg.default_paths()
        try:
            scene = Scene.load(scene_path)
        except (OSError, ValueError, KeyError) as error:
            raise RoutingUnavailable(f'campus scene unusable for routing: {error!r}') from error
        map_yaml = Path(map_yaml or paths['map'])
        try:
            self.artifact = cg.load(artifact_path or paths['output'], scene_sha256=scene.scene_sha256,
                                    registration_id=registration.id,
                                    map_version=mv.OccupancyMap.from_yaml(map_yaml).version())
        except (OSError, ValueError) as error:
            raise RoutingUnavailable(str(error)) from error
        t = self.artifact['registration']['transform']
        if max(abs(t['x']-registration.x), abs(t['y']-registration.y), abs(t['yaw']-registration.yaw)) > 1e-9:
            raise RoutingUnavailable('campus graph registration transform differs from the Gateway registration')
        self.settings = load_settings()
        self.router = CampusRouter(self.artifact, (t['x'], t['y'], t['yaw']), self.settings)
        self._blocked_connections = blocked_connections
        self.lanes = self.router.lanes()
        self.static = StaticIndex(scene.band_polygons(0.035, 0.505))
        self._box = oriented_box
        fp = self.artifact['sources']['footprint']
        self.footprint = (fp['front']+fp['back'], 2*fp['half_width'], (fp['front']-fp['back'])/2)
        campus = self.settings['campus']
        self.max_replans = int(campus['max_replans'])
        self.min_free_width = float(campus['lane_min_free_width_m'])

    @property
    def graph_version(self):
        return self.artifact['graph_version']

    # ------------------------------------------------------------------ checks
    def connector_ok(self, pose, world):
        """Straight connector from the robot to a graph point: the padded footprint, swept every
        0.1 m, touches no scene structure (with 5 cm margin)."""
        (x0, y0), (x1, y1) = pose[:2], world
        n = max(1, int(math.dist((x0, y0), (x1, y1))/.1))
        yaw = math.atan2(y1-y0, x1-x0)
        length, width, offset = self.footprint
        return not any(self.static.collides(self._box(x0+(x1-x0)*i/n, y0+(y1-y0)*i/n, yaw, length, width, offset), .05)
                       for i in range(n+1))

    def closures(self, obstacles):
        """connection → obstacle ids, for the lanes known obstacles leave too narrow."""
        polys = []
        for o in obstacles:
            c, s = math.cos(o.yaw), math.sin(o.yaw)
            hl, hw = o.length/2, o.width/2
            polys.append((o.id, [(o.x+c*u-s*v, o.y+s*u+c*v) for u, v in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))]))
        return self._blocked_connections(self.lanes, polys, self.min_free_width)

    # ------------------------------------------------------------------ planning
    def plan(self, pose_world, destination, closed=None, route_id=None):
        """Route (campus_router.Route) or RoutingError."""
        return self.router.plan(pose_world, destination, blocked_connections=set(closed or ()),
                                connector_ok=self.connector_ok, route_id=route_id)

    def remaining_connections(self, route, x, y):
        """Connections of the route from the segment nearest to (x, y) on."""
        pts = route.path
        if len(pts) < 2:
            return list(route.connections)
        best, index = math.inf, 0
        for i, (a, b) in enumerate(zip(pts, pts[1:])):
            d = _segment_distance((x, y), a, b)
            if d < best:
                best, index = d, i
        offset = len(pts)-1-len(route.connections)        # a projection connector adds a leading segment
        return list(route.connections[max(0, index-offset):])

    @staticmethod
    def densified(points, x, y, step=.5):
        """The route polyline from the point nearest to (x, y), every ``step`` metres (corridor claims
        must see a corridor entry between two distant graph nodes)."""
        if len(points) < 2:
            return list(points)
        best, index = math.inf, 0
        for i, (a, b) in enumerate(zip(points, points[1:])):
            d = _segment_distance((x, y), a, b)
            if d < best:
                best, index = d, i
        out = []
        for a, b in zip(points[index:], points[index+1:]):
            n = max(1, int(math.dist(a, b)/step))
            out += [(a[0]+(b[0]-a[0])*k/n, a[1]+(b[1]-a[1])*k/n) for k in range(n)]
        out.append(tuple(points[-1]))
        return out

    def describe(self, route, revision, reason, replans, closed=None, waypoints_remaining=None):
        """MissionRoute of a planned route (world frame, bounded sizes)."""
        closed = closed or {}
        path = list(route.path)
        if len(path) > MAX_PATH_POINTS:
            stride = math.ceil(len(path)/MAX_PATH_POINTS)
            path = path[::stride][:MAX_PATH_POINTS-1]+[path[-1]]
        return MissionRoute(
            id=route.id, revision=revision, algorithm=route.algorithm, graph_version=route.graph_version, reason=reason,
            corridors=route.corridors[:64], narrow_corridors=tuple(self.router.narrow_corridors(route))[:64],
            path=tuple((round(x, 3), round(y, 3)) for x, y in path),
            waypoints=tuple((round(w['world'][0], 3), round(w['world'][1], 3), round(w['world'][2], 4)) for w in route.waypoints)[:64],
            distance_m=round(route.distance_m, 3), planning_ms=round(route.planning_s*1000, 3),
            waypoints_remaining=waypoints_remaining, replans=replans,
            closed_connections=tuple(sorted(closed))[:64],
            blocking_obstacles=tuple(sorted({o for ids in closed.values() for o in ids}))[:64])


def _segment_distance(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy or 1.)))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)
