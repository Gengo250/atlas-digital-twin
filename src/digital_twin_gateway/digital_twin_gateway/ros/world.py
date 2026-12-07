"""Lite-engine subscriptions and validated commands for world-state v1.

Subscriptions normalize ROS messages once and hand plain values to the WorldStore.
Commands run as rclpy service/action calls whose futures complete on the executor thread
and are bridged to asyncio, so the API loop never blocks on ROS.
"""
import asyncio
import math
import time
from datetime import datetime, timezone
from uuid import uuid4
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from ..world.models import CommandResult, Mission, WorldObstacle
from ..world.store import field_name

LIVE = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
EVENTS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)


def battery_of(e, sim_time, low_pct=25., critical_pct=10.):
    """Battery block of an AMR entity, or None (no battery fields: an older engine, or not an AMR)."""
    capacity = getattr(e, 'battery_capacity_wh', 0.)
    if e.type != 'amr' or not capacity or capacity <= 0:
        return None
    values = [e.battery_pct, e.battery_energy_wh, capacity, e.battery_remaining_s]
    if not all(math.isfinite(v) for v in values):
        raise ValueError('non-finite battery state')
    pct = min(100., max(0., e.battery_pct))
    level = 'critical' if pct <= critical_pct else 'low' if pct <= low_pct else 'ok'
    remaining = e.battery_remaining_s if e.battery_remaining_s >= 0 else None
    return dict(percent=round(pct, 2), charging=bool(e.battery_charging), energy_wh=max(0., e.battery_energy_wh),
                capacity_wh=capacity, remaining_s=remaining, level=level, sim_time=sim_time)


def normalize_world(msg, battery_thresholds=(25., 10.)):
    def obstacle(o):
        return dict(id=o.id, kind=o.kind, origin=o.origin, x=o.x, y=o.y, yaw=o.yaw,
                    length=o.length, width=o.width, height=o.height)
    entities = []
    for e in msg.entities:
        values = [e.x, e.y, e.z, e.yaw, e.vx, e.vy, e.wz, e.speed]
        if not all(math.isfinite(v) for v in values):
            raise ValueError('non-finite entity state')
        entities.append(dict(id=e.id, type=e.type, x=e.x, y=e.y, z=e.z, yaw=e.yaw, vx=e.vx, vy=e.vy, wz=e.wz,
                             speed=e.speed, state=e.state, activity=e.activity or None,
                             activity_progress=min(1., max(0., e.activity_progress)), carrying=e.carrying,
                             look=e.look, field_state=field_name(e.field_state), field_length=max(0., e.field_length),
                             reason=e.reason or None, battery=battery_of(e, msg.sim_time, *battery_thresholds)))
    return dict(session_id=msg.session_id, sim_time=msg.sim_time, rtf=msg.real_time_factor,
                target_rtf=msg.target_real_time_factor, paused=msg.paused, overruns=msg.overruns,
                scene_sha256=msg.scene_sha256, entities=entities, obstacles=[obstacle(o) for o in msg.obstacles])


def subscribe_world(node, store, settings):
    """Subscriptions for world-state v1; empty when the lite interfaces are not installed."""
    try:
        from amr_lite_interfaces.msg import SimEvent, WorldState
    except ImportError:
        node.get_logger().warning('amr_lite_interfaces not installed: world-state v1 has no engine data')
        return []
    from nav_msgs.msg import Path
    from diagnostic_msgs.msg import DiagnosticArray

    def world(msg):
        try:
            ops = getattr(getattr(store, 'ops', None), 'ops', None)
            thresholds = (ops.battery_low_pct, ops.battery_critical_pct) if ops is not None else (25., 10.)
            state = normalize_world(msg, thresholds)
        except (ValueError, TypeError) as error:
            node.get_logger().warning(f'Invalid world state rejected: {error}', throttle_duration_sec=5)
            return
        # The link-fault layer passes the message through unchanged unless a test injects delay/loss.
        store.link_faults.submit('world', lambda received, value: store.update_engine(value, received), state)

    def event(msg):
        try:
            store.add_event(dict(seq=msg.seq, sim_time=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                                 kind=msg.kind[:64], entity=msg.entity[:64], other=msg.other[:64],
                                 detail=msg.detail[:256], x=msg.x, y=msg.y))
        except (ValueError, TypeError):
            node.get_logger().warning('Invalid simulation event rejected', throttle_duration_sec=5)

    def plan(robot_id, msg):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if all(math.isfinite(v) for point in points for v in point):
            store.update_plan(robot_id, points, msg.header.frame_id)

    def watchdog(msg):
        for status in msg.status:
            robot_id = status.hardware_id
            if status.name == f'nav_watchdog/{robot_id}' and status.message in ('active', 'starting', 'recovering', 'failed'):
                detail = next((kv.value for kv in status.values if kv.key == 'detail'), '')
                store.update_nav_stack(robot_id, status.message, detail)

    def diagnostics(robot_id, msg):
        for status in msg.status:
            if status.name == 'navigation/interlock':
                store.update_interlock(robot_id, status.message)

    subscriptions = [node.create_subscription(WorldState, settings.lite_world_topic, world, LIVE),
                     node.create_subscription(SimEvent, settings.lite_events_topic, event, EVENTS),
                     node.create_subscription(DiagnosticArray, '/nav_watchdog/status', watchdog, 10)]
    # One plan and one interlock per robot, each from that robot's own namespace: a plan or an
    # interlock state can never be attributed to another robot.
    for robot in settings.fleet:
        plan_topic = settings.plan_topic if not robot.namespace else robot.topic('plan')
        subscriptions += [
            node.create_subscription(Path, plan_topic, lambda msg, r=robot.id: plan(r, msg),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                durability=DurabilityPolicy.VOLATILE)),
            node.create_subscription(DiagnosticArray, robot.topic('navigation/diagnostics'),
                                     lambda msg, r=robot.id: diagnostics(r, msg), LIVE)]
    return subscriptions


def bridge(ros_future, loop, timeout):
    """Await an rclpy future from asyncio; resolved on the executor thread."""
    future = loop.create_future()

    def done(f):
        def deliver():
            if future.done():
                return
            if f.exception() is not None:
                future.set_exception(f.exception())
            else:
                future.set_result(f.result())
        loop.call_soon_threadsafe(deliver)
    ros_future.add_done_callback(done)
    return asyncio.wait_for(future, timeout)


DRIVING = ('pending', 'active', 'recovering')
ENDED = ('succeeded', 'failed', 'canceled', 'rejected', 'blocked')
REPLAN_REASONS = ('obstacle', 'navigation_failed', 'visual_occupancy', 'manual')
WAIT_FIELDS = dict(waiting_for=None, waiting_on=None, blocking_robot=None, queue_position=None)


def waiting_fields(info):
    return dict(waiting_for=info.kind, waiting_on=info.on, blocking_robot=info.blocker, queue_position=info.position)


class Commands:
    """Mission and obstacle commands. Missions go through the fleet coordinator (world/traffic.py):
    a station is reserved before the robot's Nav2 goal is sent, otherwise the mission waits in that
    station's queue; the coordinator's periodic step (coordinate()) dispatches queued missions, holds
    a goal (cancel) before a busy narrow corridor or while yielding to another AMR, a forklift or a
    person, sends it again (resume) when clear, and stops robots in an unresolvable conflict (blocked).

    Graph missions (strategy ``graph``, the default; Phase 8.2): at every dispatch or resume the
    operational route is planned on the campus graph from the robot's current pose (world/routing.py,
    the existing amr_route_planner A*), excluding lanes known obstacles leave too narrow, and its
    objectives are sent to the robot's own Nav2 ``navigate_through_poses``; Nav2 keeps planning the
    collision-aware geometry between them and avoiding obstacles locally. A known obstacle closing a
    lane ahead, or a Nav2 failure, triggers a bounded replan (``max_replans``); without an alternative
    the robot is stopped and the mission reported ``blocked``. Strategy ``direct`` keeps the previous
    NavigateToPose behaviour. Only Nav2 actions are used; each robot's command guard remains its only
    cmd_vel writer."""

    def __init__(self, node, store, settings, stations, corridors=(), vehicles=None, routing=None, routing_error=None):
        from amr_lite_interfaces.srv import AddObstacle, RemoveObstacle, RequestRoom
        from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
        from rclpy.action import ActionClient
        from ..world.traffic import Traffic
        self.node, self.store, self.settings, self.stations = node, store, settings, stations
        self.AddObstacle, self.RemoveObstacle, self.NavigateToPose = AddObstacle, RemoveObstacle, NavigateToPose
        self.NavigateThroughPoses = NavigateThroughPoses
        self.add_client = node.create_client(AddObstacle, '/lite_sim/add_obstacle')
        self.remove_client = node.create_client(RemoveObstacle, '/lite_sim/remove_obstacle')
        self.RequestRoom = RequestRoom
        self.room_client = node.create_client(RequestRoom, '/lite_sim/request_room')
        # One client per robot and action, on that robot's own Nav2 (its namespace).
        self.navigate = {r.id: ActionClient(node, NavigateToPose, r.topic('navigate_to_pose')) for r in settings.fleet}
        self.through = {r.id: ActionClient(node, NavigateThroughPoses, r.topic('navigate_through_poses')) for r in settings.fleet}
        self.traffic = Traffic({k: v['pose'] for k, v in stations.items()}, corridors, vehicles=vehicles)
        self.routing, self.routing_error = routing, routing_error
        self.goals = {}        # mission id → goal handle of its current Nav2 goal
        self.tokens = {}       # mission id → token of the goal whose callbacks may still update it
        self.intent = {}       # mission id → 'hold' | 'block': why the coordinator cancelled its goal
        self.recovery_mark = {}
        self.routes = {}       # mission id → route bookkeeping (route, revision, replans, signature)
        self.replan_requests = {}  # mission id → reason, executed by the next coordination step
        self.closed = {}       # connection → obstacle ids (lanes closed by known obstacles / restrictions)
        self.dirty = set()     # mission ids whose route must be re-checked against the closures
        self.last_replan = {}  # mission id → monotonic time of its last restriction-driven replan
        self.pending_timing = {}  # mission id → replan timing record, completed when the goal is accepted

    async def add_obstacle(self, request):
        if not self.add_client.service_is_ready():
            return CommandResult(accepted=False, reason='lite engine unavailable')
        r = self.AddObstacle.Request(kind=request.kind, x=float(request.x), y=float(request.y), yaw=float(request.yaw))
        response = await bridge(self.add_client.call_async(r), asyncio.get_running_loop(), self.settings.command_timeout)
        if not response.accepted:
            return CommandResult(accepted=False, reason=response.reason)
        o = response.obstacle
        return CommandResult(accepted=True, reason=None, obstacle=WorldObstacle(
            id=o.id, kind=o.kind, origin=o.origin, x=o.x, y=o.y, yaw=o.yaw, length=o.length, width=o.width, height=o.height))

    async def remove_obstacle(self, identifier=''):
        if not self.remove_client.service_is_ready():
            return CommandResult(accepted=False, reason='lite engine unavailable')
        response = await bridge(self.remove_client.call_async(self.RemoveObstacle.Request(id=identifier)),
                                asyncio.get_running_loop(), self.settings.command_timeout)
        return CommandResult(accepted=response.accepted, reason=response.reason or None, removed=response.removed)

    def _mission(self, previous, **changes):
        return previous.model_copy(update={**changes, 'updated_at': datetime.now(timezone.utc)})

    def _amrs(self):
        view = self.store.coordination_view()
        return {e.id: e for e in view[1] if e.type == 'amr'} if view else {}

    async def start_mission(self, request):
        registration = self.store.registration
        station = self.stations.get(request.destination)
        if station is None:
            return CommandResult(accepted=False, reason=f'unknown destination {request.destination!r}')
        if registration is None:
            return CommandResult(accepted=False, reason='world/map registration unavailable')
        navigate = self.navigate.get(request.robot_id)
        if navigate is None:
            return CommandResult(accepted=False, reason=f'unknown robot {request.robot_id!r}')
        strategy = request.strategy
        if strategy == 'graph' and self.routing is None:
            return CommandResult(accepted=False, reason=f'graph routing unavailable: {self.routing_error or "not configured"}')
        # Never act on stale telemetry: the robot's pose and state may no longer be what the Gateway shows.
        freshness, age = self.store.telemetry_freshness()
        if freshness != 'online':
            return CommandResult(accepted=False, reason=f'robot telemetry is {freshness}'
                                 f'{f" ({age:.1f} s old)" if age is not None else ""}: mission refused until fresh data arrives')
        active = self.store.mission(request.robot_id)
        if active and active.status in DRIVING:
            return CommandResult(accepted=False, reason=f'mission {active.id} is still {active.status}; cancel it first')
        client = self.through[request.robot_id] if strategy == 'graph' else navigate
        if not client.server_is_ready():
            action = 'navigate_through_poses' if strategy == 'graph' else 'navigate_to_pose'
            return CommandResult(accepted=False, reason=f'Nav2 {action} of {request.robot_id} unavailable')
        # Inactive Nav2 lifecycle nodes reject every goal ('Nav2 rejected the goal' told the operator nothing): while the
        # nav_watchdog reports the robot's stack as starting/recovering/failed the mission is refused up front with the
        # stack state. Runtimes without the watchdog report nothing and are not affected.
        stack = self.store.nav_stack(request.robot_id) if hasattr(self.store, 'nav_stack') else None
        if stack is not None and stack[0] != 'active':
            return CommandResult(accepted=False, reason=f'navigation stack of {request.robot_id} is {stack[0]}'
                                 f'{f" ({stack[1]})" if stack[1] else ""}: mission refused until Nav2 is active')
        refusal = self._battery_refusal(request)
        if refusal:
            return CommandResult(accepted=False, reason=refusal)
        if active and active.status == 'waiting':
            # A waiting mission has no Nav2 goal running: the new request replaces it.
            self._end(active, 'canceled', f'replaced by a mission to {request.destination}')
        wx, wy, wyaw = station['pose'][0], station['pose'][1], station['pose'][5]
        now = datetime.now(timezone.utc)
        mission = Mission(id=f'mission_{uuid4().hex[:8]}', robot_id=request.robot_id, destination=request.destination,
                          strategy=strategy, status='pending', detail=None, goal=(wx, wy, wyaw),
                          distance_remaining_m=None, recoveries=0, created_at=now, updated_at=now)
        # Reservation decision before any await: simultaneous requests are decided one at a time.
        decision, info = self.traffic.request(request.robot_id, request.destination, self._amrs())
        if decision == 'reject':
            rejected = self._mission(mission, status='rejected', detail=info)
            self.store.update_mission(rejected)
            return CommandResult(accepted=False, reason=info, mission=rejected)
        if decision == 'queue':
            waiting = self._mission(mission, status='waiting', **waiting_fields(info))
            self.store.update_mission(waiting)
            return CommandResult(accepted=True, reason=None, mission=waiting)
        return await self._send(mission)

    def _battery_refusal(self, request):
        """Optional policy (ops setting battery_refuse_missions_below_pct, off by default): a robot below it may
        only be sent to a charging station. Simulated battery: the policy is a twin feature, not a safety function."""
        ops = getattr(getattr(self.store, 'ops', None), 'ops', None)
        limit = getattr(ops, 'battery_refuse_missions_below_pct', None)
        if limit is None or (self.stations.get(request.destination) or {}).get('kind') == 'charging':
            return None
        robot = self._amrs().get(request.robot_id)
        battery = getattr(robot, 'battery', None)
        if battery is not None and battery.percent < limit:
            return f'simulated battery of {request.robot_id} at {battery.percent:.0f}% (below {limit:.0f}%): send it to a charger'
        return None

    def _end(self, mission, status, detail=None):
        """Mission over (no Nav2 goal left running for it): release everything it held."""
        # A blocked mission keeps naming the robot it conflicts with.
        fields = WAIT_FIELDS if status != 'blocked' else {**WAIT_FIELDS, 'blocking_robot': mission.blocking_robot,
                                                         'waiting_for': mission.waiting_for, 'waiting_on': mission.waiting_on}
        self.store.update_mission(self._mission(mission, status=status, detail=detail, **fields))
        self.traffic.mission_ended(mission.robot_id)
        for table in (self.goals, self.tokens, self.intent, self.recovery_mark, self.routes, self.replan_requests,
                      self.last_replan, self.pending_timing):
            table.pop(mission.id, None)
        self.dirty.discard(mission.id)

    # ------------------------------------------------------------------ operational routes
    def _route(self, mission, reason):
        """Plan the mission's operational route from the robot's current pose; returns the route or
        (status, detail) when there is none (``blocked`` when known obstacles cut every route)."""
        from amr_route_planner.route_planner import RoutingError
        robot = self._amrs().get(mission.robot_id)
        if robot is None:
            return None, ('failed', 'robot pose unavailable for route planning')
        info = self.routes.setdefault(mission.id, {'revision': 0, 'replans': 0, 'signature': None, 'route': None})
        try:
            route = self.routing.plan((robot.x, robot.y, robot.yaw), mission.destination, self.closed)
        except RoutingError as error:
            if self.closed:
                try:
                    self.routing.plan((robot.x, robot.y, robot.yaw), mission.destination)
                    obstacles = sorted({o for ids in self.closed.values() for o in ids})
                    return None, ('blocked', f'no operational route to {mission.destination}: lanes closed by {", ".join(obstacles)}')
                except RoutingError:
                    pass
            return None, ('failed', f'no operational route to {mission.destination}: {error}'[:256])
        if route.signature() != info['signature']:
            info['revision'] += 1
            info['signature'] = route.signature()
        info.update(route=route, reason=reason)
        return route, None

    def _route_field(self, mission, waypoints_remaining=None):
        info = self.routes.get(mission.id)
        if not info or info['route'] is None:
            return mission.route
        route = info['route']
        closed = {c: ids for c, ids in self.closed.items()}
        described = self.routing.describe(route, info['revision'], info['reason'], info['replans'], closed,
                                          waypoints_remaining)
        ops = getattr(self.store, 'ops', None)
        timing = self.pending_timing.get(mission.id)
        update = {}
        if ops is not None and closed:
            update['restriction_sources'] = tuple(ops.restrictions.sources_for(set(closed), ops.perception_mode))[:3]
        if timing is not None and timing.get('previous_path'):
            update['previous_path'] = tuple(tuple(p) for p in timing['previous_path'][:128])
        return described.model_copy(update=update) if update else described

    def _through_goal(self, route):
        goal = self.NavigateThroughPoses.Goal()
        stamp = self.node.get_clock().now().to_msg()
        for w in route.waypoints:
            p = PoseStamped()
            p.header.frame_id, p.header.stamp = 'map', stamp
            mx, my, myaw = w['map']
            p.pose.position.x, p.pose.position.y = float(mx), float(my)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(myaw/2), math.cos(myaw/2)
            goal.poses.append(p)
        return goal

    async def _send(self, mission, reason='initial'):
        """Send (or send again: resume, replan) the mission's Nav2 goal; returns the command result."""
        robot = mission.robot_id
        graph = mission.strategy == 'graph'
        client = self.through[robot] if graph else self.navigate[robot]
        if not client.server_is_ready():
            action = 'navigate_through_poses' if graph else 'navigate_to_pose'
            self._end(mission, 'failed', f'Nav2 {action} of {robot} unavailable')
            return CommandResult(accepted=False, reason=f'Nav2 {action} of {robot} unavailable', mission=self.store.mission(robot))
        if graph:
            route, failure = self._route(mission, reason)
            if route is None:
                # No route (e.g. known obstacles close every alternative): stop a goal still driving the
                # previous route, then end the mission with the reason.
                handle = self.goals.pop(mission.id, None)
                self._end(mission, *failure)
                if handle is not None:
                    await bridge(handle.cancel_goal_async(), asyncio.get_running_loop(), self.settings.command_timeout)
                return CommandResult(accepted=False, reason=failure[1], mission=self.store.mission(robot))
            goal = self._through_goal(route)
            pending = self._mission(mission, status='pending', route=self._route_field(mission, len(route.waypoints)), **WAIT_FIELDS)
        else:
            registration = self.store.registration
            wx, wy, wyaw = mission.goal
            mx, my = registration.world_to_map(wx, wy)
            myaw = registration.world_yaw_to_map(wyaw)
            goal = self.NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(myaw/2), math.cos(myaw/2)
            pending = self._mission(mission, status='pending', **WAIT_FIELDS)
        # A replan keeps the mission's running state (Nav2 preempts the previous goal with the new one).
        if reason in REPLAN_REASONS and mission.status in DRIVING:
            pending = pending.model_copy(update={'status': 'recovering' if reason == 'navigation_failed' else mission.status})
        self.store.update_mission(pending)
        self.intent.pop(mission.id, None)
        token = self.tokens[mission.id] = object()
        base = pending.recoveries
        loop = asyncio.get_running_loop()

        def feedback(message):
            current = self.store.mission(robot)
            if self.tokens.get(mission.id) is not token or mission.id in self.intent or current is None or current.id != mission.id \
                    or current.status not in DRIVING:
                return
            f = message.feedback
            remaining, recoveries = max(0., f.distance_remaining), base+f.number_of_recoveries
            status = 'active' if current.status == 'pending' else current.status
            if recoveries > current.recoveries:
                status, self.recovery_mark[mission.id] = 'recovering', remaining
            elif status == 'recovering' and remaining < self.recovery_mark.get(mission.id, math.inf)-.5:
                status = 'active'
            changes = dict(status=status, distance_remaining_m=remaining, recoveries=recoveries)
            if graph and current.route is not None:
                left = int(getattr(f, 'number_of_poses_remaining', 0))
                if left != current.route.waypoints_remaining:
                    changes['route'] = current.route.model_copy(update={'waypoints_remaining': left})
            self.store.update_mission(self._mission(current, **changes))
        handle = await bridge(client.send_goal_async(goal, feedback_callback=feedback), loop, self.settings.command_timeout)
        if self.tokens.get(mission.id) is not token:
            # Cancelled or replaced while the goal was being sent: that goal must not keep driving.
            if handle.accepted:
                await bridge(handle.cancel_goal_async(), loop, self.settings.command_timeout)
            return CommandResult(accepted=False, reason='mission cancelled or replaced', mission=self.store.mission(robot))
        if not handle.accepted:
            self._end(pending, 'rejected', 'Nav2 rejected the goal')
            return CommandResult(accepted=False, reason='Nav2 rejected the goal', mission=self.store.mission(robot))
        self.goals[mission.id] = handle
        self._replan_done(mission, route if graph else None)
        current = self.store.mission(robot)
        if current is not None and current.id == mission.id and current.status == 'pending':
            self.store.update_mission(self._mission(current, status='active'))

        def finished(future):
            from action_msgs.msg import GoalStatus
            current = self.store.mission(robot)
            if self.tokens.get(mission.id) is not token or current is None or current.id != mission.id:
                return
            try:
                result = future.result()
                status = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_CANCELED: 'canceled'}.get(
                    result.status, 'failed')
                detail = None if status == 'succeeded' else f'Nav2 status {result.status}, error {result.result.error_code}'
            except Exception as error:  # executor shutdown or transport failure
                status, detail = 'failed', str(error)[:256]
            intent = self.intent.pop(mission.id, None)
            self.goals.pop(mission.id, None)
            if status != 'succeeded' and intent == 'hold':
                return                         # held by the coordinator: stays waiting, resumed later
            if status != 'succeeded' and intent == 'block':
                status, detail = 'blocked', current.detail
            info = self.routes.get(mission.id)
            if graph and status == 'failed' and info is not None and info['replans'] < self.routing.max_replans:
                # Nav2 could not complete the route: replan from where the robot is (next coordination
                # step, on the API loop), bounded by max_replans.
                self.replan_requests[mission.id] = 'navigation_failed'
                self.store.update_mission(self._mission(current, status='recovering', detail=detail))
                return
            if status == 'succeeded' and current.route is not None:
                current = current.model_copy(update={'route': current.route.model_copy(update={'waypoints_remaining': 0})})
            self._end(current, status, detail)
        handle.get_result_async().add_done_callback(finished)
        return CommandResult(accepted=True, reason=None, mission=self.store.mission(robot))

    async def cancel_mission(self, robot_id):
        current = self.store.mission(robot_id)
        if current is None or current.status not in DRIVING+('waiting',):
            return CommandResult(accepted=False, reason='no active mission')
        handle = self.goals.get(current.id)
        if current.status == 'waiting' or (handle is None and current.id in self.replan_requests):
            # Queued, held, or between a failed route and its replan: no goal is driving the robot
            # (a hold's cancel may still be in flight).
            self._end(current, 'canceled', 'canceled while waiting' if current.status == 'waiting' else 'canceled')
            if handle is not None:
                await bridge(handle.cancel_goal_async(), asyncio.get_running_loop(), self.settings.command_timeout)
            return CommandResult(accepted=True, reason=None, mission=self.store.mission(robot_id))
        if handle is None:
            return CommandResult(accepted=False, reason='mission has no Nav2 goal handle')
        self.intent.pop(current.id, None)
        await bridge(handle.cancel_goal_async(), asyncio.get_running_loop(), self.settings.command_timeout)
        return CommandResult(accepted=True, reason=None, mission=self.store.mission(robot_id))

    # ---------------------------------------------------------------- fleet coordination
    def _routes_for_traffic(self, missions, entities):
        """Remaining operational route (densified) of every graph mission with an open route."""
        amrs = {e.id: e for e in entities if e.type == 'amr'}
        out = {}
        for robot, m in missions.items():
            info = self.routes.get(m.id) if m is not None else None
            if info and info['route'] is not None and m.status in DRIVING+('waiting',) and robot in amrs:
                e = amrs[robot]
                out[robot] = self.routing.densified(info['route'].path, e.x, e.y)
        return out

    async def coordinate(self):
        """One coordination step (called periodically by the API loop)."""
        view = self.store.coordination_view()
        if view is None:
            return
        sim, entities, missions, plans = view
        changed = False
        ops = getattr(self.store, 'ops', None)
        if ops is not None:
            # Visual occupancy (sim clock), alerts; with routing, the mode-dependent restriction set.
            ops.evaluate(sim, {e.id: (e.x, e.y) for e in entities if e.type == 'amr'})
        if self.routing is not None:
            closed = ops.restriction_closures(self.routing, self.store.obstacles()) if ops is not None else \
                self.routing.closures(self.store.obstacles())
            changed, self.closed = closed != self.closed, closed
            if changed:
                self.dirty |= {m.id for m in missions.values() if m is not None and m.strategy == 'graph' and m.status in DRIVING}
        routes = self._routes_for_traffic(missions, entities) if self.routing is not None else None
        actions, waiting = self.traffic.step(sim, entities, missions, plans, routes)
        for robot, info in waiting.items():
            m = missions.get(robot)
            fields = waiting_fields(info)
            if m is not None and m.status == 'waiting' and any(getattr(m, k) != v for k, v in fields.items()):
                self.store.update_mission(self._mission(m, **fields))
        for action in actions:
            kind, robot = action[0], action[1]
            m = self.store.mission(robot)
            if m is None:
                continue
            try:
                if kind in ('dispatch', 'resume') and m.status == 'waiting':
                    await self._send(m, 'initial' if kind == 'dispatch' else 'resume')
                elif kind == 'hold' and m.status in DRIVING:
                    await self._stop(m, 'hold', status='waiting', **waiting_fields(action[2]))
                elif kind == 'waiting' and m.status == 'waiting':
                    fields = waiting_fields(action[2])
                    if any(getattr(m, k) != v for k, v in fields.items()):
                        self.store.update_mission(self._mission(m, **fields))
                elif kind == 'block' and m.status in DRIVING+('waiting',):
                    await self._stop(m, 'block', status='blocked', detail=f'persistent conflict with {action[2].on}',
                                     **waiting_fields(action[2]))
            except (asyncio.TimeoutError, RuntimeError) as error:
                self.node.get_logger().warning(f'coordination {kind} {robot} failed: {error}')
        if self.routing is not None:
            await self._replans(changed, sim, entities)
        await self._request_room()
        stations, corridors = self.traffic.describe(entities)
        self.store.update_reservations(stations, corridors)

    async def _request_room(self):
        """Ask every person a robot is held for to make room (repeated each step while the hold lasts;
        the engine request expires by itself)."""
        holds = self.traffic.person_holds_now()
        if not holds or not self.room_client.service_is_ready():
            return
        loop = asyncio.get_running_loop()
        for robot, person in sorted(holds.items()):
            try:
                await bridge(self.room_client.call_async(self.RequestRoom.Request(robot_id=robot, person_id=person)),
                             loop, self.settings.command_timeout)
            except (asyncio.TimeoutError, RuntimeError) as error:
                self.node.get_logger().warning(f'request_room {robot}/{person} failed: {error}')

    async def _replans(self, closures_changed, sim=None, entities=()):
        """Bounded graph replans: a known obstacle closed a lane still ahead on the route, or Nav2 failed
        the route. A route that is still valid is never recomputed, and an identical route is not sent
        again for an obstacle (it cannot contain a closed lane)."""
        amrs = self._amrs()
        for robot in sorted(self.navigate):
            m = self.store.mission(robot)
            if m is None or m.strategy != 'graph' or m.status not in DRIVING:
                continue
            reason = self.replan_requests.pop(m.id, None)
            info = self.routes.get(m.id)
            if reason == 'navigation_failed':
                person = self.traffic.person_blocker(robot, entities)
                if person is not None:
                    # Nav2 gave up with a person against the robot: wait for (and ask) the person instead
                    # of spending a replan on the same blocked spot.
                    kind, _, waiting = self.traffic.hold_for_person(robot, person, sim, m.id)
                    if kind == 'hold':
                        self.store.update_mission(self._mission(m, status='waiting', **waiting_fields(waiting)))
                    else:
                        await self._stop(m, 'block', status='blocked', detail=f'persistent conflict with {person}',
                                         **waiting_fields(waiting))
                    continue
            hit = set()
            if reason is None and m.id in self.dirty and info and info['route'] is not None and robot in amrs:
                e = amrs[robot]
                hit = set(self.routing.remaining_connections(info['route'], e.x, e.y)) & set(self.closed)
                if not hit:
                    self.dirty.discard(m.id)
                else:
                    reason = self._closure_reason(hit)
                    # No replan storms: a restriction-driven replan of one mission at most every cooldown
                    # (the mission stays dirty and is re-checked next step; Nav2 keeps avoiding locally).
                    cooldown = self._cooldown()
                    if time.monotonic()-self.last_replan.get(m.id, -math.inf) < cooldown:
                        continue
                    self.dirty.discard(m.id)
                    self.last_replan[m.id] = time.monotonic()
            if reason is None:
                continue
            self._replan_started(m, reason, hit)
            try:
                await self._replan(m, reason)
            except (asyncio.TimeoutError, RuntimeError) as error:
                self.node.get_logger().warning(f'replan {robot} failed: {error}')

    def _closure_reason(self, connections):
        ops = getattr(self.store, 'ops', None)
        if ops is None:
            return 'obstacle'
        sources = set(ops.restrictions.sources_for(connections, ops.perception_mode))
        if 'SIMULATION_OBSTACLE' in sources:
            return 'obstacle'
        if 'VISUAL_OCCUPANCY' in sources:
            return 'visual_occupancy'
        return 'manual' if 'MANUAL_RESTRICTION' in sources else 'obstacle'

    def _cooldown(self):
        ops = getattr(self.store, 'ops', None)
        return ops.ops.occupancy.replan_cooldown_s if ops is not None else 0.

    def _replan_started(self, mission, reason, connections):
        ops = getattr(self.store, 'ops', None)
        if ops is None:
            return
        restrictions = [r for c in connections for r in ops.restrictions.by_connection(c)]
        info = self.routes.get(mission.id) or {}
        previous = info.get('route')
        self.pending_timing[mission.id] = {
            'reason': reason, 'decided_wall': time.time(), 'connections': sorted(connections),
            'restrictions': sorted(r.id for r in restrictions),
            'first_observation_wall': min((r.detail.get('first_wall') or r.created_wall for r in restrictions), default=None),
            'confirmed_wall': max((r.detail.get('confirmed_wall') or r.created_wall for r in restrictions), default=None),
            'restriction_wall': max((r.created_wall for r in restrictions), default=None),
            'previous_path': [list(p) for p in previous.path][:128] if previous is not None else None}

    def _replan_done(self, mission, route):
        timing = self.pending_timing.pop(mission.id, None)
        ops = getattr(self.store, 'ops', None)
        if timing is None or ops is None or route is None:
            return
        now = time.time()
        timing.update(goal_accepted_wall=now, planning_s=round(route.planning_s, 6))
        stages = {}
        if timing['restriction_wall'] is not None:
            stages['restriction_to_decision_s'] = round(timing['decided_wall']-timing['restriction_wall'], 4)
            stages['restriction_to_goal_s'] = round(now-timing['restriction_wall'], 4)
        if timing['first_observation_wall'] is not None and timing['confirmed_wall'] is not None:
            stages['observation_to_confirmation_s'] = round(timing['confirmed_wall']-timing['first_observation_wall'], 4)
            if timing['restriction_wall'] is not None:
                stages['confirmation_to_restriction_s'] = round(timing['restriction_wall']-timing['confirmed_wall'], 4)
        stages['decision_to_goal_s'] = round(now-timing['decided_wall'], 4)
        stages['planning_s'] = timing['planning_s']
        if 'restriction_to_goal_s' in stages:
            ops.metrics.replan_latency.observe(stages['restriction_to_goal_s'])
        ops.events.emit('replan_timing', source='fleet_coordinator', entity_id=mission.robot_id, correlation_id=mission.id,
                        payload={'mission_id': mission.id, 'reason': timing['reason'], 'connections': timing['connections'][:16],
                                 'restrictions': timing['restrictions'][:16], 'stages': stages,
                                 'previous_path': timing['previous_path'], 'new_path': [list(p) for p in route.path][:128]})

    async def _replan(self, mission, reason):
        info = self.routes.setdefault(mission.id, {'revision': 0, 'replans': 0, 'signature': None, 'route': None})
        if info['replans'] >= self.routing.max_replans:
            detail = f'replan budget exhausted ({self.routing.max_replans}) after {reason.replace("_", " ")}'
            await self._stop(mission, 'block', status='blocked', detail=detail)
            return
        info['replans'] += 1
        await self._send(mission, reason)

    async def _stop(self, mission, intent, **changes):
        """Cancel the mission's Nav2 goal on behalf of the coordinator (hold or block)."""
        handle = self.goals.get(mission.id)
        stopped = self._mission(mission, **changes)
        if intent == 'block':
            stopped = stopped.model_copy(update=WAIT_FIELDS | {k: v for k, v in changes.items() if k in WAIT_FIELDS})
            self.traffic.mission_ended(mission.robot_id)
        self.store.update_mission(stopped)
        if handle is None:
            if intent == 'block':
                self._end(stopped, 'blocked', stopped.detail)
            return
        self.intent[mission.id] = intent
        await bridge(handle.cancel_goal_async(), asyncio.get_running_loop(), self.settings.command_timeout)
