"""Nav2 bringup watchdog of the lite runtime (Phase 13 stability).

Under start-up load a Nav2 lifecycle manager can lose the response of a ``change_state`` call: it then waits
forever (its service client has no timeout), the rest of its nodes are never activated and the robot's stack stays
inactive: AMCL inactive → no ``map`` frame → the global costmap times out → the navigation manager aborts its
bringup, and every goal is rejected ("Action server is inactive"). Observed 2026-12-06 on amr_01 with three stacks,
the Gateway, a perception service and a training job on the same machine.

This node checks, per robot, the lifecycle state of every node its two lifecycle managers manage (their
``node_names`` parameter, in their order). After ``grace_s`` from the first check, a stack that is not fully active
is completed directly: each node, in the manager's order, is configured if unconfigured and activated if inactive
(the transitions the manager itself would have requested), every call with a timeout. A localization stack is
completed before the navigation stack of the same robot. Up to ``max_attempts`` per robot, ``retry_s`` apart.

It changes no parameter and never deactivates anything. The per-robot result is published as diagnostics on
``/nav_watchdog/status`` (level OK: active; WARN: starting/recovering; ERROR: failed); the Gateway reports a robot's
navigation as online only when this status says its stack is active.
"""
import time
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.srv import GetParameters
from . import fleet

MANAGERS = ('lifecycle_manager_localization', 'lifecycle_manager_navigation')
STATE_NAMES = {State.PRIMARY_STATE_UNKNOWN: 'unknown', State.PRIMARY_STATE_UNCONFIGURED: 'unconfigured',
               State.PRIMARY_STATE_INACTIVE: 'inactive', State.PRIMARY_STATE_ACTIVE: 'active', State.PRIMARY_STATE_FINALIZED: 'finalized'}


class NavWatchdog(Node):
    def __init__(self):
        super().__init__('nav_watchdog')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.robots = fleet.parse_robots(p('robots', ''))
        if not self.robots:
            raise ValueError('nav_watchdog: parameter robots (comma-separated ids) is required')
        self.period, self.grace, self.retry = p('check_period_s', 5.), p('grace_s', 75.), p('retry_s', 30.)
        self.max_attempts, self.call_timeout = int(p('max_attempts', 3)), p('call_timeout_s', 8.)
        self.group = ReentrantCallbackGroup()
        self.clients_ = {}
        self.nodes = {}                     # (robot, manager) → [node names]
        self.started = time.monotonic()
        self.status = {r: {'state': 'starting', 'attempts': 0, 'last_attempt': None, 'detail': 'waiting for the stack'} for r in self.robots}
        self.pub = self.create_publisher(DiagnosticArray, '/nav_watchdog/status', 10)
        self.busy = False
        self.create_timer(self.period, self.check, callback_group=self.group)

    def name(self, robot, node):
        ns = fleet.namespace(robot)
        return f'/{ns}/{node}' if ns else f'/{node}'

    def client(self, kind, name):
        key = (kind, name)
        if key not in self.clients_:
            srv, suffix = {'get': (GetState, 'get_state'), 'change': (ChangeState, 'change_state'),
                           'params': (GetParameters, 'get_parameters')}[kind]
            self.clients_[key] = self.create_client(srv, f'{name}/{suffix}', callback_group=self.group)
        return self.clients_[key]

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=1.):
            return None
        future = client.call_async(request)
        deadline = time.monotonic()+self.call_timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.02)
        return future.result() if future.done() else None

    def managed(self, robot, manager):
        key = (robot, manager)
        if key not in self.nodes:
            req = GetParameters.Request(names=['node_names'])
            res = self.call(self.client('params', self.name(robot, manager)), req)
            if res is None or not res.values or not res.values[0].string_array_value:
                return None
            self.nodes[key] = list(res.values[0].string_array_value)
        return self.nodes[key]

    def state(self, robot, node):
        res = self.call(self.client('get', self.name(robot, node)), GetState.Request())
        return None if res is None else res.current_state.id

    def transition(self, robot, node, transition_id):
        res = self.call(self.client('change', self.name(robot, node)), ChangeState.Request(transition=Transition(id=transition_id)))
        return bool(res and res.success)

    def stack_states(self, robot):
        out = {}
        for manager in MANAGERS:
            names = self.managed(robot, manager)
            if names is None:
                return None
            out[manager] = [(n, self.state(robot, n)) for n in names]
        return out

    def complete(self, robot, states):
        """Bring every node of the robot's stacks to active, in the managers' order. Returns (ok, detail)."""
        for manager in MANAGERS:
            for node, sid in states[manager]:
                sid = self.state(robot, node) if sid is None else sid
                if sid == State.PRIMARY_STATE_UNCONFIGURED:
                    if not self.transition(robot, node, Transition.TRANSITION_CONFIGURE):
                        return False, f'{node}: configure failed'
                    sid = State.PRIMARY_STATE_INACTIVE
                if sid == State.PRIMARY_STATE_INACTIVE:
                    if not self.transition(robot, node, Transition.TRANSITION_ACTIVATE):
                        return False, f'{node}: activate failed'
                elif sid != State.PRIMARY_STATE_ACTIVE:
                    return False, f'{node}: state {STATE_NAMES.get(sid, sid)}'
        return True, 'stack completed by the watchdog'

    def check(self):
        if self.busy:
            return
        self.busy = True
        try:
            now = time.monotonic()
            for robot in self.robots:
                s = self.status[robot]
                if s['state'] in ('active', 'failed'):
                    if s['state'] == 'active':
                        # keep watching: a stack that became inactive later is reported, not restarted silently
                        sid = self.state(robot, 'bt_navigator')
                        if sid is not None and sid != State.PRIMARY_STATE_ACTIVE:
                            s.update(state='starting', detail=f'bt_navigator {STATE_NAMES.get(sid, sid)}')
                    continue
                states = self.stack_states(robot)
                if states is None:
                    s['detail'] = 'lifecycle managers not reachable yet'
                    continue
                pending = [(n, STATE_NAMES.get(sid, 'no response')) for m in MANAGERS for n, sid in states[m] if sid != State.PRIMARY_STATE_ACTIVE]
                if not pending:
                    s.update(state='active', detail='all lifecycle nodes active' if not s['attempts'] else s['detail'])
                    continue
                s['detail'] = ', '.join(f'{n}={st}' for n, st in pending[:4])
                if now-self.started < self.grace or (s['last_attempt'] and now-s['last_attempt'] < self.retry):
                    continue
                if s['attempts'] >= self.max_attempts:
                    s.update(state='failed', detail=f'still inactive after {s["attempts"]} attempts: {s["detail"]}')
                    self.get_logger().error(f'{robot}: Nav2 stack not active: {s["detail"]}')
                    continue
                s['attempts'] += 1
                s['last_attempt'] = now
                s['state'] = 'recovering'
                self.get_logger().warning(f'{robot}: Nav2 stack incomplete after bringup ({s["detail"]}); completing it (attempt {s["attempts"]})')
                ok, detail = self.complete(robot, states)
                s['detail'] = detail
                if ok:
                    s['state'] = 'active'
                    self.get_logger().info(f'{robot}: {detail}')
        finally:
            self.busy = False
            self.publish()

    def publish(self):
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        level = {'active': DiagnosticStatus.OK, 'starting': DiagnosticStatus.WARN, 'recovering': DiagnosticStatus.WARN, 'failed': DiagnosticStatus.ERROR}
        for robot, s in self.status.items():
            msg.status.append(DiagnosticStatus(name=f'nav_watchdog/{robot}', hardware_id=robot, level=level[s['state']], message=s['state'],
                                               values=[KeyValue(key='detail', value=s['detail'][:200]), KeyValue(key='attempts', value=str(s['attempts']))]))
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = NavWatchdog()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
