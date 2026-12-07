"""Interlock failure cases; these tests do not stand in for physical acceptance."""
from types import SimpleNamespace
import time
from geometry_msgs.msg import TwistStamped
from amr_navigation.command_guard import CommandGuard

def fixture():
    now=time.monotonic();cmd=TwistStamped();cmd.twist.linear.x=.2
    # TF only needs stamps here; the real integration audit verifies connectivity.
    tf=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=10,nanosec=0)))
    guard=SimpleNamespace(last_clock=10.,clock_changed=now,command=cmd,covariance=[0.]*36,
        received={k:now for k in ['scan','top_scan','odom','command']},stamps={k:10. for k in ['scan','top_scan','odom','command']},
        buffer=SimpleNamespace(lookup_transform=lambda *a:tf,clear=lambda:None),
        get_publishers_info_by_topic=lambda _:[],get_name=lambda:'navigation_command_guard')
    guard.command_gap=lambda failure:CommandGuard.command_gap(guard,failure)
    return guard,now

def test_missing_sensors_fail_closed():
    for key in ['scan','top_scan','odom','command']:
        g,t=fixture();g.received.pop(key)
        assert CommandGuard.check(g,t,10.)=='Missing or stale '+key

def test_stale_clock_and_clock_reset():
    g,t=fixture();assert CommandGuard.check(g,t+1.1,10.)=='Simulation clock stopped or reset'
    g,t=fixture();CommandGuard.check(g,t,1.);assert g.command is None and g.covariance is None

def test_uncertain_localization_and_drive_limits():
    g,t=fixture();assert CommandGuard.check(g,t,10.)=='ready'
    g.covariance[35]=2.;assert CommandGuard.check(g,t,10.)=='Localization unavailable or uncertain'
    g,t=fixture();g.command.twist.linear.x=.71;assert CommandGuard.check(g,t,10.)=='Command outside drive limits'
    g,t=fixture();g.command.twist.linear.x=-.1;assert CommandGuard.check(g,t,10.)=='Command outside drive limits'

def test_duplicate_command_owner():
    g,t=fixture();g.get_publishers_info_by_topic=lambda _:[SimpleNamespace(node_name='manual')]
    assert CommandGuard.check(g,t,10.).startswith('Conflicting command publishers')


def test_clock_failure_latches_zero_and_requests_simulation_pause(monkeypatch):
    import rclpy
    monkeypatch.setenv("GZ_PARTITION", "navigation_unit_test")
    rclpy.init()
    guard=CommandGuard()
    messages=[];pauses=[]
    try:
        guard.publisher=SimpleNamespace(publish=messages.append)
        guard.emergency_pause=lambda wall:pauses.append(wall)
        guard.command=TwistStamped();guard.command.twist.linear.x=.4
        guard.check=lambda wall,sim:'ready'
        guard.tick()
        assert messages[-1].twist.linear.x==.4
        guard.check=lambda wall,sim:'Simulation clock stopped or reset'
        guard.tick()
        assert guard.emergency_latched and pauses
        assert messages[-1].twist.linear.x==0.
        # Sensor recovery must not silently restart motion after emergency pause.
        guard.check=lambda wall,sim:'ready'
        guard.tick()
        assert messages[-1].twist.linear.x==0.
    finally:
        guard.destroy_node();rclpy.shutdown()


def test_pose_latched_before_the_guard_starts_is_received(monkeypatch):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    monkeypatch.setenv("GZ_PARTITION", "navigation_unit_test")
    rclpy.init()
    amcl=rclpy.create_node('amcl_latch_test')
    pub=amcl.create_publisher(PoseWithCovarianceStamped,'/amcl_pose',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
    pose=PoseWithCovarianceStamped();pose.pose.covariance[0]=.2;pub.publish(pose)   # AMCL's single estimate at start
    guard=CommandGuard()
    try:
        end=time.monotonic()+5.
        while guard.covariance is None and time.monotonic()<end:
            rclpy.spin_once(guard,timeout_sec=.1);rclpy.spin_once(amcl,timeout_sec=0.)
        assert guard.covariance is not None and guard.covariance[0]==.2
    finally:
        guard.destroy_node();amcl.destroy_node();rclpy.shutdown()

def test_gazebo_timeout_exit_zero_is_not_a_pause_acknowledgement():
    errors=[]
    guard=SimpleNamespace(pause_acknowledged=False,
        pause_process=SimpleNamespace(poll=lambda:0,communicate=lambda:('Service call timed out\n',None)),
        next_pause_retry=100.,get_logger=lambda:SimpleNamespace(error=errors.append))
    CommandGuard.emergency_pause(guard,10.)
    assert not guard.pause_acknowledged and guard.pause_process is None and errors
    guard.pause_process=SimpleNamespace(poll=lambda:0,communicate=lambda:('data: true\n',None))
    CommandGuard.emergency_pause(guard,11.)
    assert guard.pause_acknowledged


def test_lite_pause_requires_engine_acknowledgement():
    errors,calls=[],[]
    class Future:
        def __init__(self,result):self.value=result
        def done(self):return True
        def result(self):return self.value
    client=SimpleNamespace(service_is_ready=lambda:True,call_async=lambda request:calls.append(request.data) or Future(SimpleNamespace(success=False)))
    guard=SimpleNamespace(backend='lite',pause_acknowledged=False,pause_process=None,next_pause_retry=0.,pause_client=client,
        get_logger=lambda:SimpleNamespace(error=errors.append))
    guard.emergency_pause_lite=lambda wall:CommandGuard.emergency_pause_lite(guard,wall)
    CommandGuard.emergency_pause(guard,10.)
    assert calls==[True] and guard.pause_process is not None
    CommandGuard.emergency_pause(guard,10.5)
    assert not guard.pause_acknowledged and guard.pause_process is None
    CommandGuard.emergency_pause(guard,11.)
    assert calls==[True]
    guard.pause_process=Future(SimpleNamespace(success=True))
    CommandGuard.emergency_pause(guard,12.5)
    assert guard.pause_acknowledged


def test_wrong_frame_or_empty_360_scan_is_not_fresh():
    from sensor_msgs.msg import LaserScan
    for frame,ranges in [('laser_frame',[1.]),('top_laser_frame',[float('inf')])]:
        g=SimpleNamespace(received={},stamps={})
        m=LaserScan();m.header.frame_id=frame;m.range_min,m.range_max=.12,20.;m.ranges=ranges
        CommandGuard.sensor(g,'top_scan',m)
        assert 'top_scan' not in g.received
    g=SimpleNamespace(received={},stamps={})
    m=LaserScan();m.header.frame_id='top_laser_frame';m.range_min,m.range_max=.12,20.;m.ranges=[3.]
    CommandGuard.sensor(g,'top_scan',m)
    assert 'top_scan' in g.received


def test_front_scan_open_space_is_fresh_but_nan_or_wrong_frame_is_not():
    from sensor_msgs.msg import LaserScan
    for frame,ranges,fresh in [('laser_frame',[float('inf')]*5,True),('laser_frame',[float('nan'),1.],False),
                               ('top_laser_frame',[1.],False),('laser_frame',[],False)]:
        g=SimpleNamespace(received={},stamps={})
        m=LaserScan();m.header.frame_id=frame;m.range_min,m.range_max=.08,20.;m.ranges=ranges
        CommandGuard.sensor(g,'scan',m)
        assert ('scan' in g.received)==fresh,(frame,ranges)

def test_audit_detects_blind_sectors():
    from amr_navigation.audit import blind_arc
    # Zink renderer fault: the left 45-90 deg of the front scanner never returns.
    front=[True]*271+[False]*90
    assert blind_arc(front,False)==90
    # A 360 deg scan's blind arc may span the wrap-around (rear door).
    ring=[False]*20+[True]*680+[False]*20
    assert blind_arc(ring,True)==40 and blind_arc(ring,False)==20
    assert blind_arc([False]*8,True)==8


def test_standstill_after_zero_command_is_standby_not_a_failure():
    nav=[SimpleNamespace(node_name='controller_server')]
    g,t=fixture();g.nav_topic='/nav_cmd_vel';g.get_publishers_info_by_topic=lambda topic:nav if topic=='/nav_cmd_vel' else []
    g.command.twist.linear.x=0.;g.received.pop('command')            # last Nav2 command was a stop
    assert CommandGuard.check(g,t,10.)=='Standby: no active Nav2 command'
    g.stamps['command']=9.;g.received['command']=t                     # zero command 1 s old in sim time
    assert CommandGuard.check(g,t,10.)=='Standby: no active Nav2 command'
    g.command=None;g.received.pop('command')                            # nothing sent yet
    assert CommandGuard.check(g,t,10.)=='Standby: no active Nav2 command'


def test_silence_after_motion_or_without_publisher_is_a_failure():
    nav=[SimpleNamespace(node_name='controller_server')]
    g,t=fixture();g.nav_topic='/nav_cmd_vel';g.get_publishers_info_by_topic=lambda topic:nav if topic=='/nav_cmd_vel' else []
    g.received.pop('command')                                           # stopped arriving while moving (0.2 m/s)
    assert CommandGuard.check(g,t,10.)=='Missing or stale command'
    g,t=fixture();g.nav_topic='/nav_cmd_vel'
    g.command.twist.linear.x=0.;g.received.pop('command')             # zero, but the publisher is gone
    assert CommandGuard.check(g,t,10.)=='Missing or stale command'


def test_declared_engine_pause_holds_zero_without_latching_but_undeclared_stall_still_latches(monkeypatch):
    """Regression (scenario engine_pause, 2026-12-07): a pause requested through /lite_sim/set_paused stopped the clock
    while the robot moved; the guard latched it as clock loss ('restart navigation') and the robot never moved again
    after the resume. A declared pause is held with zero commands; an undeclared stall or a clock reset still latch."""
    import rclpy
    monkeypatch.setenv("GZ_PARTITION", "navigation_unit_test")
    rclpy.init()
    guard=CommandGuard()
    messages=[];pauses=[]
    try:
        guard.publisher=SimpleNamespace(publish=messages.append)
        guard.emergency_pause=lambda wall:pauses.append(wall)
        guard.command=TwistStamped();guard.command.twist.linear.x=.4
        guard.check=lambda wall,sim:'ready'
        guard.tick();assert messages[-1].twist.linear.x==.4                     # moving
        guard.engine_event(SimpleNamespace(kind='paused'))
        guard.check=lambda wall,sim:'Simulation clock stopped or reset'
        for _ in range(3):
            guard.tick()
        assert not guard.emergency_latched and not pauses and messages[-1].twist.linear.x==0.
        guard.engine_event(SimpleNamespace(kind='resumed'))
        guard.tick();assert not guard.emergency_latched                          # clock not flowing yet: grace
        guard.check=lambda wall,sim:'ready'
        guard.tick();assert messages[-1].twist.linear.x==.4                     # resumes under every check
        guard.declared_until=0.
        guard.check=lambda wall,sim:'Simulation clock stopped or reset'         # undeclared stall while moving
        guard.tick();assert guard.emergency_latched and pauses and messages[-1].twist.linear.x==0.
    finally:
        guard.destroy_node();rclpy.shutdown()


def test_clock_reset_latches_even_during_a_declared_pause(monkeypatch):
    import rclpy
    monkeypatch.setenv("GZ_PARTITION", "navigation_unit_test")
    rclpy.init()
    guard=CommandGuard()
    try:
        guard.publisher=SimpleNamespace(publish=lambda m:None)
        guard.emergency_pause=lambda wall:None
        guard.command=TwistStamped()
        guard.engine_event(SimpleNamespace(kind='paused'))
        guard.check=lambda wall,sim:'Simulation clock reset'
        guard.tick();assert guard.emergency_latched
    finally:
        guard.destroy_node();rclpy.shutdown()


def test_events_executor_guard_keeps_its_wall_timer_and_gets_the_engine_pause_acknowledgement():
    """P13.3: the guard process runs under rclpy's EventsExecutor. With real topics and a fake lite engine (its /clock,
    /lite_sim/events and /lite_sim/set_paused): the wall-clock timer keeps publishing zero while the simulation
    clock is frozen, a declared pause does not latch, and a clock reset latches and is paused through the service
    with the engine's acknowledgement (the response future completes under this executor)."""
    import threading
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rosgraph_msgs.msg import Clock
    from std_srvs.srv import SetBool
    from amr_lite_interfaces.msg import SimEvent
    from amr_navigation.command_guard import make_executor
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    context=rclpy.Context();rclpy.init(context=context,args=['--ros-args','-p','simulation_backend:=lite'])
    rclpy.init(args=['--ros-args','-p','simulation_backend:=lite'])
    guard=CommandGuard()
    executor,name=make_executor();executor.add_node(guard)
    engine=rclpy.create_node('fake_lite_engine',context=context)
    engine_executor=SingleThreadedExecutor(context=context);engine_executor.add_node(engine)
    pauses,zeros=[],[]
    def set_paused(request,response):
        pauses.append(request.data);response.success=True;return response
    engine.create_service(SetBool,'/lite_sim/set_paused',set_paused)
    clock=engine.create_publisher(Clock,'/clock',10)
    events=engine.create_publisher(SimEvent,'/lite_sim/events',QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE))
    engine.create_subscription(TwistStamped,'/cmd_vel',lambda m:zeros.append((time.monotonic(),m.twist.linear.x)),10)
    threads=[threading.Thread(target=e.spin,daemon=True) for e in (executor,engine_executor)]
    for t in threads:t.start()
    def publish_clock(sim):
        m=Clock();m.clock.sec=int(sim);m.clock.nanosec=int((sim%1)*1e9);clock.publish(m)
    def wait_for(condition,timeout=5.):
        end=time.monotonic()+timeout
        while time.monotonic()<end and not condition():time.sleep(.02)
        return condition()
    try:
        assert name=='events'
        sim=10.
        for _ in range(100):
            sim+=.01;publish_clock(sim);time.sleep(.01)
        assert wait_for(lambda:abs(guard.get_clock().now().nanoseconds/1e9-sim)<.05)    # sim time arrives
        e=SimEvent();e.kind='paused';events.publish(e)
        assert wait_for(lambda:guard.declared_pause)
        frozen=time.monotonic();time.sleep(1.6)                                          # clock frozen > 1 s
        held=[x for t,x in zeros if t>frozen]
        assert len(held)>=20 and all(x==0. for x in held)                               # wall timer: ~20 Hz zeros
        assert guard.reason=='Simulation paused on request: holding zero command' and not guard.emergency_latched and not pauses
        publish_clock(sim-5.)                                                            # clock reset
        assert wait_for(lambda:guard.pause_acknowledged)
        assert guard.emergency_latched and pauses and all(pauses)
        after=time.monotonic();time.sleep(.3)
        assert all(x==0. for t,x in zeros if t>after) and any(t>after for t,_ in zeros)
    finally:
        executor.shutdown(timeout_sec=1.);engine_executor.shutdown(timeout_sec=1.)
        guard.destroy_node();engine.destroy_node()
        rclpy.shutdown();rclpy.shutdown(context=context)
