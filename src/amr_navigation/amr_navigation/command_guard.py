"""Fail-closed stamped command interlock; no path planning or motion generation.

The only /cmd_vel writer during Nav2 operation. Passes Nav2 commands only while
both scanners (front /scan and 360-degree /top_scan), odom, clock and localization
TF are fresh. Uses a wall-clock timer so a
paused simulator cannot freeze the guard. Original drive limits remain in force.

Topics are relative, so the guard serves the robot of its namespace: in the root namespace they
are the single-robot topics (/scan, /cmd_vel, ...); in /amr_02 they are /amr_02/scan ... with
``frame_prefix`` 'amr_02/' for that robot's TF frames (multi-robot lite twin, amr_lite_sim/fleet.py).
A guard only ever publishes its own robot's cmd_vel.

Parameter ``simulation_backend``: ``gazebo`` (default; requires GZ_PARTITION and pauses
through ``gz service``) or ``lite`` (pauses through the lite engine's /lite_sim/set_paused).
"""
import math
import os
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.clock import Clock,ClockType
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped,PoseWithCovarianceStamped
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from tf2_ros import Buffer,TransformListener
from std_srvs.srv import SetBool


def command_is_finite(command):
    return all(math.isfinite(v) for v in [command.twist.linear.x,command.twist.linear.y,command.twist.linear.z,
        command.twist.angular.x,command.twist.angular.y,command.twist.angular.z])


class CommandGuard(Node):
    def __init__(self):
        super().__init__('navigation_command_guard',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.backend=self.declare_parameter('simulation_backend','gazebo').value
        self.frame_prefix=self.declare_parameter('frame_prefix','').value
        if self.backend not in ('gazebo','lite'):raise RuntimeError('simulation_backend must be gazebo or lite')
        if self.backend=='gazebo' and not os.environ.get('GZ_PARTITION'):
            raise RuntimeError('Set GZ_PARTITION to the existing warehouse partition before starting navigation')
        self.pause_client=self.create_client(SetBool,'/lite_sim/set_paused') if self.backend=='lite' else None
        self.buffer=Buffer(node=self);self.listener=TransformListener(self.buffer,self)
        self.received={};self.stamps={};self.command=None;self.covariance=None
        self.last_clock=None;self.clock_changed=0.;self.last_motion=0.;self.emergency_latched=False;self.pause_process=None;self.pause_acknowledged=False;self.next_pause_retry=0.;self.reason='Waiting for sensors and localization';self.last_report=0.
        self.create_subscription(LaserScan,'scan',lambda m:self.sensor('scan',m),qos_profile_sensor_data)
        self.create_subscription(LaserScan,'top_scan',lambda m:self.sensor('top_scan',m),qos_profile_sensor_data)
        self.create_subscription(Odometry,'odom',lambda m:self.sensor('odom',m),qos_profile_sensor_data)
        # AMCL latches its pose and republishes only after motion: a volatile subscription that
        # matches after the first estimate would never see one, and the robot could never move.
        self.create_subscription(PoseWithCovarianceStamped,'amcl_pose',self.localized,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.nav_topic=self.create_subscription(TwistStamped,'nav_cmd_vel',self.velocity,10).topic_name
        self.publisher=self.create_publisher(TwistStamped,'cmd_vel',10)
        self.cmd_topic=self.publisher.topic_name
        self.diagnostics=self.create_publisher(DiagnosticArray,'navigation/diagnostics',10)
        # Lite engine: a pause requested by someone else (operator, scenario) stops the clock on purpose. It is held
        # with zero commands and is not latched as clock loss; on resume every freshness check applies again. A clock
        # stall without a declared pause, and any clock reset, still latch (F12.16).
        self.declared_pause=False;self.declared_until=0.
        if self.backend=='lite':
            from amr_lite_interfaces.msg import SimEvent
            self.create_subscription(SimEvent,'/lite_sim/events',self.engine_event,QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE))
        self.timer=self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    RESUME_GRACE_S=2.
    def engine_event(self,msg):
        if msg.kind=='paused' and self.pause_process is None and not self.emergency_latched:
            self.declared_pause=True                       # not our own emergency pause request
        elif msg.kind=='resumed':
            # the clock needs a moment to flow again after a declared pause
            if self.declared_pause:self.declared_until=time.monotonic()+self.RESUME_GRACE_S
            self.declared_pause=False
    def sensor(self,key,msg):
        self.received[key]=time.monotonic();self.stamps[key]=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        prefix=getattr(self,'frame_prefix','')
        frames={'scan':prefix+'laser_frame','top_scan':prefix+'top_laser_frame'}
        if key not in frames:return
        # Both scanners: right frame and well-formed ranges (NaN never valid). The 360-degree
        # scanner must also show at least one return: that is the blind-sensor check. The front
        # scanner may legitimately see nothing (open floor beyond its range ahead), so an all
        # +inf scan from it is a valid observation (Phase 6: open campus halls).
        well_formed=len(msg.ranges)>0 and not any(math.isnan(r) for r in msg.ranges)
        returns=any(math.isfinite(r) and msg.range_min<=r<=msg.range_max for r in msg.ranges)
        if msg.header.frame_id!=frames[key] or not well_formed or (key=='top_scan' and not returns):
            self.received.pop(key,None)
    def localized(self,msg):
        self.covariance=msg.pose.covariance
    def velocity(self,msg):
        self.command=msg;self.sensor('command',msg)
    def check(self,wall,sim):
        if self.last_clock is None or sim!=self.last_clock:
            if self.last_clock is not None and sim<self.last_clock:
                self.command=None;self.covariance=None;self.received.clear();self.buffer.clear()
                self.last_clock=sim;self.clock_changed=wall
                return 'Simulation clock reset'
            self.last_clock=sim;self.clock_changed=wall
        if sim<=0 or wall-self.clock_changed>1.:return 'Simulation clock stopped or reset'
        for key in ['scan','top_scan','odom','command']:
            if key not in self.received or wall-self.received[key]>1.:
                return self.command_gap('Missing or stale '+key) if key=='command' else 'Missing or stale '+key
            age=sim-self.stamps[key]
            if age < -.1 or age > .4:
                return self.command_gap('Invalid simulation timestamp: '+key) if key=='command' else 'Invalid simulation timestamp: '+key
        if self.command is None or not command_is_finite(self.command):return 'Invalid command'
        if self.covariance is None or any(not math.isfinite(self.covariance[i]) or self.covariance[i]>1. for i in [0,7,35]):return 'Localization unavailable or uncertain'
        f=getattr(self,'frame_prefix','')
        try:
            for parent,child in [('map',f+'odom'),(f+'odom',f+'base_link')]:
                t=self.buffer.lookup_transform(parent,child,rclpy.time.Time())
                age=sim-(t.header.stamp.sec+t.header.stamp.nanosec/1e9)
                if age>.5 or age<-.8:return 'Stale localization/odometry TF'
            self.buffer.lookup_transform(f+'base_link',f+'laser_frame',rclpy.time.Time())
            self.buffer.lookup_transform(f+'base_link',f+'top_laser_frame',rclpy.time.Time())
        except Exception:return 'Localization TF unavailable'
        others=[p.node_name for p in self.get_publishers_info_by_topic(getattr(self,'cmd_topic','/cmd_vel')) if p.node_name!=self.get_name()]
        if others:return 'Conflicting command publishers: '+','.join(others)
        v=self.command.twist
        if v.linear.x<0 or abs(v.linear.x)>.70 or abs(v.angular.z)>1.50:return 'Command outside drive limits'
        return 'ready'
    def command_gap(self,failure):
        """Reason for a command stream that is absent or old. Nav2 ends every command stream with an
        explicit zero twist (goal reached, cancelled or failed, behaviour finished): silence after a zero
        command, with its publisher still present, is a legitimate standstill (no goal, a Wait recovery,
        replanning). Silence after a moving command, or a vanished publisher, is a communication failure
        (``failure``). Both are not ready: the guard keeps publishing zero velocity either way."""
        c=self.command
        if c is not None and (abs(c.twist.linear.x)>1e-3 or abs(c.twist.angular.z)>1e-3):return failure
        topic=getattr(self,'nav_topic',None)
        if topic is None or not self.get_publishers_info_by_topic(topic):return failure
        return 'Standby: no active Nav2 command'
    def tick(self):
        wall=time.monotonic();sim=self.get_clock().now().nanoseconds/1e9;reason=self.check(wall,sim)
        # ros2_control's simulation-clock update loop can stall while Gazebo keeps
        # integrating the last wheel command. Zero Twist alone cannot stop that
        # failure. Pause the SAME Gazebo partition through its native service.
        declared=reason=='Simulation clock stopped or reset' and (getattr(self,'declared_pause',False) or wall<getattr(self,'declared_until',0.))
        if reason=='Simulation clock reset' or (reason=='Simulation clock stopped or reset' and wall-self.last_motion<3. and not declared):
            self.emergency_latched=True
        if self.emergency_latched:
            reason='Emergency simulation pause: clock lost/reset; restart navigation'
            self.emergency_pause(wall)
        elif declared:
            reason='Simulation paused on request: holding zero command'
        elif reason=='ready' and (abs(self.command.twist.linear.x)>.001 or abs(self.command.twist.angular.z)>.001):
            self.last_motion=wall
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id=self.frame_prefix+'base_link'
        if reason=='ready':msg=self.command
        self.publisher.publish(msg)
        if reason!=self.reason or wall-self.last_report>1.:
            status=DiagnosticStatus(name='navigation/interlock',hardware_id='warehouse_amr',level=DiagnosticStatus.OK if reason=='ready' else DiagnosticStatus.WARN,message=reason,
                values=[KeyValue(key='command_topic_type',value='geometry_msgs/msg/TwistStamped'),KeyValue(key='localization_source',value='AMCL')])
            d=DiagnosticArray();d.header.stamp=self.get_clock().now().to_msg();d.status=[status];self.diagnostics.publish(d)
            if reason!=self.reason:self.get_logger().info(reason)
            self.last_report=wall;self.reason=reason
    def emergency_pause(self,wall):
        if self.pause_acknowledged:return
        if getattr(self,'backend','gazebo')=='lite':return self.emergency_pause_lite(wall)
        if self.pause_process is not None:
            code=self.pause_process.poll()
            if code is None:return
            output=self.pause_process.communicate()[0]
            self.pause_process=None
            # gz service can exit zero on timeout; require the actual Boolean ACK.
            if code==0 and 'data: true' in output:
                self.pause_acknowledged=True
                self.get_logger().error('Gazebo confirmed emergency pause')
                return
            self.get_logger().error('Emergency pause not acknowledged: '+output.strip())
        if wall<self.next_pause_retry:return
        self.next_pause_retry=wall+2.
        # No unpause is issued automatically. A bounded subprocess leaves the
        # wall-clock zero-command timer responsive even if Gazebo is unavailable.
        if not os.environ.get('GZ_PARTITION'):
            self.get_logger().error('Cannot pause safely: GZ_PARTITION must match the existing warehouse')
            return
        self.get_logger().error('Pausing existing Gazebo after simulation clock loss')
        self.pause_process=subprocess.Popen(['gz','service','-s','/world/warehouse/control',
            '--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean',
            '--timeout','1000','--req','pause: true'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)

    def emergency_pause_lite(self,wall):
        # Same contract as Gazebo: require the engine's acknowledgement, retry every 2 s,
        # never resume automatically.
        if self.pause_process is not None:
            if not self.pause_process.done():return
            result=self.pause_process.result();self.pause_process=None
            if result is not None and result.success:
                self.pause_acknowledged=True;self.get_logger().error('Lite engine confirmed emergency pause');return
            self.get_logger().error('Emergency pause not acknowledged by the lite engine')
        if wall<self.next_pause_retry:return
        self.next_pause_retry=wall+2.
        if not self.pause_client.service_is_ready():
            self.get_logger().error('Cannot pause safely: /lite_sim/set_paused unavailable');return
        self.get_logger().error('Pausing the lite engine after simulation clock loss')
        self.pause_process=self.pause_client.call_async(SetBool.Request(data=True))

    def stop(self):
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id=self.frame_prefix+'base_link';self.publisher.publish(msg)


def make_executor(environ=os.environ):
    """Executor for the guard process. Default: rclpy's EventsExecutor (rclpy.experimental, shipped with Jazzy). The
    callbacks and every check above are unchanged; only the dispatch moves to C++. Each guard receives every /tf
    message of the fleet plus /clock at the engine rate (about 300 messages per second); the Python
    SingleThreadedExecutor rebuilds its wait set on each one and spent ~37 % of a core per guard on it, the events
    executor ~11 % (docs/validation.md, performance). ATLAS_GUARD_EXECUTOR=single restores the Python executor."""
    from rclpy.executors import SingleThreadedExecutor
    choice=environ.get('ATLAS_GUARD_EXECUTOR','events')
    if choice not in ('events','single'):raise RuntimeError('ATLAS_GUARD_EXECUTOR must be events or single')
    if choice=='events':
        try:
            from rclpy.experimental import EventsExecutor
        except ImportError:
            return SingleThreadedExecutor(),'single (EventsExecutor unavailable)'
        return EventsExecutor(),'events'
    return SingleThreadedExecutor(),'single'


def main():
    rclpy.init();node=CommandGuard()
    executor,name=make_executor();executor.add_node(node)
    node.get_logger().info('Executor: '+name)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass     # SIGINT: the events executor reports the shutdown
    finally:
        if rclpy.ok():node.stop()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
