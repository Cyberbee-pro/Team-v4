import sys
import types
from types import SimpleNamespace

import numpy as np


def _install_ros_import_stubs():
    if 'rclpy' in sys.modules:
        return
    rclpy=types.ModuleType('rclpy')
    rclpy.__path__=[]
    sys.modules['rclpy']=rclpy

    duration=types.ModuleType('rclpy.duration')
    class Duration:
        def __init__(self,seconds):
            self.seconds=seconds
            self.nanoseconds=int(seconds*1_000_000_000)
    duration.Duration=Duration
    sys.modules['rclpy.duration']=duration

    executors=types.ModuleType('rclpy.executors')
    executors.SingleThreadedExecutor=type('SingleThreadedExecutor',(),{})
    sys.modules['rclpy.executors']=executors

    node_module=types.ModuleType('rclpy.node')
    node_module.Node=type('Node',(),{})
    sys.modules['rclpy.node']=node_module

    qos=types.ModuleType('rclpy.qos')
    qos.QoSProfile=type('QoSProfile',(),{'__init__':lambda self,**kwargs:None})
    qos.DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL=1)
    qos.ReliabilityPolicy=SimpleNamespace(RELIABLE=1)
    qos.qos_profile_sensor_data=object()
    sys.modules['rclpy.qos']=qos

    ros_time=types.ModuleType('rclpy.time')
    ros_time.Time=type('Time',(),{'from_msg':staticmethod(lambda msg:msg)})
    sys.modules['rclpy.time']=ros_time

    for package,types_map in (
            ('geometry_msgs',{'Twist':None,'PoseStamped':None}),
            ('nav_msgs',{'OccupancyGrid':None,'Path':None}),
            ('sensor_msgs',{'LaserScan':None}),
            ('std_msgs',{'String':None})):
        parent=types.ModuleType(package)
        parent.__path__=[]
        msg_module=types.ModuleType(package+'.msg')
        for name in types_map:
            if name=='Twist':
                def init(self):
                    self.linear=SimpleNamespace(x=0.,y=0.,z=0.)
                    self.angular=SimpleNamespace(x=0.,y=0.,z=0.)
                cls=type(name,(),{'__init__':init})
            else:
                cls=type(name,(),{})
            setattr(msg_module,name,cls)
        sys.modules[package]=parent
        sys.modules[package+'.msg']=msg_module

    tf2=types.ModuleType('tf2_ros')
    tf2.Buffer=type('Buffer',(),{})
    tf2.TransformListener=type('TransformListener',(),{})
    tf2.TransformException=type('TransformException',(Exception,),{})
    sys.modules['tf2_ros']=tf2


_install_ros_import_stubs()
import airmouse_navigation.navigator as navigator_module
from airmouse_navigation.navigator import Navigator


def _stamp(sec,nanosec=0):
    return SimpleNamespace(sec=sec,nanosec=nanosec)


def _clock(now_ns):
    return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now_ns))


def test_rejected_scan_does_not_replace_data_or_refresh_receipt_time():
    node=object.__new__(Navigator)
    old_scan=object()
    node.scan=old_scan
    node.scan_received=12.5
    node.scan_stamp_ns=9_000_000_000
    node.get_clock=lambda:_clock(10_000_000_000)
    node.p=lambda name:.5
    node.report=lambda message:None
    rejected=SimpleNamespace(header=SimpleNamespace(stamp=_stamp(9)))

    node.on_scan(rejected)

    assert node.scan is old_scan
    assert node.scan_received==12.5
    assert node.scan_stamp_ns==9_000_000_000


def test_rejected_map_does_not_replace_grid_or_refresh_receipt_time():
    node=object.__new__(Navigator)
    old_map=object()
    node.map=old_map
    node.map_received=12.5
    node.map_stamp_ns=9_000_000_000
    node.map_header_stamp=_stamp(9)
    node.get_clock=lambda:_clock(20_000_000_000)
    node.p=lambda name:5.
    node.report=lambda message:None
    origin=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.),orientation=SimpleNamespace(
        x=0.,y=0.,z=0.,w=1.))
    msg=SimpleNamespace(header=SimpleNamespace(frame_id='map',stamp=_stamp(10)),
                        info=SimpleNamespace(resolution=.05,width=1,height=1,origin=origin),
                        data=[0])

    node.on_map(msg)

    assert node.map is old_map
    assert node.map_received==12.5
    assert node.map_stamp_ns==9_000_000_000


def test_monotonic_timeout_still_expires_with_paused_ros_clock():
    node=object.__new__(Navigator)
    node.map=object()
    node.scan=SimpleNamespace(header=SimpleNamespace(stamp=_stamp(10)))
    node.map_header_stamp=_stamp(10)
    node.map_stamp_ns=node.scan_stamp_ns=10_000_000_000
    node.map_received=100.
    node.scan_received=100.
    node.get_clock=lambda:_clock(10_000_000_000)
    node.p=lambda name:{'map_timeout':5.,'scan_timeout':.5}[name]

    assert node.stale_input(now=100.6)=='HOLD: missing or stale LiDAR scan'


def _control_node():
    node=object.__new__(Navigator)
    params={'enabled':True,'map_timeout':5.,'scan_timeout':.5,'max_speed':.22,
            'radius':.33,'command_frame':'body'}
    node.p=lambda name:params[name]
    node.map=object()
    node.scan=SimpleNamespace(header=SimpleNamespace(
        frame_id='base_link',stamp=_stamp(10)),ranges=np.ones(360),
        angle_min=-1.,angle_increment=.01,range_min=.1,range_max=10.)
    node.map_header_stamp=_stamp(10)
    node.map_stamp_ns=node.scan_stamp_ns=10_000_000_000
    node.map_received=node.scan_received=0.
    node.path=[]
    node.goal=None
    node.last_plan=0.
    node.last_progress=0.
    node.progress_pose=None
    node.blocked_since=None
    node.anchor=None
    node.shutdown_requested=False
    node.shutdown_complete=False
    node.cmd=SimpleNamespace(messages=[],publish=lambda msg:node.cmd.messages.append(msg))
    node.report=lambda message:None
    node.stale_input=lambda now=None:None
    return node


def test_control_uses_pose_refreshed_after_synchronous_plan():
    node=_control_node()
    poses=iter(((0.,0.,0.),(2.,3.,1.)))
    node.pose=lambda:next(poses)
    def plan(x,y,yaw,now):
        node.path=[(4.,6.)]
        return True
    node.plan=plan
    velocity_args=[]
    original_velocity=navigator_module.body_velocity
    original_guard=navigator_module.guard_velocity
    navigator_module.body_velocity=lambda *args:(velocity_args.append(args) or (.1,.2))
    navigator_module.guard_velocity=lambda vx,vy,*args:(vx,vy,False)
    try:
        node.control()
    finally:
        navigator_module.body_velocity=original_velocity
        navigator_module.guard_velocity=original_guard

    assert velocity_args==[(2.,3.,1.,.22)]
    assert node.cmd.messages[-1].linear.x==.1


def test_control_stops_when_map_expires_during_planning():
    node=_control_node()
    poses=iter(((0.,0.,0.),(1.,1.,0.)))
    node.pose=lambda:next(poses)
    node.plan=lambda x,y,yaw,now:(node.path.append((4.,6.)) or True)
    checks=iter((None,'HOLD: missing or stale SLAM map'))
    node.stale_input=lambda now=None:next(checks)
    original_velocity=navigator_module.body_velocity
    original_guard=navigator_module.guard_velocity
    navigator_module.body_velocity=lambda *args:(.1,.2)
    navigator_module.guard_velocity=lambda vx,vy,*args:(vx,vy,False)
    try:
        node.control()
    finally:
        navigator_module.body_velocity=original_velocity
        navigator_module.guard_velocity=original_guard

    assert all(msg.linear.x==0. for msg in node.cmd.messages)


def test_control_rechecks_inputs_immediately_before_nonzero_command():
    node=_control_node()
    poses=iter(((0.,0.,0.),(1.,1.,0.)))
    node.pose=lambda:next(poses)
    node.plan=lambda x,y,yaw,now:(node.path.append((4.,6.)) or True)
    checks=iter((None,None,'HOLD: missing or stale LiDAR scan'))
    node.stale_input=lambda now=None:next(checks)
    original_velocity=navigator_module.body_velocity
    original_guard=navigator_module.guard_velocity
    navigator_module.body_velocity=lambda *args:(.1,.2)
    navigator_module.guard_velocity=lambda vx,vy,*args:(vx,vy,False)
    try:
        node.control()
    finally:
        navigator_module.body_velocity=original_velocity
        navigator_module.guard_velocity=original_guard

    assert all(msg.linear.x==0. for msg in node.cmd.messages)


def test_shutdown_publishes_zero_and_waits_for_bounded_ack():
    node=object.__new__(Navigator)
    node.shutdown_requested=False
    node.shutdown_complete=False
    class Publisher:
        def __init__(self):
            self.messages=[]
            self.timeout=None
        def publish(self,msg):
            self.messages.append(msg)
        def wait_for_all_acked(self,timeout):
            self.timeout=timeout.nanoseconds
            return True
    node.cmd=Publisher()
    node.get_logger=lambda:SimpleNamespace(error=lambda message:None,warning=lambda message:None)

    node.request_termination()
    node.control()

    assert node.shutdown_complete
    assert len(node.cmd.messages)==1
    assert node.cmd.messages[0].linear.x==0.
    assert node.cmd.timeout<=250_000_000
