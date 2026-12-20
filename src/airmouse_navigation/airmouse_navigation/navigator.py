"""ROS 2 Humble adapter for the fixed-altitude navigation prototype."""
import math
import signal
import time
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from .dstar_lite import DStarLite
from .message_freshness import validate_stamp
from .planner import Grid, astar, clearance, frontier_goal, smooth, line_safe, body_velocity, guard_velocity


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Navigator(Node):
    def __init__(self):
        super().__init__('airmouse_navigator')
        for key,val in {'mode':'explore','planner':'dstar_lite','enabled':False,'radius':.33,'max_speed':.22,
                        'restrict_arena':True,'command_frame':'body',
                        'scan_timeout':.5,'map_timeout':5.,'tf_timeout':.7}.items():
            self.declare_parameter(key,val)
        self.map=None; self.scan=None
        self.map_received=0.; self.scan_received=0.
        self.map_stamp_ns=None; self.map_header_stamp=None; self.scan_stamp_ns=None
        self.shutdown_requested=False; self.shutdown_complete=False
        self.anchor=None; self.goal=None; self.manual_goal=None
        self.path=[]; self.search=None; self.search_key=None; self.banned=[]; self.blocked_since=None
        self.last_plan=0.; self.last_status=''; self.last_progress=0.
        self.progress_pose=None
        self.buffer=Buffer()
        self.listener=TransformListener(self.buffer,self)
        map_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,map_qos)
        self.create_subscription(LaserScan,'/lidar/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(PoseStamped,'/goal_pose',self.on_goal,10)
        self.cmd=self.create_publisher(Twist,'/cmd_vel',10)
        self.paths=self.create_publisher(Path,'/airmouse/path',map_qos)
        self.goals=self.create_publisher(PoseStamped,'/airmouse/goal',map_qos)
        self.status=self.create_publisher(String,'/airmouse/nav_status',map_qos)
        self.create_timer(.1,self.tick)
        self.get_logger().info('Navigator ready; set enabled=true to release motion. Stop keyboard teleop first.')

    def p(self,name):
        return self.get_parameter(name).value

    def on_map(self,msg):
        i=msg.info
        if i.resolution<=0 or len(msg.data)!=i.width*i.height or not i.width or not i.height:
            return
        if msg.header.frame_id!='map':
            self.report('ERROR: expected occupancy grid in map frame')
            return
        try:
            stamp_ns=validate_stamp(msg.header.stamp,self.get_clock().now().nanoseconds,
                                    self.p('map_timeout'),self.map_stamp_ns)
        except ValueError as e:
            self.report(f'Map rejected: {e}')
            return
        self.map=Grid(np.array(msg.data,dtype=np.int8).reshape(i.height,i.width),
                      i.resolution,(i.origin.position.x,i.origin.position.y),yaw_of(i.origin.orientation))
        self.map_received=time.monotonic()
        self.map_stamp_ns=stamp_ns
        self.map_header_stamp=msg.header.stamp

    def on_scan(self,msg):
        try:
            stamp_ns=validate_stamp(msg.header.stamp,self.get_clock().now().nanoseconds,
                                    self.p('scan_timeout'),self.scan_stamp_ns)
        except ValueError as e:
            self.report(f'LiDAR scan rejected: {e}')
            return
        self.scan=msg
        self.scan_received=time.monotonic()
        self.scan_stamp_ns=stamp_ns

    def on_goal(self,msg):
        if msg.header.frame_id!='map':
            self.report('Goal rejected: use RViz fixed frame map')
            return
        self.manual_goal=(msg.pose.position.x,msg.pose.position.y)
        self.goal=None; self.path=[]; self.last_plan=0.
        self.last_progress=time.monotonic(); self.progress_pose=None

    def report(self,msg):
        if msg!=self.last_status:
            self.last_status=msg
            self.get_logger().info(msg)
            self.status.publish(String(data=msg))

    def stop(self,msg):
        self.cmd.publish(Twist()); self.report(msg)

    def pose(self):
        t=self.buffer.lookup_transform('map','base_link',Time())
        stamped=Time.from_msg(t.header.stamp)
        age=(self.get_clock().now()-stamped).nanoseconds/1e9
        if age>self.p('tf_timeout') or age<-.1:
            raise RuntimeError(f'TF age {age:.2f}s')
        return t.transform.translation.x,t.transform.translation.y,yaw_of(t.transform.rotation)

    def stale_input(self,now=None):
        if self.map is None:
            return 'HOLD: missing or stale SLAM map'
        if self.scan is None:
            return 'HOLD: missing or stale LiDAR scan'
        if now is None:
            now=time.monotonic()
        now_ros_ns=self.get_clock().now().nanoseconds
        for name,msg,stamp_ns,received,timeout in (
                ('SLAM map',self.map_header_stamp,self.map_stamp_ns,self.map_received,self.p('map_timeout')),
                ('LiDAR scan',self.scan.header.stamp,self.scan_stamp_ns,self.scan_received,self.p('scan_timeout'))):
            try:
                validate_stamp(msg,now_ros_ns,timeout)
            except ValueError:
                return f'HOLD: missing or stale {name}'
            if now-received>timeout:
                return f'HOLD: missing or stale {name}'
        return None

    def allowed(self,g):
        if not self.p('restrict_arena'):
            return np.ones(g.data.shape,dtype=bool)
        # Align the map frame to the known launch pose (must start at launch).
        ax,ay,angle=self.anchor
        yy,xx=np.indices(g.data.shape)
        dx=(xx+.5)*g.resolution; dy=(yy+.5)*g.resolution
        c,s=math.cos(g.yaw),math.sin(g.yaw)
        mx=g.origin[0]+c*dx-s*dy-ax
        my=g.origin[1]+s*dx+c*dy-ay
        c,s=math.cos(angle),math.sin(angle)
        wx=-7.0+c*mx-s*my
        wy=-8.0+s*mx+c*my
        return ((wx>=-7.55)&(wx<=7.55)&(wy>=-8.55)&(wy<=7.55)
                & ((wy>=-7.54)|((wx>=-7.54)&(wx<=-6.46))))

    def planning_grid(self,x,y,yaw):
        # Transient scan hits augment the SLAM map without changing SLAM itself.
        g=Grid(self.map.data.copy(),self.map.resolution,self.map.origin,self.map.yaw)
        scan=self.scan
        r=np.asarray(scan.ranges,dtype=float)
        a=scan.angle_min+np.arange(len(r))*scan.angle_increment+yaw
        valid=np.isfinite(r)&(r>=scan.range_min)&(r<scan.range_max)
        for px,py in zip(x+r[valid]*np.cos(a[valid]),y+r[valid]*np.sin(a[valid])):
            cell=g.cell(px,py)
            if g.contains(cell):
                g.data[cell]=100
        return g

    def publish_route(self):
        m=Path(); m.header.frame_id='map'; m.header.stamp=self.get_clock().now().to_msg()
        for x,y in self.path:
            p=PoseStamped(); p.header=m.header
            p.pose.position.x=x; p.pose.position.y=y; p.pose.orientation.w=1.
            m.poses.append(p)
        self.paths.publish(m)
        if self.goal is not None:
            p=PoseStamped(); p.header=m.header
            p.pose.position.x,p.pose.position.y=self.goal; p.pose.orientation.w=1.
            self.goals.publish(p)

    def reject(self,now):
        if self.goal is not None and self.p('mode')=='explore':
            self.banned.append((self.goal,now+15.))
        self.path=[]; self.goal=None; self.last_plan=0.
        self.blocked_since=None; self.progress_pose=None

    def plan(self,x,y,yaw,now):
        g=self.planning_grid(x,y,yaw)
        allowed=self.allowed(g)
        safe,dist=clearance(g,self.p('radius'),allowed)
        start=g.cell(x,y)
        self.last_plan=now
        if not g.contains(start) or not safe[start]:
            self.path=[]; self.publish_route()
            self.stop('HOLD: current footprint not in known safe free space'); return False
        self.banned=[b for b in self.banned if b[1]>now]
        # Keep existing route if the entire remaining polyline is still safe.
        cells=[start]+[g.cell(*p) for p in self.path]
        if self.p('planner')=='astar' and self.path and all(g.contains(p) and safe[p] for p in cells) and all(line_safe(safe,a,b) for a,b in zip(cells,cells[1:])):
            return True
        self.path=[]
        mode=self.p('mode')
        if mode=='goal':
            if self.manual_goal is None:
                self.stop('HOLD: send /goal_pose in map frame'); self.publish_route(); return False
            self.goal=self.manual_goal
        elif mode=='explore':
            if self.goal is not None:
                goal_cell=g.cell(*self.goal)
                if not g.contains(goal_cell) or not safe[goal_cell]:
                    self.reject(now)
            if self.goal is None:
                goal_cell=frontier_goal(g,safe,start,[b[0] for b in self.banned],allowed)
                if goal_cell is None:
                    self.stop('HOLD: no reachable frontier (may be complete or blocked)')
                    self.publish_route(); return False
                self.goal=g.xy(goal_cell)
        else:
            self.stop('ERROR: mode must be explore or goal'); return False
        dest=g.cell(*self.goal)
        if self.p('planner')=='dstar_lite':
            # Map resizing/reanchoring or a different exploration goal invalidates cached indices.
            key=(g.data.shape,g.resolution,g.origin,g.yaw,dest)
            if self.search is None or key!=self.search_key:
                self.search=DStarLite(safe,start,dest); self.search_key=key
            else:
                self.search.repair(safe,start)
            route=self.search.compute()
        elif self.p('planner')=='astar':
            route=astar(safe,start,dest,dist,g.resolution)
        else:
            self.stop('ERROR: planner must be astar or dstar_lite'); return False
        if not route:
            self.reject(now); self.stop('HOLD: no safe route to goal'); self.publish_route(); return False
        if len(route)==1:
            self.reject(now)
            if mode=='goal': self.manual_goal=None
            self.stop('Goal reached'); self.publish_route(); return False
        self.path=[g.xy(p) for p in smooth(safe,route)[1:]]
        if self.progress_pose is None:
            self.progress_pose=(x,y); self.last_progress=now
        self.publish_route()
        self.report('TRACKING: planned safe route')
        return True

    def tick(self):
        try:
            self.control()
        except Exception as e:
            self.stop(f'HOLD: {e}')
            self.path=[]

    def control(self):
        if self.shutdown_requested:
            self.finish_shutdown()
            return
        now=time.monotonic()
        if not self.p('enabled'):
            self.path=[]; self.goal=None; self.stop('DISABLED'); return
        stale=self.stale_input(now)
        if stale:
            self.stop(stale); self.path=[]; return
        if self.scan.header.frame_id not in ('airmouse_drone/base_link/lidar_2d','base_link','lidar_2d'):
            self.stop('HOLD: unexpected LiDAR frame; verify mounting TF'); return
        if len(self.scan.ranges)<2 or not math.isfinite(self.scan.angle_increment) or not math.isfinite(self.scan.angle_min) or self.scan.angle_increment == 0:
            self.stop('HOLD: invalid LiDAR metadata'); return
        x,y,yaw=self.pose()
        if self.anchor is None:
            self.anchor=(x,y,math.pi/2-yaw)
        if self.progress_pose and math.hypot(x-self.progress_pose[0],y-self.progress_pose[1])>.08:
            self.progress_pose=(x,y); self.last_progress=now
        if self.path and now-self.last_progress>5:
            self.reject(now); self.stop('HOLD: stalled, replanning'); return
        if self.path and math.hypot(x-self.path[0][0],y-self.path[0][1])<.045:
            self.path.pop(0)
            if not self.path:
                self.reject(now)
                if self.p('mode')=='goal': self.manual_goal=None
                self.stop('Goal reached'); self.publish_route(); return
        if not self.path and now-self.last_plan<.65:
            self.cmd.publish(Twist()); return
        if not self.path or now-self.last_plan>.65:
            self.cmd.publish(Twist())  # Never leave a nonzero command active during synchronous planning.
            if not self.plan(x,y,yaw,now):
                return
            x,y,yaw=self.pose()
            stale=self.stale_input()
            if stale:
                self.stop(stale); self.path=[]; return
        tx,ty=self.path[0]
        vx,vy=body_velocity(tx-x,ty-y,yaw,self.p('max_speed'))
        vx,vy,blocked=guard_velocity(vx,vy,self.scan.ranges,self.scan.angle_min,
                                   self.scan.angle_increment,self.scan.range_min,self.scan.range_max,
                                   self.p('radius'))
        if blocked:
            self.stop('HOLD: LiDAR predicted collision; replanning')
            if self.blocked_since is None: self.blocked_since=now
            if now-self.blocked_since>1.5: self.reject(now)
            return
        self.blocked_since=None
        c=Twist()
        if self.p('command_frame')=='world':
            world_yaw=yaw+self.anchor[2]
            c.linear.x=math.cos(world_yaw)*vx-math.sin(world_yaw)*vy
            c.linear.y=math.sin(world_yaw)*vx+math.cos(world_yaw)*vy
        else:
            c.linear.x=vx; c.linear.y=vy
        # Gazebo model has gravity disabled; hold spawn altitude/yaw.
        c.linear.z=0.; c.angular.z=0.
        if self.shutdown_requested:
            self.stop('SHUTTING DOWN')
            return
        stale=self.stale_input()
        if stale:
            self.stop(stale); self.path=[]; return
        self.cmd.publish(c)
        self.report('TRACKING')

    def request_termination(self):
        self.shutdown_requested=True

    def finish_shutdown(self):
        if self.shutdown_complete:
            return
        try:
            self.cmd.publish(Twist())
        except Exception as e:
            self.get_logger().error(f'Failed to publish shutdown zero Twist: {e}')
            self.shutdown_complete=True
            return
        wait_for_ack=getattr(self.cmd,'wait_for_all_acked',None)
        if callable(wait_for_ack):
            try:
                if not wait_for_ack(Duration(seconds=.25)):
                    self.get_logger().warning('Timed out waiting for shutdown zero Twist acknowledgement')
            except Exception as e:
                self.get_logger().warning(f'Shutdown Twist acknowledgement unavailable: {e}')
        else:
            self.get_logger().warning('Publisher lacks acknowledgement support; shutdown delivery is unconfirmed')
        self.shutdown_complete=True


def main(args=None):
    rclpy.init(args=args)
    node=Navigator()
    previous_handlers={}
    def request_shutdown(signum,frame):
        if not node.shutdown_requested:
            node.request_termination()
            # Unwind an active control callback before it can issue another command.
            raise KeyboardInterrupt

    for sig in (signal.SIGINT,signal.SIGTERM):
        previous_handlers[sig]=signal.getsignal(sig)
        signal.signal(sig,request_shutdown)
    executor=SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.shutdown_complete:
            executor.spin_once(timeout_sec=.1)
    except KeyboardInterrupt:
        node.request_termination()
    finally:
        if rclpy.ok() and not node.shutdown_complete:
            node.request_termination()
            node.finish_shutdown()
        executor.remove_node(node)
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        for sig,handler in previous_handlers.items():
            signal.signal(sig,handler)
