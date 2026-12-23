#!/usr/bin/env python3
"""Simulation-only tactical intent to bounded route/PURSUE adapter."""
import json,time,math
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time
from std_msgs.msg import Bool,String
from tf2_ros import Buffer,TransformException,TransformListener
from sentry_interfaces.msg import TacticalIntent
from rm_sentry_control.patrol import Patrol

def _parse_arena(raw):
    arena=json.loads(raw)
    if not arena:return []
    if not isinstance(arena,list) or len(arena)<3:raise ValueError('pursue_arena_json must be a polygon with at least 3 [x,y] points')
    points=[]
    for item in arena:
        if not isinstance(item,(list,tuple)) or len(item)!=2:raise ValueError('pursue_arena_json points must be [x,y]')
        x,y=float(item[0]),float(item[1])
        if not (math.isfinite(x) and math.isfinite(y)):raise ValueError('pursue_arena_json points must be finite')
        points.append((x,y))
    return points

class TacticalNavigation(Patrol):
    def __init__(self):
        super().__init__()
        self._estopped=False
        self._await_safety=False
        self.frame='sim_lio_map'
        self.routes=json.loads(self.declare_parameter('routes_json','{}').value)
        for route in self.routes.values():
            if not route or len(route)%3 or not all(math.isfinite(x) for x in route):raise ValueError('Invalid route')
        self.pursue_arena=_parse_arena(self.declare_parameter('pursue_arena_json','[]').value)
        self.pursue_goal_update_m=float(self.declare_parameter('pursue_goal_update_m',.5).value)
        if not math.isfinite(self.pursue_goal_update_m) or self.pursue_goal_update_m<=0:raise ValueError('pursue_goal_update_m must be positive')
        self.pursue_costmap_required=bool(self.declare_parameter('pursue_costmap_required',True).value)
        self.pursue_costmap_timeout_s=float(self.declare_parameter('pursue_costmap_timeout_s',1.0).value)
        if not math.isfinite(self.pursue_costmap_timeout_s) or self.pursue_costmap_timeout_s<=0:raise ValueError('pursue_costmap_timeout_s must be positive')
        self.pursue_robot_frame=str(self.declare_parameter('pursue_robot_frame','sim_lio_imu').value)
        self.pursue_stop_distance_m=float(self.declare_parameter('pursue_stop_distance_m',1.0).value)
        if not self.pursue_robot_frame:raise ValueError('pursue_robot_frame must be non-empty')
        if not math.isfinite(self.pursue_stop_distance_m) or self.pursue_stop_distance_m<0:raise ValueError('pursue_stop_distance_m must be non-negative')
        self._costmap=None
        self.create_subscription(OccupancyGrid,self.declare_parameter('pursue_costmap_topic','global_costmap/costmap').value,self._on_costmap,10)
        self._route_loop=self.loop
        self.pursue_goal_xy=None;self.pursue_target_id=None;self._rearm=False
        self.error=None;self.task=None;self.deadline=None;self.ros_deadline_ns=None;self.last_sequence=None;self.events=[]
        self.status_pub=self.create_publisher(String,'/sim/tactical_execution',10)
        self.create_subscription(TacticalIntent,'tactical/intent',self.intent,10)
        self.create_timer(.1,self.watch)
        self.create_timer(.1,self._rearm_tick)
    def _on_costmap(self,msg):
        self._costmap=msg
    def _costmap_ok(self,x,y):
        if not self.pursue_costmap_required:return True,None
        msg=self._costmap
        if msg is None:return False,'pursue_costmap_unavailable'
        stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)*1e-9
        if not 0.<=age<=self.pursue_costmap_timeout_s:return False,'pursue_costmap_stale'
        if msg.header.frame_id!=self.frame:return False,'costmap_frame_mismatch'
        info=msg.info
        origin=info.origin.position
        q=info.origin.orientation
        if (not all(map(math.isfinite,(x,y,origin.x,origin.y,info.resolution,q.w)))
                or info.resolution<=0 or not info.width or not info.height
                or len(msg.data)!=info.width*info.height
                or (q.x,q.y,q.z)!=(0.,0.,0.) or abs(abs(q.w)-1.)>1e-6):
            return False,'pursue_costmap_invalid'
        u=(x-origin.x)/info.resolution
        v=(y-origin.y)/info.resolution
        if not math.isfinite(u) or not math.isfinite(v):
            return False,'pursue_costmap_invalid'
        mx,my=math.floor(u),math.floor(v)
        if not (0<=mx<info.width and 0<=my<info.height):return False,'pursue_target_outside_costmap'
        value=int(msg.data[my*info.width+mx])
        if value<0:return False,'pursue_target_unknown'
        if value!=0:return False,'pursue_target_occupied'
        return True,None
    def _pursue_robot_pose(self):
        buffer=getattr(self,'tf_buffer',None)
        if buffer is None:
            buffer=getattr(self,'_pursue_tf_buffer',None)
            if buffer is None:
                self._pursue_tf_buffer=Buffer()
                self._pursue_tf_listener=TransformListener(self._pursue_tf_buffer,self)
                buffer=self._pursue_tf_buffer
        try:
            t=buffer.lookup_transform(self.frame,getattr(self,'base_frame',self.pursue_robot_frame),Time()).transform
            return float(t.translation.x),float(t.translation.y)
        except TransformException:
            return None
    def _pursue_goal(self,x,y):
        if not math.isfinite(self.pursue_stop_distance_m) or self.pursue_stop_distance_m<=0:return (x,y),None
        pose=self._pursue_robot_pose()
        if pose is None:return None,'pursue_pose_unavailable'
        dx=x-pose[0];dy=y-pose[1];dist=math.hypot(dx,dy)
        if dist<=self.pursue_stop_distance_m:return None,'pursue_stop_distance_reached'
        gx=x-dx/dist*self.pursue_stop_distance_m
        gy=y-dy/dist*self.pursue_stop_distance_m
        ok,reason=self._costmap_ok(gx,gy)
        if not ok:return None,reason
        return (gx,gy),None
    def _inside_arena(self,x,y):
        if not self.pursue_arena:return False
        inside=False
        for i in range(len(self.pursue_arena)):
            x1,y1=self.pursue_arena[i];x2,y2=self.pursue_arena[(i+1)%len(self.pursue_arena)]
            if (y1>y)!=(y2>y) and x<(x2-x1)*(y-y1)/(y2-y1)+x1:inside=not inside
        return inside
    def _start_pursue_goal(self,m,target,goal):
        self.loop=False
        self.points=[goal[0],goal[1],0.0]
        self.index=0;self.retries=0
        self.pursue_goal_xy=target
        self.pursue_target_id=int(m.target_id)
        self._start_route()

    def _start_route(self):
        # A late Nav2 acceptance must be cancelled before sending the next goal.
        self._rearm=self.pending
        if not self.pending:
            self.control(Bool(data=True))

    def _rearm_tick(self):
        if self._rearm and not self.pending and self.goal_handle is None and not self._expired():
            self._rearm=False
            self.control(Bool(data=True))

    def tick(self):
        if self._expired():
            self._invalidate('intent expired')
            return
        self._rearm_tick()
        super().tick()

    def _handle_pursue_intent(self,m):
        valid=math.isfinite(m.target_x_m) and math.isfinite(m.target_y_m)
        if not valid:
            self.stop();self.task='PURSUE';self.error='pursue_target_invalid';return
        if not self.pursue_arena:
            self.stop();self.task='PURSUE';self.error='pursue_arena_unconfigured';return
        if not self._inside_arena(float(m.target_x_m),float(m.target_y_m)):
            self.stop();self.task='PURSUE';self.error='pursue_target_outside_arena';return
        if m.header.frame_id!=self.frame:
            self.stop();self.task='PURSUE';self.error='target_frame_mismatch';return
        target=(float(m.target_x_m),float(m.target_y_m));target_id=int(m.target_id)
        costmap_ok,reason=self._costmap_ok(target[0],target[1])
        if not costmap_ok:
            self.stop();self.task='PURSUE';self.error=reason;return
        goal,reason=self._pursue_goal(target[0],target[1])
        if goal is None:
            self.stop();self.task='PURSUE';self.error=reason;return
        if self.task!='PURSUE':
            self.stop();self.task='PURSUE';self.error=None
            self.events.append(dict(task=m.task,route='PURSUE',at=time.monotonic()))
            self._start_pursue_goal(m,target,goal);return
        changed=(self.pursue_goal_xy is None or self.pursue_target_id!=target_id
                 or math.hypot(target[0]-self.pursue_goal_xy[0],target[1]-self.pursue_goal_xy[1])>self.pursue_goal_update_m)
        if changed:
            self.stop();self.error=None;self._start_pursue_goal(m,target,goal)
        self.error=None
    def stop(self):
        self.pursue_goal_xy=None;self.pursue_target_id=None;self._rearm=False
        super().stop()
    def _invalidate(self,reason):
        self.stop()
        self.task=None
        self.deadline=None
        self.ros_deadline_ns=None
        self.error=reason

    def _expired(self):
        return self.deadline is not None and (
            time.monotonic()>=self.deadline or
            self.get_clock().now().nanoseconds>=self.ros_deadline_ns)

    def _accept_intent(self,m):
        received=time.monotonic()
        stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)*1e-9
        if m.source_version!=1 or not math.isfinite(m.valid_for_s) or not 0<m.valid_for_s<=1 or not -.1<=age<m.valid_for_s:
            self._invalidate('invalid intent')
            return False
        if self.last_sequence is not None and m.sequence<=self.last_sequence:
            return False
        self.last_sequence=m.sequence
        self.deadline=received+m.valid_for_s-max(0.,age)
        self.ros_deadline_ns=stamp+round(m.valid_for_s*1e9)
        return True

    def estop(self,msg):
        self._estopped=msg.data
        if msg.data:
            self._await_safety=True
            self._invalidate('emergency stop')

    def _safety_interlock(self,msg):
        if self._await_safety and not self._estopped and msg.source_version==1 and (
                msg.state=='NORMAL' and msg.motion_permitted):
            self._await_safety=False
            self.error=None
        return self._await_safety

    def safety(self,msg):
        if not self._safety_interlock(msg):
            super().safety(msg)

    def control(self,msg):
        if msg.data and (self._await_safety or self.task is None or self.error or self.deadline is None or self._expired()):return
        super().control(msg)

    def intent(self,m):
        if self._await_safety:return
        if not self._accept_intent(m):return
        self._dispatch(m)

    def _dispatch(self,m):
        key=m.route_key if m.navigation_requested else None
        if m.task=='PURSUE' and m.navigation_requested:
            self._handle_pursue_intent(m);return
        self.loop=self._route_loop
        if key!=self.task:
            self.stop();self.task=key;self.error=None
            self.events.append(dict(task=m.task,route=key,at=time.monotonic()))
            if key in self.routes:
                self.points=self.routes[key];self._start_route()
            elif key is not None:
                self.error=f"unknown_route: {key}"
                self.get_logger().error(self.error)
    def watch(self):
        if self._expired():
            self._invalidate('intent expired')
        self.status_pub.publish(String(data=json.dumps(dict(error=self.error,route=self.task,index=self.index,active=self.active,pending=self.pending))))

def main():
    import rclpy
    rclpy.init();n=TacticalNavigation()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.stop();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
