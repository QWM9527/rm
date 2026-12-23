#!/usr/bin/env python3
"""Simulation-only tactical intent to bounded route/PURSUE adapter."""
import json,time,math
from std_msgs.msg import Bool,String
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
        self.frame='sim_lio_map'
        self.routes=json.loads(self.declare_parameter('routes_json','{}').value)
        for route in self.routes.values():
            if not route or len(route)%3 or not all(math.isfinite(x) for x in route):raise ValueError('Invalid route')
        self.pursue_arena=_parse_arena(self.declare_parameter('pursue_arena_json','[]').value)
        self.pursue_goal_update_m=float(self.declare_parameter('pursue_goal_update_m',.5).value)
        if self.pursue_goal_update_m<=0:raise ValueError('pursue_goal_update_m must be positive')
        self._route_loop=self.loop
        self.pursue_goal_xy=None;self.pursue_target_id=None;self._pursue_rearm=False
        self.error=None;self.task=None;self.received=0.;self.validity=0.;self.last_sequence=None;self.events=[]
        self.status_pub=self.create_publisher(String,'/sim/tactical_execution',10)
        self.create_subscription(TacticalIntent,'tactical/intent',self.intent,10)
        self.create_timer(.1,self.watch)
        self.create_timer(.1,self._pursue_rearm_tick)
    def _inside_arena(self,x,y):
        if not self.pursue_arena:return False
        inside=False
        for i in range(len(self.pursue_arena)):
            x1,y1=self.pursue_arena[i];x2,y2=self.pursue_arena[(i+1)%len(self.pursue_arena)]
            if (y1>y)!=(y2>y) and x<(x2-x1)*(y-y1)/(y2-y1)+x1:inside=not inside
        return inside
    def _start_pursue_goal(self,m):
        self.loop=False
        self.points=[float(m.target_x_m),float(m.target_y_m),0.0]
        self.index=0;self.retries=0
        self.pursue_goal_xy=(float(m.target_x_m),float(m.target_y_m))
        self.pursue_target_id=int(m.target_id)
        self._pursue_rearm=True
        self.control(Bool(data=True))
        if self.active:self._pursue_rearm=False
    def _pursue_rearm_tick(self):
        if self._pursue_rearm and self.task=='PURSUE' and not self.pending and self.goal_handle is None:
            self._pursue_rearm=False
            self.control(Bool(data=True))
    def _handle_pursue_intent(self,m):
        valid=math.isfinite(m.target_x_m) and math.isfinite(m.target_y_m)
        if not valid:
            self.stop();self.task='PURSUE';self.error='pursue_target_invalid';return
        if not self.pursue_arena:
            self.stop();self.task='PURSUE';self.error='pursue_arena_unconfigured';return
        if not self._inside_arena(float(m.target_x_m),float(m.target_y_m)):
            self.stop();self.task='PURSUE';self.error='pursue_target_outside_arena';return
        target=(float(m.target_x_m),float(m.target_y_m));target_id=int(m.target_id)
        if self.task!='PURSUE':
            self.stop();self.task='PURSUE';self.error=None
            self.events.append(dict(task=m.task,route='PURSUE',at=time.monotonic()))
            self._start_pursue_goal(m);return
        changed=(self.pursue_goal_xy is None or self.pursue_target_id!=target_id
                 or math.hypot(target[0]-self.pursue_goal_xy[0],target[1]-self.pursue_goal_xy[1])>self.pursue_goal_update_m)
        if changed:
            self.stop();self._start_pursue_goal(m)
        self.error=None
    def stop(self):
        self.pursue_goal_xy=None;self.pursue_target_id=None;self._pursue_rearm=False
        super().stop()
    def intent(self,m):
        age=(self.get_clock().now().nanoseconds-(m.header.stamp.sec*1000000000+m.header.stamp.nanosec))*1e-9
        if m.source_version!=1 or not math.isfinite(m.valid_for_s) or not 0<m.valid_for_s<=1 or not -.1<=age<m.valid_for_s:
            self.stop();return
        if self.last_sequence is not None and m.sequence<=self.last_sequence:return
        self.last_sequence=m.sequence;self.received=time.monotonic();self.validity=m.valid_for_s
        key=m.route_key if m.navigation_requested else None
        if m.task=='PURSUE' and m.navigation_requested:
            self._handle_pursue_intent(m);return
        self.loop=self._route_loop
        if key!=self.task:
            self.stop();self.task=key;self.error=None
            self.events.append(dict(task=m.task,route=key,at=time.monotonic()))
            if key in self.routes:
                self.points=self.routes[key];self.control(Bool(data=True))
            elif key is not None:
                self.error=f"unknown_route: {key}"
                self.get_logger().error(self.error)
    def watch(self):
        if self.received and time.monotonic()-self.received>self.validity:
            self.stop();self.task=None
        self.status_pub.publish(String(data=json.dumps(dict(error=self.error,route=self.task,index=self.index,active=self.active,pending=self.pending))))

def main():
    import rclpy
    rclpy.init();n=TacticalNavigation()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.stop();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
