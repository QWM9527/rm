#!/usr/bin/env python3
"""Simulation-only tactical intent to bounded route adapter."""
import json,time,math
from rclpy.node import Node
from std_msgs.msg import Bool,String
from sentry_interfaces.msg import TacticalIntent
from rm_sentry_control.patrol import Patrol

class TacticalNavigation(Patrol):
    def __init__(self):
        super().__init__()
        self.frame='sim_lio_map'
        self.routes=json.loads(self.declare_parameter('routes_json','{}').value)
        for route in self.routes.values():
            if not route or len(route)%3 or not all(math.isfinite(x) for x in route):raise ValueError('Invalid route')
        self.error=None;self.task=None;self.received=0.;self.validity=0.;self.last_sequence=None;self.events=[]
        self.status_pub=self.create_publisher(String,'/sim/tactical_execution',10)
        self.create_subscription(TacticalIntent,'tactical/intent',self.intent,10)
        self.create_timer(.1,self.watch)
    def intent(self,m):
        age=(self.get_clock().now().nanoseconds-(m.header.stamp.sec*1000000000+m.header.stamp.nanosec))*1e-9
        if m.source_version!=1 or not math.isfinite(m.valid_for_s) or not 0<m.valid_for_s<=1 or not -.1<=age<m.valid_for_s:
            self.stop();return
        if self.last_sequence is not None and m.sequence<=self.last_sequence:return
        self.last_sequence=m.sequence;self.received=time.monotonic();self.validity=m.valid_for_s
        key=m.route_key if m.navigation_requested else None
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
