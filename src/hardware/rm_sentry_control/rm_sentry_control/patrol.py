"""Sequential Nav2 action client, with timeout, cancel and bounded retries."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool
from sentry_interfaces.msg import SafetyStatus
from action_msgs.msg import GoalStatus

class Patrol(Node):
    def __init__(self):
        super().__init__('patrol')
        self.points=self.declare_parameter('waypoints',[0.,0.,0.]).value
        if len(self.points)%3 or not all(math.isfinite(x) for x in self.points): raise ValueError('waypoints must contain x,y,yaw triples')
        self.timeout=self.declare_parameter('goal_timeout',60.).value
        self.max_retries=self.declare_parameter('max_retries',2).value
        self.client=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.active=False;self.handle=None;self.pending=False;self.index=0;self.retries=0;self.epoch=0
        self.create_subscription(Bool,'mission/run',self.control,10)
        self.create_subscription(Bool,'safety/estop',self.estop,10)
        self.create_subscription(SafetyStatus,'safety/status',self.safety,10)
        self.create_timer(0.2,self.tick)
    def safety(self,msg):
        if msg.source_version!=1 or msg.state!='NORMAL' or not msg.motion_permitted:self.stop()
    def estop(self,msg):
        if msg.data: self.stop()
    def stop(self):
        self.active=False;self.epoch+=1
        if self.handle: self.handle.cancel_goal_async()
        self.handle=None
    def control(self,msg):
        if not msg.data: self.stop()
        elif not self.pending and not self.handle:
            self.active=True;self.index=0;self.retries=0
    def tick(self):
        if self.handle and time.monotonic()-self.started>self.timeout:
            self.get_logger().error('goal timeout; mission stopped');self.stop()
        if not self.active or self.pending or self.handle or not self.client.server_is_ready(): return
        i=self.index*3;x,y,yaw=self.points[i:i+3]
        goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x=x;goal.pose.pose.position.y=y
        goal.pose.pose.orientation.z=math.sin(yaw/2);goal.pose.pose.orientation.w=math.cos(yaw/2)
        epoch=self.epoch;self.pending=True
        self.client.send_goal_async(goal).add_done_callback(lambda f:self.accept(f,epoch))
    def accept(self,f,epoch):
        self.pending=False
        try: handle=f.result()
        except Exception as e:
            self.get_logger().error(str(e));self.stop();return
        if epoch!=self.epoch or not self.active:
            if handle.accepted: handle.cancel_goal_async()
            return
        if not handle.accepted: self.failure();return
        self.handle=handle;self.started=time.monotonic()
        handle.get_result_async().add_done_callback(lambda f:self.done(f,epoch))
    def failure(self):
        self.retries+=1
        if self.retries>self.max_retries: self.stop()
    def done(self,f,epoch):
        if epoch!=self.epoch: return
        self.handle=None
        try: success=f.result().status==GoalStatus.STATUS_SUCCEEDED
        except Exception: success=False
        if success:
            self.retries=0;self.index+=1
            if self.index==len(self.points)//3: self.active=False
        else: self.failure()

def main():
    rclpy.init();node=Patrol()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.stop();node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
