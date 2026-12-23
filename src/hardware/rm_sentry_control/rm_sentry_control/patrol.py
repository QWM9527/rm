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
        self.frame=self.declare_parameter('global_frame','map').value
        self.timeout=self.declare_parameter('goal_timeout',60.).value
        self.max_retries=self.declare_parameter('max_retries',2).value
        self.loop=bool(self.declare_parameter('loop',False).value)
        self.patrol_restart_delay_s=float(self.declare_parameter('patrol_restart_delay_s',.5).value)
        if not math.isfinite(self.timeout) or self.timeout<=0:
            raise ValueError('goal_timeout must be finite and positive')
        if not math.isfinite(self.patrol_restart_delay_s) or self.patrol_restart_delay_s<0: raise ValueError('patrol_restart_delay_s must be non-negative')
        self.restart_at=None
        self.client=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.cancel_future=None;self.active=False;self.goal_handle=None;self.pending=False;self.index=0;self.retries=0;self.epoch=0
        self.create_subscription(Bool,'mission/run',self.control,10)
        self.create_subscription(Bool,'safety/estop',self.estop,10)
        self.create_subscription(SafetyStatus,'safety/status',self.safety,10)
        self.create_timer(0.2,self.tick)
    def safety(self,msg):
        if msg.source_version!=1 or msg.state!='NORMAL' or not msg.motion_permitted:self.stop()
    def estop(self,msg):
        if msg.data: self.stop()
    def stop(self):
        self.restart_at=None;self.active=False;self.epoch+=1
        if self.goal_handle:
            self.goal_handle.cancel_goal_async();self.cancel_future=self.goal_handle.get_result_async()
        self.goal_handle=None
    def control(self,msg):
        if not msg.data: self.stop()
        elif not self.pending and not self.goal_handle:
            self.restart_at=None;self.active=True;self.index=0;self.retries=0
    def tick(self):
        if self.restart_at is not None:
            if time.monotonic()<self.restart_at:return
            self.restart_at=None;self.active=True
        if self.cancel_future is not None:
            if not self.cancel_future.done():return
            self.cancel_future=None
        if self.goal_handle and time.monotonic()-self.started>self.timeout:
            self.get_logger().error('goal timeout; mission stopped');self.stop()
        if not self.active or self.pending or self.goal_handle or not self.client.server_is_ready(): return
        i=self.index*3;x,y,yaw=self.points[i:i+3]
        goal=NavigateToPose.Goal();goal.pose.header.frame_id=self.frame;goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x=x;goal.pose.pose.position.y=y
        goal.pose.pose.orientation.z=math.sin(yaw/2);goal.pose.pose.orientation.w=math.cos(yaw/2)
        self.get_logger().info(f'Waypoint {self.index+1}/{len(self.points)//3}: ({x:.2f}, {y:.2f})')
        epoch=self.epoch;self.pending=True
        self.client.send_goal_async(goal).add_done_callback(lambda f:self.accept(f,epoch))
    def accept(self,f,epoch):
        self.pending=False
        try: handle=f.result()
        except Exception as e:
            self.get_logger().error(str(e));self.stop();return
        if epoch!=self.epoch or not self.active:
            if handle.accepted:
                handle.cancel_goal_async();self.cancel_future=handle.get_result_async()
            return
        if not handle.accepted: self.failure();return
        self.goal_handle=handle;self.started=time.monotonic()
        handle.get_result_async().add_done_callback(lambda f:self.done(f,epoch))
    def failure(self):
        self.retries+=1
        if self.retries>self.max_retries: self.stop()
    def done(self,f,epoch):
        if epoch!=self.epoch: return
        self.goal_handle=None
        try: success=f.result().status==GoalStatus.STATUS_SUCCEEDED
        except Exception: success=False
        if success:
            self.retries=0;self.index+=1
            self.get_logger().info(f'Waypoint {self.index} succeeded')
            if self.index==len(self.points)//3:
                if self.loop:
                    self.index=0;self.retries=0
                    if self.patrol_restart_delay_s<=0:
                        self.active=True;self.get_logger().info('Mission completed; restarting patrol loop')
                    else:
                        self.active=False;self.restart_at=time.monotonic()+self.patrol_restart_delay_s
                        self.get_logger().info('Mission completed; scheduling patrol loop restart')
                else:
                    self.active=False;self.get_logger().info('Mission completed')
        else: self.failure()

def main():
    rclpy.init();node=Patrol()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.stop();node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
