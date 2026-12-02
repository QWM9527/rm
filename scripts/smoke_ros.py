"""In-process ROS/DDS smoke test; no hardware access."""
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rm_sentry_control.nodes import GuardNode, Mock

def main():
    rclpy.init();guard=GuardNode();mock=Mock();observer=Node('integration_test')
    executor=SingleThreadedExecutor()
    for node in (guard,mock,observer): executor.add_node(node)
    received=[]
    observer.create_subscription(Odometry,'chassis/feedback',lambda m:received.append(m),10)
    command=observer.create_publisher(Twist,'cmd_vel',10)
    estop=observer.create_publisher(Bool,'safety/estop',10)
    enable=observer.create_client(SetBool,'safety/enable')
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end: executor.spin_once(timeout_sec=.01)
    def arm():
        msg=Bool();msg.data=False;estop.publish(msg);spin(.1)
        req=SetBool.Request();req.data=True;future=enable.call_async(req)
        executor.spin_until_future_complete(future,timeout_sec=2.)
        assert future.result().success
    try:
        spin(.4);assert received and received[-1].twist.twist.linear.x==0
        arm()
        msg=Twist();msg.linear.x=.2
        for _ in range(30): command.publish(msg);spin(.02)
        assert received[-1].twist.twist.linear.x>.1
        spin(.5);assert received[-1].twist.twist.linear.x==0
        for _ in range(20): command.publish(msg);spin(.02)
        stop=Bool();stop.data=True;estop.publish(stop);spin(.1)
        assert received[-1].twist.twist.linear.x==0
        arm()
        executor.remove_node(mock)
        for _ in range(35): command.publish(msg);spin(.02)
        assert guard.policy.previous==(0.,0.,0.)
        print('PASS: ROS motion, stale command stop, estop, stale feedback stop')
    finally:
        executor.shutdown()
        for node in (observer,mock,guard):node.destroy_node()
        rclpy.shutdown()
if __name__=='__main__':main()
