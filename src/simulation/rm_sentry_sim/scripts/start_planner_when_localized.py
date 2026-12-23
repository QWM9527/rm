#!/usr/bin/env python3
"""Start the simulation planner only after its localization TF is available."""
import time
import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from nav2_msgs.srv import ManageLifecycleNodes

class Starter(Node):
    def __init__(self):
        super().__init__('sim_planner_starter');self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.declare_parameter('manager_service','/lifecycle_manager_sim_planner/manage_nodes')
        self.manager_service=self.get_parameter('manager_service').value
        self.client=self.create_client(ManageLifecycleNodes,self.manager_service)
        self.finished=False;self.first=None;self.sent=False;self.create_timer(1.0,self.tick)
    def tick(self):
        if self.sent:return
        try:self.tf.lookup_transform('sim_lio_map','sim_lio_imu',Time())
        except TransformException:self.first=None;return
        if self.first is None:self.first=time.monotonic();return
        if time.monotonic()-self.first<2.0 or not self.client.service_is_ready():return
        self.sent=True;req=ManageLifecycleNodes.Request();req.command=ManageLifecycleNodes.Request.STARTUP
        future=self.client.call_async(req);future.add_done_callback(self.done)
    def done(self,future):
        try:
            if future.result().success:self.get_logger().info(f'Simulation lifecycle startup for {self.manager_service} completed after localization TF became available')
            else:self.get_logger().error(f'Simulation lifecycle startup for {self.manager_service} failed; inspect lifecycle logs')
        except Exception as exc:self.get_logger().error(f'Lifecycle startup service {self.manager_service} failed: {exc}')
        finally:self.finished=True

def main():
    rclpy.init();n=Starter()
    try:
        while rclpy.ok() and not n.finished:
            rclpy.spin_once(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
