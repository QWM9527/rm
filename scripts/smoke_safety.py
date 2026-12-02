"""ROS supervisor integration: missing inputs and telemetry loss fail closed."""
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from sentry_interfaces.msg import LocalizationStatus,TunnelState,ChassisHealth
from rm_sentry_control.nodes import Mock
from rm_sentry_control.supervisor import SafetySupervisor

def main():
    rclpy.init();supervisor=SafetySupervisor();mock=Mock();source=Node('test_health_source');executor=SingleThreadedExecutor()
    for n in (supervisor,mock,source):executor.add_node(n)
    pubs=[source.create_publisher(cls,topic,10) for cls,topic in [(LocalizationStatus,'localization/status'),(TunnelState,'sentry/tunnel_state'),(ChassisHealth,'chassis/health')]]
    estop=source.create_publisher(Bool,'safety/estop',10)
    reset=source.create_client(Trigger,'safety/reset')
    def spin(seconds,health=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            stamp=source.get_clock().now().to_msg()
            loc=LocalizationStatus();loc.header.stamp=stamp;loc.source_version=1;loc.tracking_ok=True;loc.quality=-1.
            fold=TunnelState();fold.header.stamp=stamp;fold.source_version=1;fold.unfolded=True;fold.interlock_ok=True;fold.passage_clear=True
            hw=ChassisHealth();hw.header.stamp=stamp;hw.source_version=1;hw.valid=True;hw.attitude_ok=True
            for pub,msg in zip(pubs,[loc,fold,hw]):
                if health or pub!=pubs[2]:pub.publish(msg)
            executor.spin_once(timeout_sec=.01)
    try:
        spin(.2);assert supervisor.fsm.state=='SAFE_STOP'
        b=Bool();b.data=False;estop.publish(b);spin(.1)
        future=reset.call_async(Trigger.Request());executor.spin_until_future_complete(future,timeout_sec=2.);spin(.1)
        assert supervisor.fsm.state=='NORMAL'
        spin(.7,health=False);assert supervisor.fsm.state=='SAFE_STOP'
        spin(.2);assert supervisor.fsm.state=='SAFE_STOP'
        print('PASS: supervisor startup lock, explicit reset, stale telemetry stop, no automatic restart')
    finally:
        executor.shutdown()
        for n in (supervisor,mock,source):n.destroy_node()
        rclpy.shutdown()
if __name__=='__main__':main()
