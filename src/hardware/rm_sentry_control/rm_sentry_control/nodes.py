import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster, Buffer, TransformListener, TransformException
from .core import Guard, Decoder, encode
from .safety import OmniGeometry
from sentry_interfaces.msg import SafetyStatus

def values(msg): return (msg.linear.x,msg.linear.y,msg.angular.z)
def twist(v):
    m=Twist();m.linear.x,m.linear.y,m.angular.z=v;return m

class GuardNode(Node):
    def __init__(self):
        super().__init__('chassis_guard')
        limits={k:self.declare_parameter(k,v).value for k,v in dict(timeout=0.3,feedback_timeout=0.5,max_v=0.5,max_w=0.8,accel=0.5,angular_accel=0.8).items()}
        self.policy=Guard(**limits)
        self.require_safety=self.declare_parameter('require_safety',False).value
        self.safety_at=float('-inf');self.safety_ok=False;self.safety_state='SAFE_STOP'
        self.create_subscription(SafetyStatus,'safety/status',self.safety,10)
        self.geometry=None
        if self.declare_parameter('geometry_confirmed',False).value:
            params=[self.declare_parameter(k,[0.,0.,0.,0.]).value for k in ('wheel_x','wheel_y','wheel_angles','wheel_radii','gear_ratios')]
            self.geometry=OmniGeometry(*params,self.declare_parameter('max_motor_rad_s',0.).value)
        if self.declare_parameter('require_geometry',False).value and self.geometry is None:
            raise RuntimeError('Measured wheel geometry must be confirmed for real hardware')
        self.pub=self.create_publisher(Twist,'chassis/cmd_vel',10)
        self.create_subscription(Twist,'cmd_vel',lambda m:self.policy.command_update(values(m),time.monotonic()),10)
        self.create_subscription(Odometry,'chassis/feedback',self.feedback,10)
        self.create_subscription(Bool,'safety/estop',self.stop,10)
        self.create_service(SetBool,'safety/enable',self.enable)
        self.require_localization=self.declare_parameter('require_localization',False).value
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.last=time.monotonic()
        self.create_timer(0.02,self.tick)
    def safety(self,m):
        self.safety_at=time.monotonic();self.safety_ok=m.source_version==1 and m.motion_permitted;self.safety_state=m.state
    def feedback(self,m):
        if all(math.isfinite(v) for v in values(m.twist.twist)):
            self.policy.feedback_at=time.monotonic()
    def stop(self,m):
        self.policy.estop=m.data
        if m.data:
            self.policy.enabled=False
            self.policy.command_at=float('-inf')
    def enable(self,req,res):
        ready=not self.policy.estop and time.monotonic()-self.policy.feedback_at<self.policy.feedback_timeout
        self.policy.enabled=bool(req.data and ready)
        self.policy.command_at=float('-inf')
        res.success=not req.data or ready
        res.message='enabled' if self.policy.enabled else 'disabled; release estop and verify feedback'
        return res
    def tick(self):
        now=time.monotonic()
        valid=True
        if self.require_localization:
            try:
                t=self.buffer.lookup_transform('map','base_link',rclpy.time.Time())
                age=(self.get_clock().now()-rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds/1e9
                valid=0 <= age < 0.5
            except TransformException: valid=False
        if self.require_safety:
            valid=valid and self.safety_ok and now-self.safety_at<.3
        output=self.policy.sample(now,now-self.last) if valid else (0.,0.,0.)
        if self.require_safety and self.safety_state!='NORMAL':
            speed=math.hypot(*output[:2]);factor=min(1.,.15/max(speed,1e-9))
            output=(output[0]*factor,output[1]*factor,max(-.2,min(.2,output[2])))
        if self.geometry:output=self.geometry.constrain(output)
        if not valid:
            self.policy.enabled=False;self.policy.previous=(0.,0.,0.)
        self.pub.publish(twist(output));self.last=now

class Mock(Node):
    def __init__(self):
        super().__init__('mock_chassis')
        self.v=(0.,0.,0.);self.at=float('-inf');self.x=self.y=self.yaw=0.
        self.pub=self.create_publisher(Odometry,'chassis/feedback',10)
        self.odom=self.create_publisher(Odometry,'odometry',10)
        self.tf=TransformBroadcaster(self)
        self.publish_tf=self.declare_parameter('publish_tf',True).value
        self.create_subscription(Twist,'chassis/cmd_vel',self.command,10)
        self.last=time.monotonic();self.create_timer(0.02,self.tick)
    def command(self,m): self.v=values(m);self.at=time.monotonic()
    def tick(self):
        now=time.monotonic();dt=min(now-self.last,0.1);self.last=now
        x,y,w=self.v if now-self.at<0.3 else (0.,0.,0.)
        self.x+=(x*math.cos(self.yaw)-y*math.sin(self.yaw))*dt
        self.y+=(x*math.sin(self.yaw)+y*math.cos(self.yaw))*dt;self.yaw+=w*dt
        m=Odometry();m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id='odom';m.child_frame_id='base_link'
        m.pose.pose.position.x=self.x;m.pose.pose.position.y=self.y
        m.pose.pose.orientation.z=math.sin(self.yaw/2);m.pose.pose.orientation.w=math.cos(self.yaw/2)
        m.twist.twist=twist((x,y,w));self.pub.publish(m);self.odom.publish(m)
        if self.publish_tf:
            t=TransformStamped();t.header=m.header;t.child_frame_id=m.child_frame_id;t.transform.translation.x=self.x;t.transform.translation.y=self.y;t.transform.rotation=m.pose.pose.orientation;self.tf.sendTransform(t)

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        if not self.declare_parameter('protocol_confirmed',False).value:
            raise RuntimeError('Confirm MCU protocol v1 and MCU 300ms watchdog before enabling serial')
        import serial
        self.port=serial.Serial(self.declare_parameter('port','/dev/ttyACM0').value,self.declare_parameter('baud',115200).value,timeout=0,write_timeout=0.02)
        self.decoder=Decoder();self.seq=0;self.v=(0.,0.,0.);self.at=float('-inf')
        self.pub=self.create_publisher(Odometry,'chassis/feedback',10)
        self.create_subscription(Twist,'chassis/cmd_vel',self.command,10)
        self.create_timer(0.02,self.tick)
    def command(self,m): self.v=values(m);self.at=time.monotonic()
    def tick(self):
        self.port.write(encode(1,self.seq,self.v if time.monotonic()-self.at<0.3 else (0.,0.,0.)));self.seq+=1
        for kind,seq,v in self.decoder.feed(self.port.read(min(self.port.in_waiting,4096))):
            if kind==2:
                m=Odometry();m.header.stamp=self.get_clock().now().to_msg();m.child_frame_id='base_link';m.twist.twist=twist(v);self.pub.publish(m)
    def destroy_node(self):
        if hasattr(self,'port') and self.port.is_open:
            try: self.port.write(encode(1,self.seq,(0.,0.,0.)))
            finally: self.port.close()
        return super().destroy_node()

def run(cls):
    rclpy.init();node=None
    try: node=cls();rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
def guard_main(): run(GuardNode)
def mock_main(): run(Mock)
def serial_main(): run(SerialBridge)
