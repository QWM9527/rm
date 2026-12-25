import time
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from std_msgs.msg import Bool, String
from .fr_status import fr_ready
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from sentry_interfaces.msg import LocalizationStatus,TunnelState,SafetyStatus,ChassisHealth
from .safety import TunnelFSM
from .nodes import run

class LocalizationMonitor(Node):
    def __init__(self):
        super().__init__('localization_monitor')
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.pub=self.create_publisher(LocalizationStatus,'localization/status',10)
        self.fr_status = ''
        self.fr_at = -math.inf
        self.create_subscription(String, '/fr_slam/relocalization/status', self.observe_fr, 1)
        self.create_timer(.1,self.tick)

    def observe_fr(self, msg):
        self.fr_status = msg.data
        self.fr_at = time.monotonic()

    def tick(self):
        m=LocalizationStatus();m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id='map';m.source_version=1;m.quality=-1.
        try:
            t=self.buffer.lookup_transform('map','base_link',Time())
            age=(self.get_clock().now()-Time.from_msg(t.header.stamp)).nanoseconds/1e9
            m.tracking_ok=0<=age<.5;m.reason='TF current' if m.tracking_ok else 'stale TF'
        except TransformException:
            m.tracking_ok=False;m.reason='missing map-to-base_link TF'
        ready = fr_ready(self.fr_status, time.monotonic() - self.fr_at)
        m.relocalizing = not ready
        m.tracking_ok = m.tracking_ok and ready
        if not ready:
            m.reason = 'FR status stale or not ready: ' + self.fr_status[:180]
        self.pub.publish(m)

class SafetySupervisor(Node):
    def __init__(self):
        super().__init__('safety_supervisor')
        self.fsm=TunnelFSM(self.declare_parameter('stage_timeout',10.).value,self.declare_parameter('moving_fold',True).value)
        self.data={};self.estop=True;self.request=False;self.aligned=False;self.exit_seen=False;self.reset_requested=False
        self.pub=self.create_publisher(SafetyStatus,'safety/status',10)
        for topic,cls in [('localization/status',LocalizationStatus),('sentry/tunnel_state',TunnelState),('chassis/health',ChassisHealth),('chassis/feedback',Odometry)]:
            self.create_subscription(cls,topic,lambda m,t=topic:self.observe(t,m),10)
        self.create_subscription(Bool,'safety/estop',lambda m:setattr(self,'estop',m.data),10)
        for topic,field in [('tunnel/request','request'),('tunnel/aligned','aligned'),('tunnel/exit_seen','exit_seen'),('tunnel/fold_entry_safe','entry_safe')]:
            self.create_subscription(Bool,topic,lambda m,f=field:self.observe(f,m),10)
        self.create_service(Trigger,'safety/reset',self.reset)
        self.create_timer(.02,self.tick)
    def observe(self,key,m):
        if hasattr(m,'header'):
            age=(self.get_clock().now()-Time.from_msg(m.header.stamp)).nanoseconds/1e9
            if not 0<=age<.5:return
        self.data[key]=(m,time.monotonic())
    def reset(self,req,res):
        self.reset_requested=True;res.success=True;res.message='reset requested; requires fresh healthy inputs and unfolded feedback';return res
    def fresh(self,key,now):
        pair=self.data.get(key)
        return pair[0] if pair and now-pair[1]<.5 else None
    def tick(self):
        now=time.monotonic();loc=self.fresh('localization/status',now);hw=self.fresh('chassis/health',now);fold=self.fresh('sentry/tunnel_state',now);odom=self.fresh('chassis/feedback',now)
        version_ok=all(m is not None and m.source_version==1 for m in (loc,hw,fold))
        healthy=bool(version_ok and not self.estop and loc.tracking_ok and not loc.relocalizing and hw.valid and hw.attitude_ok and not(hw.overcurrent or hw.overtemperature or hw.slipping) and not(fold.folded and fold.unfolded) and odom)
        v=odom.twist.twist if odom else None
        stopped=bool(v and all(math.isfinite(x) and abs(x)<.02 for x in (v.linear.x,v.linear.y,v.angular.z)))
        flag=lambda key:bool(self.fresh(key,now) and self.fresh(key,now).data)
        slow=bool(v and all(math.isfinite(x) for x in (v.linear.x,v.linear.y,v.angular.z)) and math.hypot(v.linear.x,v.linear.y)<=.15 and abs(v.angular.z)<=.2)
        if self.fsm.state=='FOLD_WHILE_MOVING' and not slow:healthy=False
        before=self.fsm.state
        self.fsm.step(now,healthy,flag('request'),flag('aligned'),stopped,bool(fold and fold.folded),bool(fold and fold.unfolded),bool(fold and fold.passage_clear),flag('exit_seen'),bool(fold and fold.interlock_ok),fold.fault_code if fold else 1,self.reset_requested,entry_safe=flag('entry_safe') and slow)
        if before=='NORMAL' and self.fsm.state=='APPROACH_TUNNEL':self.data.pop('request',None)
        self.reset_requested=False
        m=SafetyStatus();m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id='base_link';m.source_version=1;m.state=self.fsm.state;m.motion_permitted=self.fsm.motion_permitted;m.fire_permitted=self.fsm.state=='NORMAL' and healthy
        m.fold_requested=self.fsm.fold_requested;m.unfold_requested=self.fsm.unfold_requested;m.reason=self.fsm.reason;self.pub.publish(m)

def localization_main():run(LocalizationMonitor)
def safety_main():run(SafetySupervisor)
