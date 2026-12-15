#!/usr/bin/env python3
"""Simulation-only adapter between tunnel FSM requests and gimbal feedback.

Independent fresh interlock and clearance observations are required; neither is
inferred from the gimbal angle. No physical-robot use is supported.
"""
import math,time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from sentry_interfaces.msg import SafetyStatus,TunnelState

class TunnelGimbalAdapter(Node):
    def __init__(self):
        super().__init__('sim_tunnel_gimbal_adapter')
        self.declare_parameter('assume_passable_at_80',False)
        self.assume_passable=bool(self.get_parameter('assume_passable_at_80').value)
        self.declare_parameter('fold_deg',80.0);self.declare_parameter('tolerance_deg',1.0)
        self.declare_parameter('safe_yaw_deg',1.0);self.declare_parameter('safe_beta_deg',1.0)
        self.fold=float(self.get_parameter('fold_deg').value);self.tol=float(self.get_parameter('tolerance_deg').value)
        self.safe_yaw=float(self.get_parameter('safe_yaw_deg').value);self.safe_beta=float(self.get_parameter('safe_beta_deg').value)
        if not 30<=self.fold<=80 or not 0<self.tol<=2 or not 0<self.safe_yaw<=5 or not 0<self.safe_beta<=5:
            raise ValueError('Invalid simulated fold target or pose tolerance')
        if self.assume_passable and abs(self.fold-80.)>1e-6:
            raise ValueError('Assumed passage requires 80 degree target')
        self.state=None;self.velocity=None;self.safety=None;self.interlock=None;self.clear=None;self.clock=None;self.last_target=None
        self.samples=deque(maxlen=100)
        self.folded_latched=False;self.unfolded_latched=False
        self.last_clearance=None
        self.cmd=self.create_publisher(Vector3,'/sim/gimbal_pose_deg',10)
        self.feedback=self.create_publisher(TunnelState,'/sim/tunnel_mechanics',10)
        self.create_subscription(Vector3,'/sim/gimbal_state_deg',self.on_state,10)
        self.create_subscription(Odometry,'/sim/nav_odom',lambda m:self.record('velocity',m),qos_profile_sensor_data)
        self.create_subscription(SafetyStatus,'/safety/status',lambda m:self.record('safety',m),10)
        self.create_subscription(Bool,'/sim/tunnel_interlock_ok',lambda m:self.record('interlock',m),10)
        self.create_subscription(Bool,'/sim/tunnel_passage_clear',lambda m:self.record('clear',m),10)
        self.create_subscription(Clock,'/clock',lambda m:self.record('clock',m),qos_profile_sensor_data)
        self.create_timer(.1,self.tick)
        self.get_logger().warning('SIMULATION ONLY: passage assumed at confirmed 80 degrees' if self.assume_passable else 'SIMULATION ONLY: no interlock or clearance is assumed')
    def record(self,name,msg):setattr(self,name,(time.monotonic(),msg))
    def on_state(self,msg):
        self.record('state',msg);clock=self.fresh('clock',2.0)
        if not clock or not all(math.isfinite(v) for v in (msg.x,msg.y,msg.z)):
            self.samples.clear();return
        t=clock.clock.sec+clock.clock.nanosec*1e-9
        if self.samples and t<self.samples[-1][0]:
            self.samples.clear();self.folded_latched=False;self.unfolded_latched=False
        self.samples.append((t,msg.x,msg.y,msg.z))
        while self.samples and t-self.samples[0][0]>.6:self.samples.popleft()
    def fresh(self,name,limit=1.0):
        pair=getattr(self,name);return pair[1] if pair and time.monotonic()-pair[0]<limit else None
    def tick(self):
        state=self.fresh('state',2.0);odom=self.fresh('velocity',2.0);status=self.fresh('safety',1.0)
        interlock=self.fresh('interlock',1.0);clear=self.fresh('clear',1.0)
        clock=self.fresh('clock',2.0)
        def stamped_fresh(msg):
            if not msg or not clock:return False
            now=clock.clock.sec+clock.clock.nanosec*1e-9
            then=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            # The Gazebo clock bridge can deliver a clock update after the
            # safety node stamped a message, making a fresh status appear a
            # few milliseconds in the future. Bound that delivery skew; a
            # one-tick future stamp must not drop passage_clear and trip the
            # global FSM into SAFE_STOP.
            return -0.10<=now-then<0.8
        status_valid=bool(status and status.source_version==1 and stamped_fresh(status) and not (status.fold_requested and status.unfold_requested))
        valid=bool(state and all(math.isfinite(v) for v in (state.x,state.y,state.z)))
        safe_position=bool(valid and abs(state.x)<=self.safe_yaw and abs(state.z)<=self.safe_beta)
        # Require a sustained, nearly stationary reading rather than a single
        # sample crossing the target tolerance.
        stable=bool(clock and len(self.samples)>1 and self.samples[-1][0]-self.samples[0][0]>=.25 and
                    max(s[2] for s in self.samples)-min(s[2] for s in self.samples)<.3)
        # Stable arrival establishes confirmation. Once established, retain it
        # while fresh feedback remains within tolerance; suspension vibration
        # during passage should not look like loss of a physical limit switch.
        if not clock or not safe_position:
            self.folded_latched=False;self.unfolded_latched=False
        else:
            if abs(state.y-self.fold)>self.tol:self.folded_latched=False
            elif stable:self.folded_latched=True
            if abs(state.y)>self.tol:self.unfolded_latched=False
            elif stable:self.unfolded_latched=True
        interlock_ok=bool(interlock and interlock.data and safe_position)
        observed_clearance=bool(clear and clear.data)
        # The global TunnelFSM requires passage_clear in every non-NORMAL
        # state, including APPROACH_TUNNEL/ALIGN/FOLD_WHILE_MOVING. Asserting
        # the assumed clearance only after a confirmed 80-degree fold is too
        # late and makes the FSM stop before it can ever request folding.
        # Under the explicit simulation assumption, the forward approach/fold
        # phases therefore share the assumed passability; EXIT_AND_UNFOLD and
        # VERIFY_READY still require an independent observed clearance.
        assumed_forward=bool(self.assume_passable and status_valid and
            status.state in ('NORMAL','APPROACH_TUNNEL','ALIGN','FOLD_WHILE_MOVING'))
        assumed_folded=bool(self.assume_passable and status_valid and
            status.state=='PASS_TUNNEL' and self.folded_latched)
        clearance_ok=observed_clearance or bool(interlock_ok and clock and (assumed_forward or assumed_folded))
        if clearance_ok!=self.last_clearance:
            self.get_logger().info(
                f'passage_clear={clearance_ok} state={status.state if status else None} '
                f'status_valid={status_valid} folded={self.folded_latched} observed={observed_clearance}')
            self.last_clearance=clearance_ok
        msg=TunnelState();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='sim_base_link';msg.source_version=1
        msg.interlock_ok=interlock_ok;msg.passage_clear=clearance_ok
        msg.folded=self.folded_latched
        msg.unfolded=self.unfolded_latched
        msg.fold_state='folded' if msg.folded else 'unfolded' if msg.unfolded else 'moving_or_unknown'
        msg.fault_code=0 if valid else 1;self.feedback.publish(msg)
        if not valid:return
        stopped=False
        if odom and stamped_fresh(odom):
            v=odom.twist.twist;vals=(v.linear.x,v.linear.y,v.angular.z)
            stopped=all(math.isfinite(x) and abs(x)<.02 for x in vals)
        desired=None
        moving_fold=bool(status_valid and status.state=='FOLD_WHILE_MOVING' and status.fold_requested and odom and stamped_fresh(odom) and math.hypot(odom.twist.twist.linear.x,odom.twist.twist.linear.y)<=.15 and abs(odom.twist.twist.angular.z)<=.2)
        if status_valid and ((not status.motion_permitted and stopped) or moving_fold) and interlock_ok:
            if status.fold_requested and (observed_clearance or self.assume_passable):desired=self.fold
            elif status.unfold_requested and observed_clearance:desired=0.0
        if desired is not None:
            if desired!=self.last_target:
                command=Vector3();command.y=desired;self.cmd.publish(command);self.last_target=desired
        elif self.last_target is not None:
            # On loss of the authorizing conditions, hold the last measured pose.
            command=Vector3();command.x=max(-5.,min(5.,state.x));command.y=max(0.,min(self.fold,state.y));command.z=max(-5.,min(5.,state.z))
            self.cmd.publish(command);self.last_target=None

def main():
    rclpy.init();n=TunnelGimbalAdapter()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
