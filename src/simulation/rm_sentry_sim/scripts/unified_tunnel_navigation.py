#!/usr/bin/env python3
"""Simulation-only unified tactical/Nav2/tunnel passage executor.

Normal tasks use the verified TacticalNavigation/Patrol route adapter. A
TUNNEL_APPROACH intent first navigates to the configured staging route with
Nav2, selects an overhead candidate from /sim/tunnel_candidates, plans a
straight passage from the observed candidate geometry, performs the low-speed
passage while the real safety_supervisor/tunnel FSM folds the gimbal, and then
returns to tactical navigation once the FSM is NORMAL again.

This is an algorithm-level simulator adapter. It does not prove clearance;
passage through an 'insufficient' candidate is an explicit simulation
assumption (`assume_passable_at_80`). It is not a physical-robot controller.
"""
import json,math,time
import rclpy
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool,String
from tf2_ros import Buffer,TransformListener,TransformException
from sentry_interfaces.msg import SafetyStatus
from tactical_navigation import TacticalNavigation
from tunnel_planner import select_passage

def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))

def clamp(value,low,high):
    return max(low,min(high,value))

class UnifiedTunnelNavigation(TacticalNavigation):
    def __init__(self):
        super().__init__()
        defaults=dict(
            base_frame='sim_lio_imu',
            assume_passable_at_80=False,
            tunnel_standoff_m=0.80,
            tunnel_exit_standoff_m=1.30,
            candidate_reference_radius_m=2.2,
            candidate_max_lateral_m=0.5,
            candidate_min_axis_alignment=0.7,
            candidate_timeout_s=20.0,
            passage_max_speed=0.80,
            folding_max_speed=0.12,
            fold_prepare_distance_m=0.40,
            passage_decel_gain=3.0,
            passage_max_angular_speed=0.2,
            align_yaw_tolerance_rad=0.10,
            cross_track_tolerance_m=0.10,
            entry_safe_margin_m=0.12,
            exit_margin_m=0.25,
            cmd_topic='/sim/nav_cmd_vel_test',
        )
        for key,value in defaults.items():
            self.declare_parameter(key,value)
        p=lambda k:self.get_parameter(k).value
        self.base_frame=str(p('base_frame'))
        self.assume_passable=bool(p('assume_passable_at_80'))
        self.standoff=float(p('tunnel_standoff_m'))
        self.exit_standoff=float(p('tunnel_exit_standoff_m'))
        self.reference_radius=float(p('candidate_reference_radius_m'))
        self.lateral_tolerance=float(p('candidate_max_lateral_m'))
        self.axis_alignment=float(p('candidate_min_axis_alignment'))
        self.candidate_timeout=float(p('candidate_timeout_s'))
        self.max_speed=float(p('passage_max_speed'))
        self.folding_speed=float(p('folding_max_speed'))
        self.fold_prepare_distance=float(p('fold_prepare_distance_m'))
        self.decel_gain=float(p('passage_decel_gain'))
        self.max_angular=float(p('passage_max_angular_speed'))
        self.align_yaw_tol=float(p('align_yaw_tolerance_rad'))
        self.cross_tol=float(p('cross_track_tolerance_m'))
        self.entry_safe_margin=float(p('entry_safe_margin_m'))
        self.exit_margin=float(p('exit_margin_m'))
        if not (0.02<=self.folding_speed<=0.15 and self.folding_speed<=self.max_speed<=1.0
                and 0.2<=self.fold_prepare_distance<=2.0 and 0.5<=self.decel_gain<=5.0
                and 0<self.max_angular<=0.2):
            raise ValueError('Folding speed must respect 0.15 m/s, passage speed must be at most 1.0 m/s and angular speed at most 0.2 rad/s')
        if self.standoff<0.2 or self.reference_radius<=0.2:
            raise ValueError('Invalid tunnel staging geometry')
        self.tf_buffer=Buffer();self.tf_listener=TransformListener(self.tf_buffer,self)
        self.cmd_pub=self.create_publisher(Twist,str(p('cmd_topic')),10)
        self.request_pub=self.create_publisher(Bool,'/tunnel/request',10)
        self.aligned_pub=self.create_publisher(Bool,'/tunnel/aligned',10)
        self.entry_safe_pub=self.create_publisher(Bool,'/tunnel/fold_entry_safe',10)
        self.exit_seen_pub=self.create_publisher(Bool,'/tunnel/exit_seen',10)
        self.tunnel_events=[];self.tunnel_phase='IDLE';self.tunnel_active=False;self.tunnel_blocked=False
        self.tunnel_plan=None;self.tunnel_plan_rejections=[];self.tunnel_plan_diagnostics=[]
        self.tunnel_reference=None;self.tunnel_approach_dir=None;self.tunnel_request_latched=False
        self.tunnel_left_normal=False;self.tunnel_completed_pose=None;self.tunnel_phase_started=time.monotonic()
        self.candidates=None;self.candidates_at=0.;self.safety_latest=None;self.odom_latest=None
        self.false_until=0.;self.last_inputs=dict(request=False,aligned=False,entry_safe=False,exit_seen=False)
        self.create_subscription(String,'/sim/tunnel_candidates',self.on_candidates,10)
        self.create_subscription(Odometry,'/sim/nav_odom',self.on_odom,10)
        self.get_logger().warning('SIMULATION ONLY: unified tunnel executor; assume_passable_at_80=%s'%self.assume_passable)

    # ---------- observations ----------
    def on_candidates(self,msg):
        try:data=json.loads(msg.data)
        except (ValueError,TypeError):data=None
        self.candidates=data;self.candidates_at=time.monotonic()

    def on_odom(self,msg):
        self.odom_latest=(time.monotonic(),msg)

    def _robot_pose(self):
        try:
            t=self.tf_buffer.lookup_transform(self.frame,self.base_frame,Time()).transform
            q=t.rotation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            return t.translation.x,t.translation.y,yaw
        except TransformException:
            return None

    def _speed(self):
        pair=self.odom_latest
        if not pair or time.monotonic()-pair[0]>1.0:return None,None
        v=pair[1].twist.twist
        return math.hypot(v.linear.x,v.linear.y),abs(v.angular.z)

    def _latest_safety(self):
        pair=self.safety_latest
        if not pair or time.monotonic()-pair[0]>1.0:return None
        return pair[1]

    def _fresh_candidates(self):
        if self.candidates is None or time.monotonic()-self.candidates_at>2.5:return []
        return self.candidates.get('candidates',[]) if isinstance(self.candidates,dict) else []

    # ---------- output helpers ----------
    def _publish_inputs(self,request=False,aligned=False,entry_safe=False,exit_seen=False):
        self.last_inputs=dict(request=bool(request),aligned=bool(aligned),entry_safe=bool(entry_safe),exit_seen=bool(exit_seen))
        for pub,value in ((self.request_pub,request),(self.aligned_pub,aligned),
                          (self.entry_safe_pub,entry_safe),(self.exit_seen_pub,exit_seen)):
            m=Bool();m.data=bool(value);pub.publish(m)

    def _publish_cmd(self,vx=0.,vy=0.,wz=0.):
        m=Twist();m.linear.x=float(vx);m.linear.y=float(vy);m.angular.z=float(wz)
        self.cmd_pub.publish(m)

    def _event(self,event,**fields):
        entry=dict(event=event,phase=self.tunnel_phase,at=time.monotonic());entry.update(fields)
        self.tunnel_events.append(entry)
        self.get_logger().info(f'Unified tunnel: {event} {fields}')

    # ---------- tunnel lifecycle ----------
    def _start_tunnel(self):
        self.stop()
        self.tunnel_active=True;self.tunnel_phase='STAGING';self.tunnel_plan=None
        self.tunnel_plan_rejections=[];self.tunnel_plan_diagnostics=[];self.tunnel_events=[]
        self.tunnel_request_latched=True;self.tunnel_left_normal=False
        self.tunnel_completed_pose=None;self.tunnel_phase_started=time.monotonic()
        route=self.routes.get('TUNNEL_APPROACH')
        if route:
            self.tunnel_reference=[float(route[-3]),float(route[-2])]
            if len(route)>=6:
                dx=float(route[-3])-float(route[-6]);dy=float(route[-2])-float(route[-5])
            else:
                dx=math.cos(float(route[-1]));dy=math.sin(float(route[-1]))
            length=math.hypot(dx,dy)
            if length<1e-6:
                pose=self._robot_pose()
                if pose:
                    dx=self.tunnel_reference[0]-pose[0];dy=self.tunnel_reference[1]-pose[1]
                    length=math.hypot(dx,dy)
            self.tunnel_approach_dir=[dx/length,dy/length] if length>1e-6 else None
            self.points=[float(v) for v in route]
            self.control(Bool(data=True))
            self._event('staging_goal',route=self.points,reference=self.tunnel_reference,
                        approach_direction=self.tunnel_approach_dir)
        else:
            pose=self._robot_pose()
            self.tunnel_reference=[pose[0],pose[1]] if pose else None
            self.tunnel_approach_dir=[math.cos(pose[2]),math.sin(pose[2])] if pose else None
            self.tunnel_phase='PLAN';self._event('waiting_for_candidate')

    def _fail_tunnel(self,reason,blocked=True):
        if not self.tunnel_active:return
        self._event('tunnel_aborted',reason=reason)
        self.tunnel_active=False;self.tunnel_blocked=blocked
        self.tunnel_phase='FAILED' if blocked else 'IDLE'
        self.tunnel_request_latched=False
        self._publish_inputs()
        self.false_until=time.monotonic()+1.0
        self.stop();self._publish_cmd()

    def _complete_tunnel(self,pose):
        self.tunnel_active=False;self.tunnel_blocked=True;self.tunnel_phase='DONE'
        self.tunnel_completed_pose=[pose[0],pose[1]]
        self.tunnel_request_latched=False
        self._publish_cmd();self._publish_inputs()
        self.false_until=time.monotonic()+1.0
        self._event('tunnel_completed',pose=[pose[0],pose[1]])

    def _enter_phase(self,phase,**fields):
        self.tunnel_phase=phase;self.tunnel_phase_started=time.monotonic()
        self._event('phase_'+phase.lower(),**fields)

    # ---------- Nav2 phase bookkeeping ----------
    def _route_total(self):
        return len(self.points)//3 if self.points else 0

    def _route_done(self):
        total=self._route_total()
        return (total>0 and not self.active and not self.pending and self.goal_handle is None
                and self.index>=total and (self.cancel_future is None or self.cancel_future.done()))

    def _route_failed(self):
        total=self._route_total()
        return (total>0 and not self.active and not self.pending and self.goal_handle is None
                and self.index<total and self.retries>self.max_retries)

    # ---------- safety callback (overrides Patrol) ----------
    def safety(self,msg):
        self.safety_latest=(time.monotonic(),msg)
        if msg.source_version!=1:
            if self.tunnel_active:self._fail_tunnel('invalid safety status version')
            self.stop();return
        if self.tunnel_active:
            if msg.state=='SAFE_STOP':
                self._fail_tunnel('safety entered SAFE_STOP: '+str(msg.reason))
            return
        if msg.state!='NORMAL' or not msg.motion_permitted:
            self.stop()

    def control(self,msg):
        if self.tunnel_active and not msg.data:
            self._fail_tunnel('mission/run cancelled');return
        super().control(msg)

    def tick(self):
        if self.tunnel_active and self.tunnel_phase in ('ENTER','PASSAGE','UNFOLD'):
            return
        super().tick()

    # ---------- intent handling (overrides TacticalNavigation) ----------
    def intent(self,m):
        age=(self.get_clock().now().nanoseconds-(m.header.stamp.sec*1000000000+m.header.stamp.nanosec))*1e-9
        if m.source_version!=1 or not math.isfinite(m.valid_for_s) or not 0<m.valid_for_s<=1 or not -.1<=age<m.valid_for_s:
            if self.tunnel_active:self._fail_tunnel('invalid intent')
            self.stop();return
        if self.last_sequence is not None and m.sequence<=self.last_sequence:return
        self.last_sequence=m.sequence;self.received=time.monotonic();self.validity=m.valid_for_s
        key=m.route_key if m.navigation_requested else None
        if key=='TUNNEL_APPROACH':
            self.task=key
            if not self.tunnel_blocked and not self.tunnel_active:
                self._start_tunnel()
            return
        if self.tunnel_active:
            if m.task=='WAIT_INTERLOCK':return
            if m.task=='TUNNEL_APPROACH':return
            safety=self._latest_safety();state=safety.state if safety else None
            if state!='NORMAL':
                self._fail_tunnel('tactical preemption while safety state '+str(state)+': '+str(m.task))
                return
            self._fail_tunnel('tactical task preemption: '+str(m.task),blocked=False)
        if m.task=='PURSUE' and m.navigation_requested:
            if self.tunnel_phase in ('DONE','FAILED'):self.tunnel_phase='IDLE'
            self.tunnel_blocked=False
            self._handle_pursue_intent(m);return
        self.loop=self._route_loop
        if key!=self.task:
            self.stop();self.task=key
            self.events.append(dict(task=m.task,route=key,at=time.monotonic()))
            if key in self.routes:
                self.points=self.routes[key];self.control(Bool(data=True))
        if key!='TUNNEL_APPROACH':
            if self.tunnel_phase in ('DONE','FAILED'):self.tunnel_phase='IDLE'
            self.tunnel_blocked=False

    def watch(self):
        if self.received and time.monotonic()-self.received>self.validity:
            if self.tunnel_active:self._fail_tunnel('intent expired')
            self.stop();self.task=None
            if self.tunnel_phase in ('DONE','FAILED'):self.tunnel_phase='IDLE'
            self.tunnel_blocked=False
        if self.tunnel_active:
            self.tunnel_control()
        elif time.monotonic()<self.false_until:
            self._publish_inputs()
        plan_summary=None
        if self.tunnel_plan:
            plan_summary={k:self.tunnel_plan[k] for k in ('center','axis','near_goal','far_goal','entry_edge',
                'exit_edge','half_depth_m','axis_yaw_rad','min_observed_clearance','height_class',
                'observed_cells','waypoints')}
        safety=self._latest_safety()
        self.status_pub.publish(String(data=json.dumps(dict(
            route=self.task,index=self.index,active=self.active,pending=self.pending,
            tunnel_phase=self.tunnel_phase,tunnel_active=self.tunnel_active,
            tunnel_blocked=self.tunnel_blocked,inputs=self.last_inputs,
            safety_state=safety.state if safety else None,plan=plan_summary,
            tunnel_rejections=self.tunnel_plan_rejections[-6:],
            completed_pose=self.tunnel_completed_pose))))

    # ---------- tunnel control ----------
    def tunnel_control(self):
        now=time.monotonic()
        if self.tunnel_phase=='STAGING':
            if self._route_done():self._enter_phase('PLAN')
            elif self._route_failed() or now-self.tunnel_phase_started>self.timeout+5.:
                self._fail_tunnel('Nav2 staging failed or timed out')
            return
        if self.tunnel_phase=='PLAN':
            pose=self._robot_pose()
            reference=self.tunnel_reference
            if pose is None or reference is None:
                if now-self.tunnel_phase_started>self.candidate_timeout:
                    self._fail_tunnel('no localization/pose for tunnel planning')
                return
            data=self.candidates or {}
            selected,rejected,diagnostics=select_passage(
                self._fresh_candidates(),reference,pose[:2],
                allow_insufficient=self.assume_passable,standoff=self.standoff,
                exit_standoff=self.exit_standoff,
                approach_direction=self.tunnel_approach_dir,
                max_lateral_offset=self.lateral_tolerance,
                min_axis_alignment=self.axis_alignment)
            self.tunnel_plan_rejections=rejected;self.tunnel_plan_diagnostics=diagnostics
            if selected:
                self.tunnel_plan=selected
                yaw=selected['axis_yaw_rad']
                self.points=[selected['near_goal'][0],selected['near_goal'][1],yaw]
                self.control(Bool(data=True))
                self._enter_phase('APPROACH',candidate=dict(center=selected['center'],
                    clearance=selected['min_observed_clearance'],height_class=selected['height_class'],
                    distance_to_reference_m=selected.get('distance_to_reference_m')),
                    near_goal=selected['near_goal'],far_goal=selected['far_goal'])
            elif now-self.tunnel_phase_started>self.candidate_timeout:
                self._fail_tunnel('no valid overhead candidate near configured tunnel staging reference')
            return
        if self.tunnel_phase=='APPROACH':
            if self._route_done():self._enter_phase('ENTER')
            elif self._route_failed() or now-self.tunnel_phase_started>self.timeout+5.:
                self._fail_tunnel('Nav2 tunnel approach failed or timed out')
            return
        if self.tunnel_phase not in ('ENTER','PASSAGE','UNFOLD'):
            return
        pose=self._robot_pose()
        if pose is None:
            self._publish_cmd()
            if now-self.tunnel_phase_started>5.:self._fail_tunnel('lost localization transform during tunnel passage')
            return
        safety=self._latest_safety();state=safety.state if safety else None
        if state=='SAFE_STOP':
            self._fail_tunnel('safety entered SAFE_STOP during tunnel: '+str(safety.reason));return
        if state and state!='NORMAL':
            self.tunnel_left_normal=True;self.tunnel_request_latched=False
        if state=='NORMAL' and self.tunnel_left_normal:
            self._complete_tunnel(pose);return
        plan=self.tunnel_plan
        if plan is None:
            self._fail_tunnel('missing tunnel plan');return
        x,y,yaw=pose
        ax,ay=plan['axis'];cx,cy=plan['center'];px,py=plan['perpendicular']
        along=(x-cx)*ax+(y-cy)*ay
        cross=(x-cx)*px+(y-cy)*py
        yaw_err=wrap(plan['axis_yaw_rad']-yaw)
        speed,ang=self._speed()
        aligned=bool(abs(yaw_err)<=self.align_yaw_tol and abs(cross)<=self.cross_tol)
        entry_edge_along=-plan['half_depth_m']
        entry_remaining=entry_edge_along-along
        moving=bool(speed is not None and 0.02<=speed<=0.15 and ang is not None and ang<=0.2)
        entry_safe=bool(aligned and moving and entry_remaining>self.entry_safe_margin)
        exit_seen=bool(state=='PASS_TUNNEL' and along>=plan['half_depth_m']+self.exit_margin)
        request=bool(self.tunnel_active and self.tunnel_request_latched)
        self._publish_inputs(request,aligned,entry_safe,exit_seen)
        permitted=bool(safety and safety.state!='NORMAL' and safety.motion_permitted)
        if state in ('APPROACH_TUNNEL','ALIGN','FOLD_WHILE_MOVING','PASS_TUNNEL'):
            if self.tunnel_phase!='PASSAGE':self._enter_phase('PASSAGE')
            self._publish_cmd(*self._follower_command(pose,plan,state,permitted))
        elif state in ('EXIT_AND_UNFOLD','VERIFY_READY'):
            if self.tunnel_phase!='UNFOLD':self._enter_phase('UNFOLD')
            self._publish_cmd()
        else:
            self._publish_cmd()

    def _follower_command(self,pose,plan,state,permitted):
        if not permitted:return 0.,0.,0.
        x,y,yaw=pose
        ax,ay=plan['axis'];cx,cy=plan['center'];px,py=plan['perpendicular']
        along=(x-cx)*ax+(y-cy)*ay;cross=(x-cx)*px+(y-cy)*py
        yaw_err=wrap(plan['axis_yaw_rad']-yaw)
        stop_along=plan['half_depth_m']+plan.get('exit_standoff_m',plan['standoff_m'])
        remaining=stop_along-along
        to_entry=-plan['half_depth_m']-along
        if state=='PASS_TUNNEL':
            speed_limit=self.max_speed
        elif state in ('APPROACH_TUNNEL','ALIGN') and to_entry>self.fold_prepare_distance:
            speed_limit=self.max_speed
        else:
            speed_limit=self.folding_speed
        # Rotate in place when substantially misaligned; otherwise keep the
        # configured heading while translating along the observed tunnel axis.
        if abs(yaw_err)>0.15:
            v_along=0.;v_cross=0.
        elif abs(remaining)<0.03:
            v_along=0.;v_cross=0.
        else:
            v_along=clamp(self.decel_gain*remaining,-0.08,speed_limit)
            v_cross=clamp(-1.0*cross,-0.08,0.08)
        wz=clamp(1.5*yaw_err,-self.max_angular,self.max_angular)
        vx_world=ax*v_along+px*v_cross;vy_world=ay*v_along+py*v_cross
        vx=vx_world*math.cos(yaw)+vy_world*math.sin(yaw)
        vy=-vx_world*math.sin(yaw)+vy_world*math.cos(yaw)
        return vx,vy,wz

def main():
    rclpy.init();n=UnifiedTunnelNavigation()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n._publish_cmd();n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
