#!/usr/bin/env python3
"""Publish floor-referenced 3D overhead candidates without granting motion."""
import json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker,MarkerArray
from tunnel_geometry import detect
from tunnel_space import annotate_spaces
from collections import deque
from tf2_ros import Buffer,TransformListener,TransformException
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from copy import deepcopy

class Detector(Node):
    def __init__(self):
        super().__init__('tunnel_detector_3d')
        for k,v in dict(input_topic='/registered_scan',expected_frame='sim_lio_map',cell=.1,floor_z=0.,floor_tolerance=.05,folded_height=.25,unfolded_height=.65,margin=.03,floor_support_radius=1.0,min_observed_cells=12,min_observed_span_m=.2,min_rectangular_coverage=.7,max_age=2.,accumulation_seconds=3.,max_accumulated_points=300000,vehicle_width=.61,vehicle_length=.60).items():
            self.declare_parameter(k,v)
        self.pub=self.create_publisher(String,'/sim/tunnel_candidates',10)
        self.markers=self.create_publisher(MarkerArray,'/sim/tunnel_candidates_markers',10)
        self.latest=None
        self.history=deque();self.last_stamp=None;self.pending=deque()
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.create_subscription(PointCloud2,self.p('input_topic'),self.receive,qos_profile_sensor_data)
        self.create_timer(1.,self.process)
    def p(self,k):return self.get_parameter(k).value
    def receive(self,msg):
        self.latest=msg
        # Keep every frame until the next 1 Hz processing tick. Previously only
        # the most recent cloud survived each tick, so a 3 s window contained
        # only about one frame per second and missed observations while moving.
        self.pending.append(msg)
    def process(self):
        msg=self.latest;reason='missing_cloud';candidates=[]
        if msg is not None:
            age=self.get_clock().now().nanoseconds*1e-9-(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
            reason='stale_cloud' if age<0 or age>self.p('max_age') else 'observed'
            if reason=='observed':
                try:
                    while self.pending:
                        frame=self.pending.popleft()
                        pts=point_cloud2.read_points_numpy(frame,field_names=('x','y','z'),skip_nans=True)
                        if frame.header.frame_id!=self.p('expected_frame'):
                            t=self.buffer.lookup_transform(self.p('expected_frame'),frame.header.frame_id,Time.from_msg(frame.header.stamp)).transform
                            q=t.rotation;v=t.translation
                            pts=Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(pts)+[v.x,v.y,v.z]
                        stamp=frame.header.stamp.sec+frame.header.stamp.nanosec*1e-9
                        if self.last_stamp is not None and stamp<self.last_stamp:self.history.clear()
                        if stamp!=self.last_stamp:
                            self.history.append((stamp,pts));self.last_stamp=stamp
                        while self.history and (stamp-self.history[0][0]>self.p('accumulation_seconds') or sum(len(x[1]) for x in self.history)>self.p('max_accumulated_points')):
                            self.history.popleft()
                    pts=np.vstack([x[1] for x in self.history]) if self.history else np.empty((0,3))
                    candidates=detect(pts,**{k:self.p(k) for k in ('cell','floor_z','floor_tolerance','folded_height','unfolded_height','margin','floor_support_radius','min_observed_cells','min_observed_span_m','min_rectangular_coverage')})
                    annotate_spaces(candidates,pts,width=self.p('vehicle_width'),length=self.p('vehicle_length'),folded_height=self.p('folded_height'),unfolded_height=self.p('unfolded_height'),margin=self.p('margin'))
                except (TransformException,ValueError) as exc:
                    reason='transform_or_cloud_invalid'
                    self.get_logger().warning(str(exc),throttle_duration_sec=10.)
        if reason!='observed':
            self.history.clear();self.pending.clear();self.last_stamp=None
        result=dict(accumulated_frames=len(self.history),status=reason,frame=self.p('expected_frame'),candidates=candidates,passage_clear=False,unfold_clear=False,
                    limitation='Overhead candidates only. No ray free-space, side clearance, swept envelope or semantic classification.')
        self.pub.publish(String(data=json.dumps(result)))
        clear=Marker();clear.action=Marker.DELETEALL;markers=[clear]
        for i,c in enumerate(candidates):
            m=Marker();m.header=deepcopy(msg.header);m.header.frame_id=self.p('expected_frame');m.ns='tunnel_candidates';m.id=i;m.type=Marker.CUBE;m.action=Marker.ADD
            x0,x1,y0,y1=c['bounds_xy'];m.pose.position.x=(x0+x1)/2;m.pose.position.y=(y0+y1)/2
            m.pose.position.z=(c['roof_z']+c['floor_z'])/2;m.pose.orientation.w=1.
            m.scale.x=x1-x0;m.scale.y=y1-y0;m.scale.z=max(.01,c['min_observed_clearance'])
            m.color.r=1.;m.color.g=.5 if c['height_class']=='fold_required' else 0.;m.color.a=.35;markers.append(m)
        self.markers.publish(MarkerArray(markers=markers))

def main():
    rclpy.init();node=Detector()
    try:rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
