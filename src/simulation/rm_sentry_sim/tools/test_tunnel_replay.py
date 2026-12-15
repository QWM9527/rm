#!/usr/bin/env python3
"""Isolated ROS replay of saved geometry; no simulation or motion publishers."""
import json,os,sys,time
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'scripts')]
if os.environ.get('ROS_DOMAIN_ID')!='98':raise SystemExit('Use isolated ROS_DOMAIN_ID=98')
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs_py import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header,String
from tunnel_detector import Detector
from audit_truth_3d_map import read_map

rclpy.init(args=['--ros-args','-p','use_sim_time:=false','-p','input_topic:=/test/tunnel_cloud'])
detector=Detector();probe=Node('tunnel_replay_probe');executor=SingleThreadedExecutor()
executor.add_node(detector);executor.add_node(probe)
pub=probe.create_publisher(PointCloud2,'/test/tunnel_cloud',10);results=[]
probe.create_subscription(String,'/sim/tunnel_candidates',lambda m:results.append(json.loads(m.data)),10)
pts=read_map(Path(sys.argv[1]));pts=pts[(pts[:,0]>-3.8)&(pts[:,0]<-1)&(pts[:,1]>2.8)&(pts[:,1]<4)]
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:executor.spin_once(timeout_sec=.05)
try:
    spin(2)
    for _ in range(4):
        header=Header();header.frame_id='sim_lio_map';header.stamp=probe.get_clock().now().to_msg()
        pub.publish(point_cloud2.create_cloud_xyz32(header,pts));spin(1.2)
    observed=[r for r in results if r['status']=='observed' and r['candidates']]
    assert observed,'No detected candidates'
    assert max(r['accumulated_frames'] for r in observed)>=2,'No multi-frame accumulation'
    assert all(not r['passage_clear'] and not r['unfold_clear'] for r in results)
    spin(4)
    assert results[-1]['status']=='stale_cloud' and not results[-1]['candidates']
    report=dict(status='passed',source='saved PCD replay, not live Gazebo',max_accumulated_frames=max(r['accumulated_frames'] for r in observed),final_status=results[-1]['status'],sample=observed[-1])
    Path(sys.argv[2]).write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='sample'}))
finally:
    executor.shutdown();detector.destroy_node();probe.destroy_node();rclpy.shutdown()
