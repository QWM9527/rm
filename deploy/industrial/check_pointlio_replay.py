"""Recompute from raw inputs only; compare to stored odometry, never replay it."""
import bisect
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

def state(m):
    p=m.pose.pose.position;q=m.pose.pose.orientation
    return (m.header.stamp.sec*1000000000+m.header.stamp.nanosec,[p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
def rotation(q):
    q=np.asarray(q,dtype=float);q=q/np.linalg.norm(q);x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def main():
    db=next(Path('/recording').glob('*.db3'))
    con=sqlite3.connect('file:'+str(db)+'?mode=ro',uri=True)
    rows=con.execute("SELECT messages.data FROM messages JOIN topics ON topics.id=messages.topic_id WHERE topics.name='/aft_mapped_to_init' ORDER BY messages.timestamp")
    reference=sorted([state(deserialize_message(bytes(row[0]),Odometry)) for row in rows],key=lambda x:x[0]);con.close()
    if len(reference)<100:raise RuntimeError('insufficient stored reference odometry')
    reference_times=[v[0] for v in reference];recomputed=[];errors=[]
    rclpy.init();node=Node('pointlio_replay_check')
    def callback(m):
        v=state(m)
        if not all(math.isfinite(x) for x in v[1]+v[2]) or max(map(abs,v[1]))>50:errors.append('invalid recomputed pose');return
        recomputed.append(v)
    node.create_subscription(Odometry,'/aft_mapped_to_init',callback,QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT))
    children=[];files=[]
    def launch(args,name):
        log=open('/artifacts/'+name+'.log','w');files.append(log)
        p=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append(p);return p
    try:
        lio=launch(['/opt/pointlio_ws/install/point_lio/lib/point_lio/pointlio_mapping','--ros-args','--params-file','/workspaces/sentry/deploy/industrial/pointlio-static.yaml','-p','use_sim_time:=true'],'lio')
        player=launch(['ros2','bag','play','/recording','--topics','/livox/lidar','/livox/imu','--clock','100','--delay','3','--disable-keyboard-controls'],'player')
        print('REPLAY_STARTED: raw lidar+imu only, isolated domain119',flush=True)
        deadline=time.monotonic()+150
        while player.poll() is None and time.monotonic()<deadline and not errors:
            rclpy.spin_once(node,timeout_sec=.05)
            if lio.poll() is not None:errors.append('Point-LIO exited before player')
        if player.poll() is None:errors.append('playback timed out or aborted')
        elif player.returncode:errors.append('bag player failed')
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        for label,states in [('reference',reference),('recomputed',recomputed)]:
            if any(b[0]<=a[0] for a,b in zip(states,states[1:])):errors.append(label+' timestamps not strictly increasing')
        matches=[]
        for v in recomputed:
            i=bisect.bisect_left(reference_times,v[0]);choices=[j for j in (i-1,i) if 0<=j<len(reference)]
            j=min(choices,key=lambda j:abs(reference[j][0]-v[0]))
            if abs(reference[j][0]-v[0])<=20000000:matches.append((reference[j],v))
        # Skip first 15s of common output; anchor to the first remaining paired pose.
        if matches:
            begin=matches[0][0][0]+15000000000
            matches=[pair for pair in matches if pair[0][0]>=begin]
        result={'reference_messages':len(reference),'recomputed_messages':len(recomputed),'matched_after_15s':len(matches),'alignment':'SE3 from first paired pose after warmup; no scale or fitted trajectory transform','timestamp_pairing_tolerance_s':.02,'input_db_sha256':hashlib.sha256(db.read_bytes()).hexdigest()}
        if len(recomputed)<.8*len(reference) or len(matches)<300:errors.append('insufficient recomputed coverage')
        if matches:
            ref0,new0=matches[0];R=rotation(ref0[2])@rotation(new0[2]).T;t=np.array(ref0[1])-R@np.array(new0[1])
            distances=[];angles=[]
            for ref,new in matches:
                distances.append(float(np.linalg.norm(R@np.array(new[1])+t-np.array(ref[1]))))
                dR=rotation(ref[2]).T@R@rotation(new[2]);angles.append(math.degrees(math.acos(float(np.clip((np.trace(dR)-1)/2,-1,1)))))
            rmse=float(np.sqrt(np.mean(np.square(distances))))
            result.update(actual_max_pairing_error_s=max(abs(ref[0]-new[0])/1e9 for ref,new in matches),position_rmse_m=rmse,position_max_m=max(distances),rotation_max_deg=max(angles),matched_duration_s=(matches[-1][0][0]-matches[0][0][0])/1e9)
            if rmse>.10 or max(distances)>.20 or max(angles)>3:errors.append('replay disagreement exceeds static screening thresholds')
        result.update(errors=errors,passed=not errors,not_established=['absolute accuracy','moving replay consistency','long-term stability'])
        Path('/artifacts/result.json').write_text(json.dumps(result,indent=2));Path('/artifacts/recomputed-poses.json').write_text(json.dumps(recomputed))
        print(json.dumps(result,indent=2),flush=True)
        if errors:raise SystemExit(1)
    finally:
        for p in reversed(children):
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        for f in files:f.close()
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
