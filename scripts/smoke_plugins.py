"""Configure installed Humble Smac/MPPI plugins with empty synthetic costmaps.
This verifies plugin loading and parameter compatibility, not navigation performance.
"""
import subprocess
import tempfile
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition

def main():
    root=Path(__file__).resolve().parents[1]
    config=yaml.safe_load((root/'src/hardware/rm_sentry_control/config/navigation.yaml').read_text())
    data={k:config[k] for k in ('planner_server','controller_server')}
    for name in ('local_costmap','global_costmap'):
        data[name]={name:{'ros__parameters':{'global_frame':'odom','robot_base_frame':'base_link','rolling_window':True,'width':5,'height':5,'resolution':.05,'robot_radius':.3,'plugins':['inflation_layer'],'inflation_layer':{'plugin':'nav2_costmap_2d::InflationLayer','inflation_radius':.5}}}}
    processes=[];rclpy.init();node=Node('plugin_smoke')
    try:
        with tempfile.TemporaryDirectory() as directory:
            params=Path(directory)/'params.yaml';params.write_text(yaml.safe_dump(data))
            for pkg,exe in [('nav2_planner','planner_server'),('nav2_controller','controller_server')]:
                with (Path(directory)/(exe+'.log')).open('w+') as log:
                    process=subprocess.Popen(['ros2','run',pkg,exe,'--ros-args','--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT);processes.append(process)
                    client=node.create_client(ChangeState,'/'+exe+'/change_state')
                    if not client.wait_for_service(timeout_sec=15.):raise RuntimeError(exe+' service missing')
                    request=ChangeState.Request();request.transition.id=Transition.TRANSITION_CONFIGURE
                    future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=30.)
                    log.flush()
                    if not future.done() or not future.result().success:
                        log.seek(0);raise RuntimeError(log.read())
                    print('PASS: '+exe+' configured from Smac/MPPI parameters')
    finally:
        for process in processes:
            process.terminate()
            try:process.wait(timeout=5.)
            except subprocess.TimeoutExpired:process.kill();process.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
