"""Offline startup check only. Run in an isolated ROS domain with no robot."""
import json
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time

import rclpy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def fixture(root):
    manifest = dict(format='fr_slam_relocalization', version=1,
                    keyframe_cloud_frame='lidar_local',
                    optimized_pose='PoseGraphNode.T_WK_lidar_to_map',
                    num_rings=20, num_sectors=60, min_radius=1, max_radius=30,
                    min_valid_points=100, min_occupied_sectors=6, min_occupied_cells=12,
                    min_sector_coverage_ratio=0.2, coverage_penalty_weight=0.5,
                    occupied_height_epsilon=0.001)
    (root / 'manifest.json').write_text(json.dumps(manifest))
    (root / 'keyframe_poses.csv').write_text(
        'id,timestamp,x,y,z,qx,qy,qz,qw,cloud_file\n1,1,0,0,0,0,0,0,1,map.pcd\n')
    (root / 'sc_descriptors.bin').write_bytes(
        struct.pack('<8sIIIQQQQQ', b'FRSCDB01', 1, 20, 60, 1, 1, 400, 60, 100)
        + struct.pack('<f', 1.0) * 1200)
    (root / 'map.pcd').write_text(
        'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
        'COUNT 1 1 1 1\nWIDTH 400\nHEIGHT 1\nPOINTS 400\nDATA ascii\n'
        + ''.join(f'{i%20} {i//20} 0 1\n' for i in range(400)))


def main():
    rclpy.init()
    node = rclpy.create_node('fr_startup_check')
    statuses, transforms = [], []
    node.create_subscription(String, '/fr_slam/relocalization/status',
                             lambda m: statuses.append(m.data), 10)
    node.create_subscription(TFMessage, '/tf', transforms.append, 10)
    config = Path(__file__).resolve().parents[1] / 'src/hardware/rm_sentry_control/config/relocalization.yaml'
    with tempfile.TemporaryDirectory() as tmp:
        fixture(Path(tmp))
        from ament_index_python.packages import get_package_prefix
        exe = Path(get_package_prefix('rm_fr_relocalization')) / 'lib/rm_fr_relocalization/relocalization'
        proc = subprocess.Popen([str(exe), '--ros-args', '--params-file', str(config),
                                 '-p', f'database_dir:={tmp}', '-p', f'prior_map_file:={tmp}/map.pcd'])
        try:
            deadline = time.monotonic() + 6
            while len(statuses) < 5 and time.monotonic() < deadline and proc.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.2)
            assert len(statuses) >= 5 and not transforms, (statuses, transforms)
            assert all('localization_ready=false' in s and 'tf_active=false' in s for s in statuses)
            print('PASS: FR heartbeat, no map TF without localization')
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
