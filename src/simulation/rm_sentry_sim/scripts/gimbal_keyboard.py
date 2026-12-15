#!/usr/bin/env python3
"""Terminal controls for simulation-only visual or dynamic gimbal."""
import os
import argparse
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node


class Keyboard(Node):
    def __init__(self, fold_limit=30.):
        self.fold_limit = fold_limit
        super().__init__('sim_gimbal_keyboard')
        self.publisher = self.create_publisher(Vector3, '/sim/gimbal_pose_deg', 10)
        self.create_subscription(Vector3, '/sim/gimbal_state_deg', self.on_state, 10)
        self.target = None

    def on_state(self, msg):
        if self.target is None:
            self.target = [max(-5., min(5., msg.x)), max(0., min(self.fold_limit, msg.y)),
                           max(-5., min(5., msg.z))]
            print('\r已连接。目标：yaw %.1f°  折叠 %.1f°  beta %.1f°' % tuple(self.target), flush=True)

    def key(self, key):
        if self.target is None:
            print('\r还没有收到云台状态，请确认运动预览正在运行。', flush=True)
            return
        changes = {'q': (0, -1), 'e': (0, 1), 'w': (1, 5), 's': (1, -5),
                   'a': (2, -1), 'd': (2, 1)}
        if key == 'r':
            self.target = [0., 0., 0.]
        elif key in changes:
            axis, delta = changes[key]
            low, high = [(-5., 5.), (0., self.fold_limit), (-5., 5.)][axis]
            self.target[axis] = max(low, min(high, self.target[axis] + delta))
        else:
            return
        msg = Vector3(x=self.target[0], y=self.target[1], z=self.target[2])
        self.publisher.publish(msg)
        print('\r目标：yaw %.1f°  折叠 %.1f°  beta %.1f°' % tuple(self.target), flush=True)


def main():
    if not sys.stdin.isatty():
        print('请在交互式终端中运行此程序。', file=sys.stderr)
        return 1
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fold-limit', type=float, default=30., help='Must match the simulated scene fold_limit_deg (30–80)')
    args, ros_args = parser.parse_known_args()
    if not 30. <= args.fold_limit <= 80.:
        parser.error('--fold-limit must be between 30 and 80 degrees')
    rclpy.init(args=ros_args)
    node = Keyboard(args.fold_limit)
    settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        print('仿真云台控制：W/S 折叠 ±5°，Q/E 转向 ±1°，A/D 俯仰 ±1°，R 归零，X 退出。')
        print('等待云台状态……', flush=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0)[0]:
                key = os.read(sys.stdin.fileno(), 1).decode('ascii', errors='ignore').lower()
                if key in ('x', '\x03', '\x04'):
                    break
                node.key(key)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
