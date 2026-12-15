#!/usr/bin/env python3
"""Simulation keyboard teleop, extending ROS teleop with A/D lateral movement."""
import teleop_twist_keyboard as teleop

# ROS body coordinates: +Y left, -Y right. Retain the existing J/L turn keys.
teleop.moveBindings.update({'a': (0, 1, 0, 0), 'd': (0, -1, 0, 0)})
teleop.msg = '''
仿真底盘键盘遥控（请保持本终端焦点）：
    i 前进      , 后退
    j 左转      l 右转
    a 左平移    d 右平移
    k 或空格停止，Ctrl+C 退出
    q/z 同时增加/降低线速度与转速
    w/x 只增加/降低线速度；e/c 只增加/降低转速
按住移动键以持续发送，松开后底盘会自动停止。
'''

if __name__ == '__main__':
    teleop.main()
