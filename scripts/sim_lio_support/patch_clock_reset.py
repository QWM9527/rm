#!/usr/bin/env python3
"""Patch only the isolated simulation Point-LIO checkout to exit on rewind.

ROS launch respawns the process. Small out-of-order samples are dropped; a
large backward jump invalidates estimator/map state and needs reinitialization.
"""
import sys
from pathlib import Path
p=Path(sys.argv[1])/'src/li_initialization.cpp'
s=p.read_text();marker='SIMULATION_ONLY_CLOCK_REWIND_RESTART'
already_patched=marker in s
lidar='''    RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "lidar loop back, clear buffer");'''
lidar_new='''    // SIMULATION_ONLY_CLOCK_REWIND_RESTART: old estimator state and map are
    // invalid when Gazebo resets its clock; launch respawns this process.
    if (last_timestamp_lidar - rclcpp::Time(msg->header.stamp).seconds() > 0.5) {
      RCLCPP_WARN(rclcpp::get_logger("li_initialization"), "Simulation lidar time rewound; restarting Point-LIO");
      if (rclcpp::ok()) rclcpp::shutdown();
    }
    RCLCPP_DEBUG(rclcpp::get_logger("li_initialization"), "Dropping out-of-order lidar sample");'''
imu='''    RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "imu loop back, clear deque");'''
imu_new='''    // SIMULATION_ONLY_CLOCK_REWIND_RESTART: launch respawns this process.
    if (last_timestamp_imu - timestamp > 0.5) {
      RCLCPP_WARN(rclcpp::get_logger("li_initialization"), "Simulation IMU time rewound; restarting Point-LIO");
      if (rclcpp::ok()) rclcpp::shutdown();
    }
    RCLCPP_DEBUG(rclcpp::get_logger("li_initialization"), "Dropping out-of-order IMU sample");'''
if not already_patched:
    if s.count(lidar)!=2 or s.count(imu)!=1:raise RuntimeError('Unexpected Point-LIO source; clock patch not applied')
    s=s.replace(lidar,lidar_new).replace(imu,imu_new);p.write_text(s)
    print('Applied simulation-only Point-LIO clock rewind patch')
else:
    print('Simulation Point-LIO clock rewind patch already present')

mapping=Path(sys.argv[1])/'src/laserMapping.cpp'
m=mapping.read_text();guard='SIMULATION_ONLY_SHUTDOWN_GUARD'
if guard not in m:
    spin='    executor.spin_some();\n'
    sleep='    rate.sleep();\n'
    if m.count(spin)!=1 or m.count(sleep)!=1:raise RuntimeError('Unexpected Point-LIO main loop; shutdown guard not applied')
    m=m.replace(spin,spin+'    if (!rclcpp::ok()) break;  // '+guard+'\n')
    m=m.replace(sleep,'    if (!rclcpp::ok()) break;  // '+guard+'\n'+sleep)
    mapping.write_text(m)
    print('Applied simulation-only Point-LIO shutdown guard')
else:print('Simulation Point-LIO shutdown guard already present')
