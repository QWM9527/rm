# 实车 FR 重定位

实车入口为 rm_sentry_control 的 navigation.launch.py。仿真保留原 GICP 对照组。
Point-LIO 和 loam_interface 提供同属 odom 的 /registered_scan（XYZI）与
/lidar_odometry（雷达位姿）。重定位直接估计 map → odom，无需第二路校正里程计。
禁止同时启动旧 localization_launch.py 或其他 map → odom 发布者。

## 地图

按[上游建图说明第 9 节](https://github.com/Fanxu2002/Robomaster_ws/blob/4ac3bd09932dbadc80577c14efd02a51653140a7/README.md)
导出真实关键帧库。单个 PCD 无法替代数据库。必须使用同一地图坐标系的三份数据。

- map 指向 Nav2 二维地图 YAML，检查原点、方向与点云地图对齐。
- prior_pcd_file 指向 maps/refined_map.pcd。
- database_dir 指向 relocalization 目录，包含 manifest.json、keyframe_poses.csv、
  sc_descriptors.bin 和 CSV 中引用的局部关键帧点云。保留相对路径。

默认只用真实关键帧。已有配套虚拟库时追加 virtual_sc_database_dir:=/absolute/virtual_sc_v1
启用 unified。算法参数独立保存在 rm_sentry_control/config/relocalization.yaml。
继续使用实车标定的 params_file，保留 loam_interface 的 odom 帧设置。

## 无底盘检查

在 ROS 2 Humble 环境中安装 package.xml 依赖后，从仓库根目录运行以下命令。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to rm_fr_relocalization rm_sentry_control --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=127 python3 scripts/smoke_fr.py
```

冒烟测试只验证合成库载入和未定位时禁止输出 TF。实际验收时隔离底盘，
回放同场地的 /registered_scan 和 /lidar_odometry，使用仿真时间与 bag 时钟，
检查 /fr_slam/relocalization/status、地图叠合、实际坐标误差、失锁及重新搜索。
用 /fr_slam/relocalization/reset（std_srvs/srv/Trigger）可清除锁定重新搜索。
禁止仅凭有 TF 判断定位成功。

实车启动参数见根目录 README。多候选验证通过后自动接受位姿，默认关闭
continuous_lio_pose_enable。定位监控要求 0.5 秒内收到 LOCALIZED 心跳，
定位就绪、跟踪开启、失败计数为零、TF 激活且 map 到 base_link 的 TF 新鲜。
跟踪保持、失锁或心跳超时均不放行。定位成功也不替代原有急停和底盘健康检查。
