# RoboMaster 哨兵定位导航上位机

仿真接手请先阅读 [2026-12-15 仿真交接](docs/仿真交接_2026-12-15.md)，包含当前启动方式、接口、数据、验证边界和未完成项。


Ubuntu 24.04 的 Jazzy / Gazebo Harmonic 基础仿真入口见 [仿真说明](src/simulation/README.md)。仿真与实车安全系统尚未接通，原有 Humble 实车导航也尚未完成 Jazzy 兼容验证。

仿真专用的实验性 Point-LIO / GICP / 三维地形 / Smac / MPPI 短程导航入口与限制见 [仿真导航](docs/仿真导航.md)。它依赖 Gazebo 真值做交叉检查，并非实车导航验收。

仿真与实车的验证边界、可复现对比结果和整机联调前置条件见 [仿真与实车边界](docs/仿真与实车边界.md)。

方案：MID-360 → Point-LIO → FR-SLAM 重定位 → 三维地形分析 → Nav2（Smac 2D + MPPI Omni）→ 独立安全节点与速度门控 → 底盘接口。基于现有 Ubuntu 22.04 / ROS 2 Humble。Gazebo Fortress 为已有参考环境；不在此轮强制迁移 Jazzy/Harmonic。此仓库不包含 STM32 固件和自瞄。

自有 ROS 包 rm_sentry_control 包含速度限制、超时停止、急停/使能、串口编解码、运动学 mock、Nav2 航点任务（取消/超时/有界重试）及实车导航装配入口。上游导航算法通过锁定提交的 dependencies.repos 获取，未重新实现 LIO。串口协议、雷达安装参数和地图需要实车对接。

## 比赛管理与离线复盘

[事件格式、阶段图和运行方法](tools/match_review/README.md) · [交互示例](tools/match_review/demo.html)（下载后用浏览器打开）。

## 本机构建与测试

在 WSL Ubuntu 22.04 中：
```bash
cd /mnt/e/rm/sentry
bash scripts/build_local.sh
source install/setup.bash
ros2 launch rm_sentry_control control.launch.py
```

默认 mock 仅验证接口、运动学及停止逻辑，不产生雷达、地图、障碍物或 Nav2，不等于 Gazebo 验证。
另一个已 source 的终端：
```bash
ros2 topic pub --once /safety/estop std_msgs/msg/Bool '{data: false}'
ros2 service call /safety/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
# Ctrl+C 停止发布后，300ms 内目标归零；/chassis/feedback 可观察结果。
```

## 获取完整导航依赖

```bash
sudo apt install python3-vcstool python3-rosdep python3-colcon-common-extensions python3-serial
bash scripts/bootstrap.sh
source install/setup.bash
```

bootstrap 会递归获取上游子模块，用 rosdep 安装依赖再构建。small_gicp 和 Livox-SDK2 等系统源码依赖请遵循上游 README；本轮未在干净系统验证全栈安装。不要在另一个终端同时启动旧 MID360 驱动，避免重复驱动与 UDP 端口冲突。

## 实车定位导航

先按 [FR 重定位说明](src/navigation/README.md) 准备同坐标系的地图 YAML、先验 PCD 和关键帧数据库，复制 config/chassis.example.yaml 并填入四轮测量参数，geometry_confirmed 设为 true；再复制 config/navigation.yaml 到独立部署目录，填写 MID360 网络 JSON 路径，校准重力、LIO 外参、雷达到车体 TF、底盘轮廓、初始位姿。上游默认参数来自参考车，不能直接驱动车辆。由单独机器人描述节点发布静态/关节 TF。
```bash
ros2 launch rm_sentry_control navigation.launch.py map:=/absolute/arena.yaml prior_pcd_file:=/absolute/maps/refined_map.pcd database_dir:=/absolute/relocalization params_file:=/absolute/calibrated.yaml chassis_params_file:=/absolute/chassis.yaml calibration_confirmed:=true
# 待双方确认协议后，单独启动串口；默认不会连接电机。
ros2 run rm_sentry_control serial_bridge --ros-args -p protocol_confirmed:=true -p port:=/dev/ttyACM0
```

导航入口启动真实 Livox 驱动、LIO、重定位、地形分析、Nav2 和门控。Nav2 输出不会直接发串口。实车必须有带采集时间戳的 chassis/health、sentry/tunnel_state 和 chassis/feedback；缺任何一项均禁止运动。先确认定位，释放急停，调用 safety/reset（Trigger），安全状态到 NORMAL 后才调用 safety/enable。旧串口 v1 仅提供速度反馈，机构与健康数据需要按电控确认协议单独接入，禁止伪造健康数据绕过门控。任务入口：
```bash
ros2 run rm_sentry_control patrol --ros-args --params-file src/hardware/rm_sentry_control/config/control.yaml
ros2 topic pub --once /mission/run std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /mission/run std_msgs/msg/Bool '{data: false}'
```

任务取消使用 Nav2 cancel；需要立即停止请发布 safety/estop=true。已增加三对三战术意图树 sentry_decision、自主策略适配器 sentry_strategy 与目标/友军输入交接 sentry_input，详见 [战术任务树](docs/战术任务树.md)（V0.1 实现）与 [整车战术](docs/整车战术.md)（V1.2 全自主·主动进攻方案）。策略适配器读取 `/match/state` 与 `/perception/contacts`，输出 `/strategy/state`（含防守点威胁、配置隧道路线决策和有界 `PURSUE` 目标）；输入交接将 `/vision/aim_status` 与感知接触匹配成 `/tactical/state`。行为树已有 `PURSUE` 分支与意图目标字段，以及 `defend_hold_s` 防守保持和 `Patrol` 的 `loop` 连续巡逻参数；仿真侧 `TacticalNavigation` 已有 `pursue_arena_json`、全局代价地图空闲/新鲜度门控和 `pursue_stop_distance_m` 保持点的动态 PURSUE 目标执行，真实车执行器仍未接入；`pursue_enabled` 与 `loop` 默认 false。意图树只发布任务/许可意图，真实裁判接入、语义地图、感知相机/自瞄发布者、实时路线确认和 Nav2 执行适配仍待联调。`tactical_tree` 已加入 `match_mode` 参数（默认 `true`，比赛模式忽略 `OPERATOR_GOAL`；调试需显式传 `match_mode:=false`），不自动运行旧 patrol 或执行射击。

参见 [接口与联调](docs/接口与联调.md)、[验证记录](docs/验证记录.md)、[第三方来源](THIRD_PARTY.md)。原有各模块目录保留，避免和参考源码混放。大地图、数据包、构建输出不进入 Git。

## V1.0 方案对齐

统一机体坐标为 base_link。使用标准 Nav2 启动文件，去掉参考车 fake_vel_transform，避免 MPPI 输出被重复旋转。新增 sentry_interfaces 消息包及独立 safety_supervisor，过洞动作采用反馈确认状态机。详见 [方案对照](docs/方案对照.md) 与 [安全接口](docs/安全接口.md)。

```bash
source install/setup.bash
python3 scripts/smoke_ros.py
python3 scripts/smoke_safety.py
python3 scripts/smoke_plugins.py
```

GitHub Actions 仅编译自有包并验证插件配置和通信，不代表完整 LIO/雷达/Gazebo 或整车验收。
