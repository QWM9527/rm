# Ubuntu 24.04 基础仿真

本目录中的 `rm_sentry_sim` 为 ROS 2 Jazzy + Gazebo Harmonic 提供一个基础差速底盘和空场地，用于验证 Gazebo 界面、速度指令和里程计。它不代表实际哨兵的全向底盘，不包含雷达、地图、避障、Nav2、安全门控或比赛场地。

在 Ubuntu 24.04 系统终端中安装依赖：

```bash
cd ~/rm
sudo bash scripts/install_jazzy.sh
bash scripts/build_sim.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim basic_sim.launch.py
```

另开终端发送低速指令（Ctrl+C 停止发送）：

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}}'
```

此示例直接连接 Gazebo 差速底盘，停止发布后请关闭仿真，不能用于控制实车。原仓库 `simulation.repos` 引用的 RoboMaster 比赛仿真针对 Humble / Fortress，尚未移植或验证于 Jazzy / Harmonic。

## RMUL 2027 场地和整车外观（迁移中）

```bash
cd ~/rm
bash scripts/build_sim.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim rmul2027_preview.launch.py
```

此入口加载了用户提供的 Isaac Sim 场地几何和整车外观快照。场地有静态三角网格碰撞，整车目前是**静态外观**：四轮、滚子、悬挂、驱动和 ROS 控制均未迁移，不能行驶或用于导航。已按原资料转换场地颜色和车体材质，实际显示可能因渲染器和光照与原版有差异；位置及大小尚未逐项核对。

模型来源：用户提供的 `05_arena_teleop.zip`；`tools/import_isaac_visuals.py` 可从解压后的源目录重新导出，需 Python `usd-core` 和 `numpy`。生成的机器人网格约 103 MiB，因 GitHub 的单文件限制被 `.gitignore` 排除；重新克隆仓库后须用原始资料重新生成。

## 单轮测试台（实验性）

单轮测试台从 `gazebo_handoff.zip` 的中立数据构建，包括 26 个刚体、26 个关节、悬挂弹簧和 22 个滚子的凸包碰撞。质量、惯量及阻尼仍是来源资料中的暂定值。构建后可运行：

```bash
cd ~/rm
bash scripts/build_sim.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim single_wheel_bench.launch.py
```

关节状态可通过 Gazebo 话题 `/world/single_wheel_bench/model/single_wheel/joint_state` 观察。主轮试验控制器使用力矩限幅 0.3 N·m，话题为 `/model/single_wheel/joint/W1_Wheel/cmd_vel`，接收 `gz.msgs.Double`；此测试台没有命令超时，应在测试后明确发送零速度并停止仿真。

步长已调整为 1 ms。静止悬挂压缩约 10.83 mm，原 Isaac 参考约 9.93 mm，仍相差约 0.9 mm；两种物理引擎和碰撞参数尚未完全对齐。单独运行抬轮试验可使用：

```bash
ros2 launch rm_sentry_sim single_wheel_bench.launch.py lifted:=true
```

该模式把夹具固定在抬升 40 mm 的位置，是用于测试的固定工况，不是动态抬升控制。抬轮时发送目标 +3、−3、0 rad/s，实测轮速分别约 +3、−3、0 rad/s。发出轮速后需发送零速度再关闭仿真。

20 N 附加载荷测试可在单轮测试台运行时，用另一个已加载 Jazzy 环境的终端执行：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/rm
python3 src/simulation/rm_sentry_sim/scripts/check_suspension_load.py
```

脚本会清除该单轮模型上已有的持续外力，施加 20 N，再清除并检查回弹，应只在独立测试台运行。实测无载 10.829 mm、加载 16.249 mm、卸载回到 10.829 mm；额外压缩 5.420 mm，相对理想值 5 mm 约高 8.4%。允许范围为初步回归阈值，不是实物标定。

### 自动单轮时序

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim single_wheel_cycle.launch.py
```

仿真时间 0–2 秒无载，2–4 秒增加 20 N，4–6 秒卸载，6–14 秒抬起夹具；7–10 秒正转、10–13 秒反转、13–14 秒制动，14 秒后释放。滚子 01 在 9.2–9.3 秒和 9.6–9.7 秒分别施加正、负微小力矩。终端每秒输出夹具位移、主轮速度和悬挂位移。动作执行一遍，16 秒后保持零主轮目标，重启仿真可重播。

一次完整仿真验证中，加载前/加载时/卸载后的悬挂压缩约为 10.829/16.249/10.829 mm，抬升时夹具位移约 47.55 mm，主轮稳定在 +3 和 −3 rad/s，制动后接近零，释放后悬挂恢复。滚子微小力矩已加入，并按原始遥测中的 9.19、9.30、9.60、9.70、10.00 秒数据对比，最大相对转角误差约 0.00553 rad。

可重复运行滚子脉冲对比：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
python3 ~/rm/src/simulation/rm_sentry_sim/scripts/check_roller_response.py
```

脚本使用隔离的 Gazebo 服务进程，不影响正在打开的仿真；阈值仅用于检查迁移回归，不代表真实硬件验证。

**尚未完成**：摩擦与惯量标定、整车关节及导航接入。受载轮速和整车运动仍未验证，不能据此推断实车性能。

## 四轮底盘静置测试（实验性）

```bash
cd ~/rm
bash scripts/build_sim.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim four_wheel_test.launch.py
```

该模型根据用户提供的 Isaac 场景重建 97 个刚体和 96 个关节，包含四个悬挂、四个主轮、88 个被动滚子、滚子凸包碰撞和车架保护盒。车身质量、惯量和弹簧值沿用来源资料，尚未按实物标定；默认不连接任何电机指令。初始位置是平面测试场，不是比赛场。

静置抽样时四个悬挂压缩量约为 10.82–10.86 mm，间隔采样中车体位置保持基本稳定。四个主轮轴向与源参数的误差小于 1e-8。该结果只证明本次静置条件下的基本稳定性，不代表受扰动、驱动、避障或导航已验证。

网格颜色按每个刚体的一种主要材质近似显示，并非完整原始材质；车架碰撞也只使用原模型的简化保护盒。此静置入口不接收驱动指令；另见下方四轮驱动测试入口。生成的完整底盘网格约 210 MiB，已被 Git 忽略并保存在本机；重新克隆后须使用 `tools/import_full_chassis.py` 从用户提供的 `05_arena_teleop.zip` 解压目录重新生成。该工具需要 OpenUSD、numpy 和 scipy，场景的资源引用必须保持完整。


## 四轮驱动测试（实验性）

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim four_wheel_drive.launch.py
```

另开终端，以低速发布速度：

```bash
source /opt/ros/jazzy/setup.bash
# 前进；Ctrl+C 停止发送后控制器超时刹停
ros2 topic pub -r 20 /sim/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
# 横移：将 x 改为 y；旋转：使用 {angular: {z: 0.5}}
```

话题 `/sim/cmd_vel` 专供此 Gazebo 测试。控制器使用原始四轮运动学矩阵，轮速限幅 35 rad/s、力矩限幅 3 N·m；超过 300 ms 未接收命令时目标轮速归零。此超时采用主机单调时间，控制器只作用于仿真，不是实车急停或安全门控。

在独立无界面测试中，前进、横移、原地旋转的方向正确；停止发送命令后底盘停止。97 刚体接触仿真可能慢于现实时间，尚未进行定量速度标定。此入口为平地测试；比赛场地、定位、传感器和 Nav2 未接入，不能用作完整导航验证。


## RMUL 2027 场地驱动测试（实验性）

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim rmul2027_drive.launch.py
```

从与原 Isaac 场景一致的 `(-4, -2)` 位置出生，场地本身提供地面与障碍物碰撞。ROS 测试指令与上面的平地驱动测试相同，使用 `/sim/cmd_vel`。前进、横移、旋转和命令中断后停车均做过低速方向检查，尚未测试完整场地通过性。

提供碰撞简化的可选版本：`ros2 launch rm_sentry_sim rmul2027_drive.launch.py fast:=true`。它将 88 个滚子的凸包各简化为至多 64 个顶点，相对于原碰撞顶点的最大单侧凸包平面偏差约 0.822 mm；只能用于粗略的运动测试。两版都很慢：本机无界面间隔抽样，高精度版约 0.065 倍实时，简化版约 0.08 倍实时；图形界面、负载与硬件会影响结果。勿把墙钟时间直接当仿真时间。

场地形状、摩擦、轮地动力学及地图还未完成实物标定，传感器、里程计、定位、Nav2 和实车安全门控均未连接。`tools/build_arena_world.py` 可合成高精度场地，`tools/build_fast_arena.py` 可在已有四轮网格的基础上生成简化版。


## 雷达与里程计数据链（实验性）

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim rmul2027_sensors.launch.py
```

使用 `fast:=true` 可切换简化滚子碰撞。此入口保留 `/sim/cmd_vel` 控制，并额外提供：

- `/sim/scan`：二维 360° 虚拟激光扫描，360 条射线、5 Hz 仿真时间、0.35–12 m。虚拟位置为底盘上方 0.2 m，`sim_laser_link`；不是 Livox MID-360 的扫描模式。
- `/sim/ground_truth/odom`：Gazebo 模型位姿生成的真值里程计，世界固定的 `sim_odom` 到 `sim_base_link`，不是轮式里程计或定位估计，不能用于评价定位算法精度。
- `/tf`、`/tf_static`：仿真专用坐标系 `sim_odom → sim_base_link → sim_laser_link`，`/clock` 为仿真时钟。雷达位置为虚拟参数，不代表实车标定。

独立测试中扫描线均收到有效场地距离，车辆低速前进时真值位置与扫描均有变化。仍需完成 MID-360 三维点云、IMU、定位、地图与 Nav2 接入；启动真实定位系统时应避免重复发布相同 TF，且必须为所有相关节点配置仿真时钟。模型性能慢于实时，虚拟扫描的实际墙钟频率也会降低。

## 通用三维点云和 IMU（实验性）

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim rmul2027_lio_inputs.launch.py fast:=true
```

该入口默认不启动 RViz；需要查看二维预览时可显式加 `rviz:=true`。它在二维雷达和真值里程计基础上增加：

- `/sim/lidar3d/points`：通用规则扫描的 `sensor_msgs/PointCloud2`，180 × 8 条射线、5 Hz 仿真时间，坐标系 `sim_lidar3d_link`。
- `/sim/imu`：通用 `sensor_msgs/Imu`，100 Hz 仿真时间，坐标系 `sim_imu_link`。

两个虚拟传感器都暂定安装在车架上方 0.2 m；它们的安装位姿、噪声与协方差均未按实物标定。静止测试中 IMU 竖直加速度约 9.8 m/s²，点云包含有限坐标。

**不是 MID-360 仿真或完整 LIO。** 规则扫描模式不复现 MID-360 的非重复扫描；当前点云字段为 x、y、z、intensity、ring，没有逐点时间，不能假设可直接用于 Point-LIO。如需评估真实 MID-360 定位性能，仍需要明确驱动消息格式、逐点时间、扫描模式、时间同步和传感器外参。仿真慢于实时，墙钟频率会低于配置值。


## Point-LIO 仿真实验（不启动 RViz）

本机已经在 `external/sim_lio` 编译了原依赖锁定的 Point-LIO 版本，并使用仅含消息定义的 Livox 仿真包；它不提供真实雷达驱动。新的仿真输入节点会将 `/sim/lidar3d/points` 转为 `/sim/lio/points`，字段为 `x, y, z, intensity, time, ring`。每帧 Gazebo 点云是同时采样；所有点的 `time` 固定为 **1 微秒**，仅为绕过该版本 Point-LIO 的零时间回退逻辑，不是真实逐点采样时间。参数采用 PointCloud2/Velodyne 模式、秒为时间单位、虚拟 IMU/LiDAR 共位姿；这不模拟 MID-360。

终端一启动仿真传感器（默认不启动 RViz）：

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim rmul2027_lio_inputs.launch.py fast:=true
```

终端二启动 Point-LIO：

```bash
cd ~/rm
source scripts/use_sim_lio.sh
ros2 launch rm_sentry_sim point_lio_sim.launch.py
```

该独立环境**只用于仿真**，不要在连接真实 Livox 驱动的终端 source `use_sim_lio.sh`。如需重新准备该环境，可运行 `bash scripts/prepare_sim_lio.sh`：它使用工作区内的隔离消息包和用户目录中的 `pcl_ros` 副本，不会安装或修改系统驱动。

Point-LIO 输出 `/aft_mapped_to_init` 和 `/cloud_registered`，与 `/sim/ground_truth/odom` 属于不同坐标系；暂未发布 Point-LIO 的导航 TF，也没有接入 Nav2。一次短距离低速前进测试中，真值水平位移约 (0.1357, 0.0057) m，Point-LIO 约 (0.1409, -0.0018) m，位移差约 0.0092 m；采样不是严格同步，只用于检查数据链路，不代表定位精度或鲁棒性。传感器时间、噪声、运动畸变和实机外参均未标定。

## 云台临时外观预览

用户提供的 `34_gimbal_range_expansion.zip` 是独立云台，并没有底盘安装坐标。以下入口将其 332 个 CAD 网格作为**静态外观**，以云台源坐标原点相对车架 `(x, y, z) = (0, 0, 0.34)` m、旋转 `(0, 0, 0)` 的临时姿态显示：

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rm_sentry_sim rmul2027_gimbal_preview.launch.py fast:=true
```

此位置仅为看外观的假设，未核对安装孔、车头方向或真实高度。云台没有质量、碰撞、云台关节或电机控制，不能用于过洞、重心、动力学、遮挡和云台运动验证；底盘的 97 个刚体、96 个关节和运动控制保留。此预览入口不启动雷达、IMU 或 Point-LIO；原来的定位仿真入口没有覆盖。

源压缩包副本位于 `external/gimbal_source/34_gimbal_range_expansion.zip`，该目录和约 205 MiB 的生成网格不纳入 Git。需要重新生成时解压该压缩包，并用带 OpenUSD 和 NumPy 的 Python 执行 `tools/build_gimbal_preview.py <解压后的34_gimbal_range_expansion目录>`。改动临时高度时可指定 `--z`，重建后执行 `bash scripts/build_sim.sh`。精确安装坐标、云台运动学和物理参数确认后，须重建为真正的装配模型。

## 云台理想运动学姿态预览（实验性）

独立测试发现：默认 DART 和 Bullet Featherstone 后端无法直接建立此模型中多个父关节的闭环；普通 Bullet 测试的气弹簧滑动关节读数出现非有限值。`gimbal_skeleton_bench.sdf` 仅用于复现这些限制，**不是可用的云台动力学模型**。同步带约束、接触和执行器力矩均未完成迁移。

已建立理想几何运动学模型，保留四连杆、气弹簧轴线和 1:1 理想同步关系；它不计算质量、力、碰撞、摩擦或误差。独立姿态预览可指定角度并在 Gazebo 打开（这里的云台不连接到底盘）：

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# 偏航 0°、折叠 15°、俯仰 0°
ros2 launch rm_sentry_sim gimbal_kinematic_preview.launch.py yaw:=0 fold:=15 beta:=0
```

角度对应原资料中的软件目标范围：`yaw` −5°～5°、`fold` 0°～30°、`beta` −5°～5°；超出范围会被拒绝。这是静态姿态预览，换角度需重新启动，不是机械行程保证。用鼠标滚轮可拉近云台。生成的 `gimbal_preview/parts` 大文件未纳入 Git，重新生成需要先从源资料执行 `tools/export_gimbal_parts.py <解压目录>`，再运行 `bash scripts/build_sim.sh`。

执行 `python3 src/simulation/rm_sentry_sim/tools/check_gimbal_kinematics.py` 可将模型与用户资料中的 16 个 Isaac 端点比较；本次最大位置差约 0.008 mm、最大姿态差约 0.0067°，100 个随机目标的理想闭环残差均小于 1e-6 mm。这些只是与来源仿真的几何对照，不代表真实机构精度或碰撞安全。下一阶段需要专门处理闭环约束和同步带，完成运动、碰撞及力矩验证后才能考虑与底盘进行物理装配。

## 整车云台运动预览（实验性、纯外观）

此入口在原有可驾驶底盘上显示可动的云台外观。云台各零件跟随理想四连杆几何变化，安装位置是贴近车架主顶板的临时假设 `(0, 0, 0)` m；不添加云台质量、碰撞、真实关节、执行器或传感器，不能用于评估载荷、接触或真实控制效果。此入口不启动 RViz 或建图。

为避免与其他 Gazebo 场景的指令和时钟串扰，启动及发指令的终端使用同一个独立分区，例如：

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=rm_gimbal_motion
ros2 launch rm_sentry_sim rmul2027_gimbal_motion.launch.py fast:=true
```

另开终端，使用相同分区发送目标角度（依次为 yaw、fold、beta，单位度）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
export GZ_PARTITION=rm_gimbal_motion
ros2 topic pub --once /sim/gimbal_pose_deg geometry_msgs/msg/Vector3 '{x: 0.0, y: 15.0, z: 0.0}'
ros2 topic echo /sim/gimbal_state_deg
```

目标必须是有限数值，yaw 和 beta 范围各为 −5°～5°，fold 为 0°～30°；越界被拒绝并保留上一个目标。这是预览软件范围，并非机械极限。控制器按实际时间将速度限制至每轴不超过 10°/秒，避免低仿真速度导致预览等待过久。这个速度仅用于显示，不是电机速度。云台与底盘只在此预览入口组合，原建图和其他场景不受影响。无界面测试可使用 `gui:=false`；临时安装高度可通过 `mount_z:=0.02` 等参数调整（单位米）。

### 键盘调整云台预览

启动上面的整车云台运动预览后，在另一个交互式终端运行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
export GZ_PARTITION=rm_gimbal_motion
ros2 run rm_sentry_sim gimbal_keyboard.py
```

等待显示“已连接”后，按 `W/S` 增加或减少折叠角（每次 5°），`Q/E` 调整转向（每次 1°），`A/D` 调整俯仰（每次 1°），`R` 归零，`X` 退出。按键只改变云台外观目标；底盘仍使用 `/sim/cmd_vel`。程序首次收到云台状态后以该状态为初始目标，退出时保留当前目标。

### 键盘驾驶底盘

整车云台运动预览运行时，可在单独的终端使用 ROS 键盘遥控（与云台键盘控制分别占用一个终端）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
export GZ_PARTITION=rm_gimbal_motion
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/sim/cmd_vel -p speed:=0.15 -p turn:=0.4
```

在该终端保持键盘焦点：`i` 前进、`,` 后退，`j/l` 原地转向，`Shift+J/L` 左右平移；按住方向键让键盘持续发送，`k` 或空格停止，`Ctrl+C` 退出。底盘控制器约 300 毫秒没有收到速度指令后将目标速度设为零，车轮实际减速还受仿真动力学及实时率影响。此功能仅用于仿真。

### 在云台运动预览中启用雷达与 IMU

如需同时观察云台和使用通用仿真传感器，可新开一个场景：

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=rm_gimbal_motion
ros2 launch rm_sentry_sim rmul2027_gimbal_motion.launch.py fast:=true sensors:=true
```

先结束同一分区里旧的整车预览，再运行上述命令；否则可能出现同名场景和重复话题。此入口默认不启动 RViz。键盘控制方法与上面相同。它提供 `/sim/scan`、`/sim/lidar3d/points`、`/sim/imu`、`/sim/ground_truth/odom`、`/sim/lio/points`、仿真时钟和对应 TF，使用与“通用三维点云和 IMU”相同的传感器配置和 Point-LIO 适配器。

雷达和 IMU 暂定在底盘 `(0, 0, 0.2)` m；云台安装、雷达相对云台位置和传感器遮挡均未经标定或验证。GPU 雷达可能受到云台可视几何影响，不能把当前数据当成真实雷达遮挡或定位性能的验证。`/sim/lio/points` 使用模拟时间字段的兼容占位值，不是 MID-360 扫描或真实逐点时间。Gazebo 真值里程计也不是定位算法输出。

### 云台整车场景中的 Point-LIO 点云预览

启动前请关闭同一 ROS 域中其他会发布 `/clock` 或 `/sim/*` 的仿真场景；`GZ_PARTITION` 只隔离 Gazebo 通信，不会隔离 ROS 话题。整车传感器场景已运行时，在新的仿真专用终端执行：

```bash
cd ~/rm
source scripts/use_sim_lio.sh
export GZ_PARTITION=rm_gimbal_motion
ros2 launch rm_sentry_sim point_lio_sim.launch.py rviz:=true
```

RViz 的固定坐标系为 `camera_init`，显示 Point-LIO 的 `/cloud_registered` 和 `/aft_mapped_to_init`。点云视图仅保留最近 30 秒**仿真时间**的配准扫描用于观察，不是保存的全局地图，也不是二维导航地图；默认 `rviz:=false`。如需继续启动云台键盘或底盘遥控，请在各自终端使用与场景相同的 ROS 域和 Gazebo 分区。

一次独立无界面短距离测试同时命令云台折叠和底盘前进：Gazebo 真值水平位移约 `(0.0590, 0.0025)` m，Point-LIO 约 `(0.0598, 0.0063)` m，采样并非严格同步。已收到配准点云，但扫描稀疏、仿真速度低，且传感器遮挡和安装未校准；该测试只验证消息链路，不代表地图质量、实物精度或导航能力。

### 保存 Point-LIO 仿真点云

运行上面的整车传感器场景，在 Point-LIO 终端开启点云累积：

```bash
cd ~/rm
source scripts/use_sim_lio.sh
export GZ_PARTITION=rm_gimbal_motion
ros2 launch rm_sentry_sim point_lio_sim.launch.py rviz:=true save_map:=true
```

等 Point-LIO 完成初始化、移动采集后，在另一个终端保存：

```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /sim/save_pointcloud std_srvs/srv/Trigger '{}'
```

成功时返回文件路径，默认写入 `~/rm/sim_maps/point_lio_sim_<时间戳>.pcd`，可用启动参数 `map_dir:=/绝对路径` 改目录。该服务仅在 `save_map:=true` 时启用；没有收到点云时拒绝保存。保存器只接收 `camera_init` 坐标系的配准点云，以 0.1 m 体素保留代表点，最多累计 30 万个体素；达到上限后会提示并忽略新体素，重启清空内存。多次保存会生成不同文件，保存本身不清空内存。

PCD 是 Point-LIO 配准点云的仿真快照，不是二维占据栅格地图，也不含已验证的实物精度；当前传感器时间、遮挡与外参仍是近似值。结束程序前应主动调用保存，异常退出时内存中的未保存点会丢失。

### 较密的实验点云与转向速度

Point-LIO 的仿真配置可增加 `dense:=true`，将点过滤步长从 8 降到 2、体素尺寸从 0.2 m 改为 0.1 m：

```bash
source ~/rm/scripts/use_sim_lio.sh
export GZ_PARTITION=rm_gimbal_motion
ros2 launch rm_sentry_sim point_lio_sim.launch.py rviz:=true save_map:=true dense:=true
```

运行新进程前先结束旧 Point-LIO；若要保留旧进程中尚未保存的点云，先调用 `/sim/save_pointcloud`。一次同一场景对照中，发布的单帧点数由约 88 增至约 291，但这会增加 CPU 使用，只改善点的密度，无法修复虚拟雷达与车体的遮挡、IMU/雷达外参和时间未标定、建图漂移或慢仿真。`dense` 现在默认开启，可用 `dense:=false` 恢复稀疏配置。

键盘驾驶窗口中，`e` 每按一次把转向速度提高 10%，`c` 降低 10%；例如从 0.4 rad/s 连按 `e` 约 12 次变为约 1.25 rad/s，然后按住小写 `j/l` 原地转向。仿真运行远慢于实时，画面中的转向仍会变慢；不要将该参数用于实车。

## 35 号整车总装 Gazebo 预览

用户提供的 `35_vehicle_assembly.zip` 中，`vehicle_assembly.usda` 给出底盘、固定安装侧与云台的装配关系。该入口从组合后的 USD 按材质导出 933 个可见车架和固定安装件网格，隐藏来源中明确设为不可见的图传示意锥体；旧车架的轮组和滚子仍使用现有 Gazebo 网格。新云台采用来源 USD 中 `/World/Gimbal` 相对 `/World/Robot/Chassis` 的变换，约平移 `(0.0993734, -0.0374216, 0.0047)` m、yaw `-99.5338°`；实际计算使用完整 4×4 矩阵。新固定安装侧包含原云台 G04，因此不再重复显示旧 G04 网格。

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=rm_assembled35
ros2 launch rm_sentry_sim rmul2027_assembled.launch.py fast:=true sensors:=true
```

在另一个终端使用同一 `GZ_PARTITION` 运行 `ros2 run rm_sentry_sim gimbal_keyboard.py` 可控制纯外观云台；底盘键盘遥控、Point-LIO 和点云保存方法同上，分区改为 `rm_assembled35`。`sensors:=false` 可关闭传感器；`mount_z` 是在来源装配高度之上增加的临时偏移量。默认不启动 RViz。开启另一个仿真之前请停止其他使用同一 ROS 域和 `/sim/*` 话题的场景，以免相互干扰。

**迁移范围：** 新装配的可视车架、固定安装件和云台安装变换已导入，云台继续使用理想运动学驱动可视几何；底盘仍使用原 97 刚体、96 关节和约 20 kg 的 Gazebo 物理模型。新资料中 28 kg 总质量、云台刚体、闭环约束、皮带、碰撞和执行器力矩尚未迁移，不能用此预览验证整车重心、碰撞、过洞或动力学。普通雷达和 IMU 仍是旧的临时底盘传感器，未按新装配重新标定或验证遮挡。初步验证收到 1440 条点云射线和 IMU 数据、折叠目标 15° 到达，Gazebo 零件姿态与来源安装变换及理想解一致；赛场和复杂模型运行仍慢于实时。

源包保存在 `external/vehicle_assembly_source/35_vehicle_assembly.zip`，不纳入 Git。生成的 `assembly35/meshes` 约 404 MiB，也不纳入 Git。需要重建时把源包解压到临时目录，在安装了 OpenUSD Python (`pxr`) 和 NumPy 的环境中执行 `python3 src/simulation/rm_sentry_sim/tools/export_assembly35.py <解压后的35_vehicle_assembly目录>`，然后运行 `bash scripts/build_sim.sh`。原始资料的惯量、电机和摩擦亦为未标定的暂定值；来源中的 Isaac 测试结果不自动等同于 Gazebo 测试。

### 总装固定姿态等效质量测试（实验性）

`lumped_mass:=true` 将 35 号资料中固定安装侧及九个云台刚体在**零位**时的质量、质心和惯量，按坐标变换及平行轴定理合并到 Gazebo 的车架；四组轮系质量不变。等效车架约 24 kg、全车约 28 kg，合并后的车架坐标系质心约 `(0.02633, -0.00808, 0.14418)` m。该模式默认关闭，需要显式启用：

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=rm_assembled35
ros2 launch rm_sentry_sim rmul2027_assembled.launch.py fast:=true sensors:=true lumped_mass:=true
```

此近似可以测试静止负载对原底盘模型的影响，**不能计算云台运动时变化的重心、关节反作用力、碰撞、闭环、传动或力矩**；即使云台外观动作，惯量仍固定在零位。源资料中的 28 kg、各部件惯量和摩擦本身也未按实物标定。等效惯量对应原安装姿态，故该选项要求 `mount_z:=0`。启动其他相同 ROS 话题的场景之前先关闭当前场景。

独立无界面短测中，加载质量总和为 28 kg，低速前进约 0.10 m；位置和轮速有限，四悬挂测试后约为 14.0～18.6 mm，接近源模型 21.05 mm 上限。短时刻最大约 21.064 mm（超出约 0.014 mm），尚未验证长时间、转向、过洞或真实减振性能。计算记录位于 `assembly35/lumped_inertia.json`，可在已安装 OpenUSD Python 的环境中用 `tools/build_assembly35_lumped_inertia.py <解压后的35_vehicle_assembly目录>` 从原始数据重新生成。

关闭云台预览的 Gazebo 后，启动器会同步停止该场景的云台控制器和桥接进程，避免旧控制器继续发布姿态。应避免在同一个 `GZ_PARTITION` 内同时启动两个整车场景；不同 Gazebo 分区也不会隔离 ROS 的 `/sim/*` 话题。

### 35 号总装云台独立物理台架（研究用）

`tools/build_assembly35_gimbal_bench.py` 从 35 号 USD 总装和质量回读生成独立骨架台架（位于 `assembly35/gimbal_*_bench.sdf`）。它不包含整车、CAD 碰撞或可用于实车的电机标定。12 个源关节的最大初始锚点差约 0.00035 mm。可复现记录在 `assembly35/gimbal_bench_report.json` 和 `assembly35/gimbal_bench_observations.json`。

- 默认 DART 后端拒绝闭环中的 `ArmBase`、`ArmUWB`、`GasSlide`，原因是子连杆已有父关节。
- 删除三个闭环关节并用线性 mimic 替代部分角度关系的树形模型，在 DART 上提示不支持 mimic；在 Bullet Featherstone 上可启动。它仍缺少气弹簧滑块闭合，不是等价的完整机械模型。
- Bullet Featherstone 零重力、诊断控制器限幅 3 N·m 条件下，折叠目标由 0.1 到 0.2 rad，最终约 0.199998 rad，三个跟随关节最大角差约 1e-7 rad；期间最大折叠约 0.2301 rad，有超调。该力矩限幅不是源资料中暂定的 0.5 N·m 电机参数。
- 同一近似模型在 9.81 m/s² 下，即使将诊断控制器限幅设为 3 N·m，折叠关节测试时仍停在约 30° 上限，未跟随 0.1/0.2 rad 目标；测试中两处被移除铰点的最大几何偏差约 0.0052/0.0112 mm。这不能证明气弹簧、同步带或负载动力学正确。

因此这两个骨架台架不接入整车、不替代当前的可视运动预览；仍需解决重力下力矩/负载、气弹簧闭合、碰撞和引擎适配后才能做动态整车实验。Gazebo 官方说明 DART 为默认引擎，Bullet Featherstone 为可选引擎：[Gazebo Sim 8 物理引擎](https://gazebosim.org/api/sim/8/physics.html)。

## 35 号整车与物理云台（实验仿真）

此入口使用 35 号装配关系、分体惯量及云台关节，包含底盘驱动和可选模拟传感器。与上面的纯外观预览入口不同，此处云台部件参与物理仿真。先关闭同一 ROS 域中的其他仿真，避免 `/clock` 和 `/sim/*` 话题冲突：

```bash
cd ~/rm
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION=rm_assembled_physical
ros2 launch rm_sentry_sim rmul2027_assembled_physical.launch.py fast:=true sensors:=true
```

`fast:=true` 使用简化赛场；`sensors:=false` 关闭传感器，`gui:=false` 不打开界面。默认不启动 RViz。底盘与云台分别在新的终端控制：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
export GZ_PARTITION=rm_assembled_physical
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/sim/cmd_vel -p speed:=0.15 -p turn:=0.4
```

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
export GZ_PARTITION=rm_assembled_physical
ros2 run rm_sentry_sim gimbal_keyboard.py
```

底盘按住小写 `i` 前进、`,` 后退、`j/l` 转向，`k` 或空格停止；云台按 `w/s` 折叠/展开，`q/e` 转向，`a/d` 俯仰，`r` 归零。按键需要对应终端拥有焦点。仿真可能明显慢于实时，动作会慢；限于当前接触模型，转向速度不等于指令值。云台目标为 yaw ±5°、fold 0–30°、beta ±5°，目标斜坡分别为每仿真秒 1°、1°、0.5°；这是数值稳定用途，不是实车性能。

需要建图时，在整车场景之外另开终端：

```bash
cd ~/rm
source scripts/use_sim_lio.sh
export GZ_PARTITION=rm_assembled_physical
ros2 launch rm_sentry_sim point_lio_sim.launch.py rviz:=true save_map:=true mounted:=true
```

保存点云：`ros2 service call /sim/save_pointcloud std_srvs/srv/Trigger '{}'`。Gazebo 时间大幅倒退时，保存器会先归档已有点云，Point-LIO 会重启并从头初始化。点云发布者更换时也尝试自动分段；同时存在多个发布者时暂停累积。该检测依赖 ROS 发现状态，切换期间仍可能丢失点云，结束前应手动保存。保存失败时暂停新点累积，修复目录后再次调用保存服务。PCD 是配准点云快照，不是二维导航地图。

**已验证：** 106 刚体、105 关节总质量约 28 kg；真实控制链路中云台从零位到 `(yaw, fold, beta)=(4.5°,15°,4°)`、`(-4.5°,30°,-4.5°)` 并回零，测试未发现持续抖动，气弹簧端点最大偏差约 0.20 mm。底盘前进、平移和转向，以及同时运动的云台、雷达、IMU 和 Point-LIO 点云链路均经过仿真测试。保守碰撞盒与墙体发生过实际接触测试。界面和场景负载较大，速度取决于电脑配置。

**关键近似：** Gazebo Bullet Featherstone 使用树形关节和理想 mimic 替代原始闭环、同步带；气弹簧端点使用带限力的柔性约束，来源资料的气弹簧力为 0 N，未模拟真实气弹簧助力。源碰撞体以保守包围盒近似，滚子接触以球体近似，全车自碰撞关闭。电机力矩、摩擦和源模型惯量均未按实物标定。三维激光雷达位于 CAD MID-360 上部外壳包围盒中心近似位置，IMU 仍为临时安装位置；雷达坐标轴、遮挡和逐点时间未校准，并非真实 MID-360。该场景适合控制和传感器链路试验，不能据此证明实物动力学、碰撞安全、地图精度或自主导航性能。


### 转向漂移与默认建图配置

转向测试发现稀疏配置下 Point-LIO 可能严重发散，即使车体静止也可能估计出持续移动。Point-LIO 启动器现在默认使用 `dense:=true`；启动前请保持车辆静止等待 IMU 初始化。一次自动低速试验中，转向结束后车辆真实航向约 0.46 rad，Point-LIO 约 0.46 rad（采样存在时间差）；直行估计有延迟和误差，地图仍未验证长时间或高速度漂移。虚拟雷达仅 5 Hz、8 线、每线 180 射线，传感器位置、遮挡、时间和实物参数未标定，不可把此结果当作真实建图或导航精度。


35 号物理入口的三维雷达原点取 MID-360 上部外壳 CAD 包围盒中心，相对底盘 `(0.05575972, -0.16627114, 0.15428337)` m；该上壳中心是近似的扫描中心，CAD 未提供实际光心或坐标轴。来源中 Yaw1 安装组件固定合并至底盘，雷达随底盘而非活动云台转动。IMU 暂留 `(0,0,0.2)` m，`mounted:=true` 将两者平移差用于 Point-LIO；当前雷达坐标轴暂与底盘平行，不等同已经标定的 MID-360 朝向或内部 IMU。二维雷达仍位于旧的临时坐标。其他预览场景应使用默认 `mounted:=false`。

### 雷达车体遮挡诊断

35 号物理场景可加 `lidar_ignore_robot:=true`，将整车视觉网格从三维雷达渲染中排除，普通画面和物理碰撞不变。这是用于对比的理想化近似：雷达将看穿整车，包括实际可能遮挡视线的部件，不能用于验证实物遮挡和感知安全。默认 `false`。

一次隔离仿真、低速前进后转向并停止的试验中，开启该选项后，水平位置最终与真值相差约 1 cm，航向相差约 0.002 rad；相同动作的先前测试约有 15 cm 位置误差。两次测试独立运行、样本量小，不代表所有场景表现或真实 MID-360 精度。0.5 m 与 1 m 盲区对照仅显示有限改善，且较大盲区会丢失近距环境，保留原 0.5 m。

随后在同一模式下执行两段低速直行、两次相反方向转向和停稳。起终点水平净位移约 0.47 m，将起点位姿对齐后，Point-LIO 最终位置误差约 0.010 m、航向变化误差约 0.0008 rad；采样并非严格同步，属于单次短距离测试，不能推断长距离建图精度。

## 二维仿真建图（真值里程计试验）

在 35 号物理场景启用 `sensors:=true` 后，可在新终端启动：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
ros2 launch rm_sentry_sim slam_2d_sim.launch.py
```

此流程用 `/sim/scan` 通用二维虚拟雷达和 Gazebo `/sim/ground_truth/odom` 对应的 `sim_odom → sim_base_link` 真值变换，SLAM Toolbox 发布 `/map`、`sim_map → sim_odom`。显示窗口使用占据栅格生成的标记，避开部分显卡的 RViz Map 着色器问题；只显示已观测到的空闲和占据单元。与 Point-LIO 的 `camera_init` 三维点云为两条独立链路，当前未融合，二维雷达也不是 CAD MID-360 仿真。

缓慢移动采样后保存（新文件名避免覆盖以前的地图）：

```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/rm/sim_maps/arena_2d_new --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0
```

已验证 242×162、0.05 m/格的地图能保存为 PGM/YAML，并由 Nav2 地图服务器重新加载。只有有限路线采样，未知区域仍然多；当前依赖 Gazebo 真值，不证明 Point-LIO 定位、自主导航、真实雷达遮挡或实车地图精度。Gazebo 重置时间或重启后应重启二维 SLAM，避免混合不同仿真时段地图。使用地图前还需要独立定位、障碍物传感器和导航链路验证。

### 持续显示三维点云地图

`point_lio_sim.launch.py rviz:=true save_map:=true mounted:=true` 会累积 Point-LIO 配准点，并每 3 秒发布 `/sim/lio/map` 给 RViz 显示；点云按 0.1 m 体素去重，默认最多 30 万点。与只显示最近扫描不同，窗口显示本次累计地图。`save_map:=false` 时窗口仍显示最近 30 秒配准扫描，且没有点云保存服务。

`/sim/save_pointcloud` 把当前累计点云写为 PCD，正常保存不清空累计；仿真时间倒退或 Point-LIO 发布者更换时按已有保护逻辑分段。恢复 `initial_pcd` 仅用于同一个仍在运行、坐标系未重置的 Point-LIO 进程，不能跨重启直接合并，否则坐标不一致。虚拟雷达为稀疏通用模型，当前可视化与保存的是三维点云，不能据此保证完整场地覆盖或实物精度。

### 宽视野三维采样试验

物理场景可添加 `wide_lidar:=true`，将通用虚拟雷达改为水平 360 × 垂直 16 条射线，仰角从约 −0.4 到 +1.0 rad；配套 Point-LIO 需 `dense:=true mounted:=true wide_lidar:=true`。例如：

```bash
ros2 launch rm_sentry_sim rmul2027_assembled_physical.launch.py fast:=true sensors:=true lidar_ignore_robot:=true wide_lidar:=true
# 新终端 source scripts/use_sim_lio.sh 后：
ros2 launch rm_sentry_sim point_lio_sim.launch.py rviz:=true save_map:=true mounted:=true wide_lidar:=true
```

一次短测确认每帧 5760 条射线、约 1970 个有效点；其他射线没有命中当前低矮场地的可见几何。自动前进、转向并停稳后，真值水平位移约 `(0.129, -0.012)` m，Point-LIO 增量约 `(0.130, -0.013)` m，航向变化相差约 0.001 rad；样本短且时间未严格同步。较高点数和宽视野会增加计算负载，这仍是瞬时发射的通用模型，不能代表真实 MID-360 扫描模式或精度。`lidar_ignore_robot:=true` 会忽略车体自身遮挡，结果只用于理想化建图试验。现有赛场中高处几何较少，宽视野并不保证高处点云；不同运行的 Point-LIO 坐标系不能直接合并。

三维累计地图窗口默认订阅 `/sim/lio/map_no_floor`：按地图中点数最多的高度带，隐藏该高度上下 6 cm 的点，减少地面回波圆圈。它是简单的显示近似，在地面倾斜、障碍物点最多或楼层高度变化时可能误隐藏低矮物体，或不能去掉所有地面。`/sim/lio/map` 和保存的 PCD 保留完整点云；Point-LIO 输入不受影响。在 RViz 的 PointCloud2 Topic 中改为 `/sim/lio/map` 可显示未过滤点云。

### 仿真真值辅助的三维场景地图

物理场景的 `navigation_base:=true` 为试验性简化底盘：去除 96 个车轮、滚轮和悬挂链接，保留固定外观，用四个支撑球及直接底盘速度驱动代替车轮动力学。隔离测试确认前进和横移，但靠近场地凸台时车身高度明显异常，障碍物接触、转向及速度精度尚未验证，因此暂不能用于可靠导航或替代默认底盘。仿真结果不代表真实动力学。

Mid-360S 近似采样可在新启动的物理场景使用 `mid360s_approx:=true`：

```bash
export GZ_PARTITION=rm_assembled_physical
ros2 launch rm_sentry_sim rmul2027_assembled_physical.launch.py fast:=true sensors:=true lidar_ignore_robot:=true mid360s_approx:=true fold_limit_deg:=80 fold_rate_deg_s:=2
# 另一个终端 source ROS 和工作区后，新建高分辨率地图：
ros2 launch rm_sentry_sim truth_3d_map.launch.py voxel_size:=0.05
```

此配置按 10 Hz、500×40 射线和垂直 −7°～52° 生成规则网格，标称每秒 20 万射线，实际有效回波取决于场景；40 条固定水平线是简化近似，并非厂家扫描模式的证明。其扫描轨迹、逐点时间、噪声和遮挡不等同于真实 Mid-360S。`lidar_ignore_robot:=true` 会忽略车体遮挡。0.05 m 体素比旧的 0.1 m 地图更密，需要重新采集；不要把旧地图直接作为新雷达配置的初始地图。点云和物理仿真负载增加，实际帧率需运行时测量。

当 Point-LIO 因接触或动作发散时，可使用仅限仿真的替代入口：

```bash
source /opt/ros/jazzy/setup.bash
source ~/rm/install/setup.bash
ros2 launch rm_sentry_sim truth_3d_map.launch.py
# 另一个终端保存：
ros2 service call /sim/save_truth_map std_srvs/srv/Trigger '{}'
```

此入口把同时刻的 `/sim/lidar3d/points` 与 `/sim/ground_truth/odom` 配对（最近样本误差不超过 75 ms 仿真时间），使用 CAD 外壳中心近似位置将点投到 `sim_odom`，以 0.1 m 体素累计。PCD 标明了使用 Gazebo 真值。时钟回退后会暂停累积、保留数据供保存；不能把其他世界或其他坐标系的点云合并。可用 `initial_pcd:=/绝对路径` 恢复该程序生成的点云，但仅在场地、世界原点、传感器模型及安装完全未变时有效，程序无法自动验证世界一致性。RViz 隐藏主要地面高度带，保存的 PCD 包含地面；车体遮挡若使用 `lidar_ignore_robot:=true` 则被理想化忽略。

### 大角度云台折叠试验

物理场景可显式设置 `fold_limit_deg:=55`（默认仍为源模型 30°）；如使用键盘工具，设置 `--fold-limit 55` 与场景一致。隔离台架测试中 q1 达到 60°，气弹簧滑块约 −10.90 mm，接近源模型 −11.20 mm 下限；隔离整车在 55° 稳定时滑块约 −10.09 mm、气弹簧连接误差约 0.21 mm。测试使用简化闭环、理想传动及限力柔性约束，且全车自碰撞关闭，源软件范围仍是 0–30°。超过 30° 是未经真实机构、自碰撞及实物标定验证的仿真试验，不得作为实际机械安全范围。

三维采集的快捷底盘遥控可在终端运行 `bash ~/rm/scripts/teleop_sim_fast.sh`：`i`/`,` 前后，`j`/`l` 转向，`a`/`d` 左右平移，`k` 或空格停止；默认线速度 0.4 m/s、角速度 1.2 rad/s 是仿真指令，并非实测速度。保留终端焦点并持续按键发送；底盘约 300 ms 未收到指令会将目标置零。

可以用 `python3 src/simulation/rm_sentry_sim/tools/audit_truth_3d_map.py <sim_truth_3d文件.pcd> --output <报告.json>` 将真值辅助点云与当前赛场 OBJ 进行可复现的近似检查。报告含点云范围、按面积随机采样的场地表面最近距离和每 1 米网格的点数；它不能证明遮挡区已覆盖，也不衡量实车定位精度。

如果 Gazebo 场景仍在运行但所有原场景 ROS 桥接和静态 TF 进程均已退出，可先检查 `ps -ef | rg 'ros_gz_bridge|static_transform_publisher'`，确认没有相同桥接后执行 `source /opt/ros/jazzy/setup.bash; source ~/rm/install/setup.bash; export GZ_PARTITION=rm_assembled_physical; ros2 launch rm_sentry_sim restore_physical_bridges.launch.py`。此恢复入口不会启动或重置 Gazebo，也不恢复已经退出的云台控制器；不要与原桥接同时启动，以免重复消息及 TF。
