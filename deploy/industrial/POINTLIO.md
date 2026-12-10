# Point-LIO 工控机静止基线

2026-12-10，使用与树莓派交接相同的 Point-LIO 提交 e85e79558cf746f6699888a54285fe48b3b0ac71，在 x86/Humble 工控机编译并完成真实静止测试。SDK/驱动沿用已验收的官方 Mid-360S 镜像。本轮未使用任何旧环境地图，不运行 GICP、Nav2、底盘或云台。

## 参数来源和边界

pointlio-static.yaml 来自交接包 mid360-offline-toolkit-20261202.tar.gz 内 config/point_lio.yaml，保留 acc_norm=1.0、IMU间隔0.005s及历史内部外参；关闭 path 发布和 TF 广播，关闭先验地图及PCD自动保存。内部外参仅为历史测试值，未在此轮证明为当前Mid-360S的准确标定，不可直接作为车体外参。运行期观察坐标为 camera_init/aft_mapped，不发布 map/odom/base_link 正式链。

Point-LIO 源码自身按 acc_norm 将加速度换算成内部单位，不在驱动和算法之间重复乘9.81。此前驱动中点云和IMU帧名不同，不能据名称直接猜测其实际物理关系；实车标定仍待完成。

## 构建和运行

固定来源见 pointlio-sources.repos。独立镜像上下文位于 ~/robomaster/staging/pointlio-image，含 point_lio/ 和 Containerfile.pointlio；使用 podman build --network=host --format=docker -f Containerfile.pointlio -t localhost/rm-sentry-pointlio:dev . 构建。编译限制单任务，保留来源许可证。

本次镜像 ID：1d392936ed2310c3a87b786562d8b2aa3f5a41e4a16bf2c3b02e7513416edbcc。

复验前先将雷达固定放稳，再执行：

```bash
cd ~/robomaster/sentry
bash deploy/industrial/pointlio-static.sh
```

使用独立 ROS_DOMAIN_ID=118、localhost DDS、Cyclone DDS；容器普通用户、无特权、源码只读。流程包含15秒预热和60秒静止观察，完成后自动停止驱动、LIO和录包。记录原始雷达/IMU及LIO输出，保存在 runtime/humble 下独立时间目录，不进入Git。异常有限值、坐标大于50m、相邻里程计跳变超过1m、输出中断等提前结束。静止初步检查门槛为0.2m和5度，仅作台架筛查，不是比赛验收标准。

## 本轮实测

- 75秒测试完成，STATIC_EXIT=0，测试容器已停止。
- 里程计与配准点云均719条、约10Hz，时间戳严格递增。
- 预热后600个位置样本，相对首个观察样本最大位移0.033790m、最大姿态变化0.300944度。
- IMU约200Hz，检查端统计受消息到达批次影响，本次墙钟接收速率203.11Hz，不据此推断硬件频率变化。
- 原始bag位于 ~/robomaster/runtime/humble/pointlio-static-20261210T013652Z/raw_bag，约297MiB；metadata.yaml已封口，SQLite quick_check=ok。录得731条雷达、14507条IMU、724条里程计和724条配准点云。录包和检查器启动/停止时间及队列不同，条数不相等，尚未完成回放一致性验证。
- 结果摘要见 evidence/pointlio-static-20261210.json，轨迹位于 runtime/humble/pointlio-static-trajectory.json；驱动、LIO、录包日志各自保存。

以上只证明一次短时静止基线。未验证绝对精度、移动轨迹、连续地图定位、失效恢复或长期混合负载，不能认为交接中长期发散问题已解决。

下一阶段应先离线回放该bag检查一致性，再在明确提示开始/结束的情况下做低速手持/台架移动测试；若要使用旧环境地图，必须先核对物理环境、environment_id和地图SHA256。

## 静止录包重算一致性（2026-12-10）

已完成上述bag的离线重算。复验命令 bash deploy/industrial/pointlio-replay.sh，或VS Code运行任务 Point-LIO: replay verified static bag (no lidar)。默认明确选择本次静止录包，ROS_DOMAIN_ID=119、模拟时钟、输入只读；仅回放 /livox/lidar 与 /livox/imu，不播放存储的里程计或配准点云。无需连接真实雷达，不启动驱动或执行器。

比较从数据库直接读取的实时里程计与重新计算的里程计：724条参考、721条重算；跳过共同起始15秒后，571个配对位姿覆盖56.9999秒。容许配对差20ms，实测这571对时间戳完全相同，两组时间戳严格递增。使用首个配对位姿确定唯一SE(3)坐标原点对齐，不缩放，也不通过整条轨迹拟合对齐。

配对位置差RMSE为0.021677m、最大0.042046m，最大姿态差0.438126度，初步静止筛查通过。摘要见 evidence/pointlio-static-replay-20261210.json，原始结果/日志/重算位姿位于 ~/robomaster/runtime/humble/pointlio-replay-20261210T121232Z。原始db SHA256为2717d8f410ca5f2d73ca1aae8a53554f37ed957eda7ab02b30f19d5294b446a3。

该结果只说明一份短时静止数据的重算一致性，不能代替独立真值、移动数据回放或长期稳定性测试。回放容器已结束，原始bag未修改。下一阶段仍需明确提示用户开始和结束，采集短程缓慢移动数据，再做连续轨迹、跳变、停止后漂移及回到起点的检查；不将闭合差称为绝对定位精度。
