# 两台 MID-360 与两路相机的融合前端

在 fusion_frontend 目录安装 NumPy 后运行 python -m unittest discover -s tests -v。示例为虚构的前后相机和左右雷达，仅供离线测试。

## 接车

1. 在已加载 ROS 2 环境的 Linux 主机准备 rclpy、sensor_msgs_py、sensor_msgs、std_msgs、message_filters、cv_bridge 和 NumPy。
2. 将 config/example.json 复制为 car.json。topics 和 frames 按雷达0、雷达1、相机0、相机1排列，分别填写实际话题和消息头 frame_id。两路雷达要求 PointCloud2，xyz 为 float32，单位米。Livox CustomMsg 需另行转换。相机要求已去畸变的彩色 Image。
3. lidars 和 to_base 都是从传感器到车体的 4×4 齐次矩阵，平移单位米。相机使用校正后的光学坐标系，右下前为 XYZ。size 为宽高，intrinsics 为校正后 fx fy cx cy。独立投影，无需双目重叠。
4. 核对传感器时间基准、实测外参、距离过滤范围和配对窗口后将 demo 改为 false。运行 python3 -m ros2.ros_frontend car.json。先用静止录包检查不同距离处轮廓投影，确认后再检查运动录包。
5. 四路齐全且时间跨度小于 slop_ms 才输出。无输出先核对 frame_id、话题频率、时间戳和 QoS。默认 15 ms 是试验值。近似配对无法修正时钟偏差。

## 输出与边界

- /fusion/points 为车体系 PointCloud2，时间取第一台雷达，字段 x y z r0 g0 b0 r1 g1 b1 均为 float32。颜色取值 0 到 255，-1 表示该相机没有对应颜色。点云做拼接，未去重。
- /fusion/depth0 和 /fusion/depth1 为各自图像时间的 32FC1 稀疏光轴深度图，单位米，缺失为 NaN。只保留像素处最小深度。
- 假定刚性安装，输入应已完成运动补偿。旋转支架需按时间查询动态外参。此版本未做逐点去畸变、语义检测、跟踪或定位。ROS 2 接口尚未在目标机验证。
