# 双 MID-360 与双相机融合前端

独立运行的 Python 原型，尚未接入整车启动流程。仅使用模拟数据验证了融合核心。

| 分区 | 用途 |
| --- | --- |
| [core](core/fusion.py) | 点云拼接、投影、遮挡处理 |
| [ros2](ros2/ros_frontend.py) | 四路近似同步与消息发布 |
| [config](config/example.json) | 演示标定，禁止直接上车 |
| [tests](tests/test_fusion.py) | 无需 ROS 的离线测试 |
| [docs](docs/setup.md) | 实车配置、启动方法与输出字段 |

从仓库根目录运行（需要 Python 3 和 NumPy）

```sh
cd src/perception/fusion_frontend
python3 -m unittest discover -s tests -v
```
