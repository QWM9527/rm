# 新版 LED 装甲视觉跟踪

仓库根目录运行，依赖 Python 3、numpy 和 opencv-python。

```sh
python3 tools/armor/armor.py ~/下载/160877939.mp4 --color red --target 1 --output replay
python3 -m pytest -q tools/armor/test_armor.py
```

视频路径可换成相机编号 0。支持 red / blue，目标可选 1、3、base、outpost，默认从所有类别中选择一个。用 prepare.py 依次传入附录中 1/3、基地/前哨站两页可重建 templates.npy。

按颜色提取外框，归一化后比较内部亮度模板。连续三帧建立跟踪，允许在邻近的同车装甲间换板。短暂漏检保留身份约 120 ms，缺测不输出坐标。CSV 帧号从零开始，track 是跟踪身份，observed 是本帧识别结果，similarity 是最高模板相关度，非概率。x/y 为画面左上角起算的框中心像素，w/h 为像素宽高。只做单目标图像跟踪，多车靠近可能串号。无测距、云台控制和 ROS 发布。

参考 [同济 SuperPower](https://github.com/TongjiSuperPower/sp_vision_25) 和 [杭电 PHOENIX](https://github.com/HDU-PHOENIX/rm_auto_aim)。本目录独立实现，未引入外部模型或代码。回放素材参与调参，蓝色只做合成测试。

## 摄像头验证

在仓库根目录运行以下命令，每次只开一个程序。

- `python3 tools/armor/preview.py` 打开摄像头 0 实时预览。绿色框内的黄色对角线交点为青色中心点，旁边显示像素坐标。按 Esc 退出。需要带窗口支持的 OpenCV。
- `python3 tools/armor/live_test.py` 对红方 1 号做 15 秒测试，在当前目录覆盖写入 live.csv，输出实际帧率、连续锁定帧数和横向范围。程序不保存画面。

中心点取自当前装甲的水平外接矩形。斜视时它可能偏离装甲的物理中心，旋转换板时也会跳动。下一步建议用独立实拍数据标注四角，比较外接框中心与透视四边形对角线交点的误差。
