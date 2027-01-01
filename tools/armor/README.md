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

绿色 QUAD 表示从 LED 外轮廓凸包拟合四角，橙色 BOX 表示拟合失败，回退到水平框。白点是原始交点，青点和坐标是自适应平滑结果。缺测清空滤波，位移超过框高约 27% 时直接更新。NCC 是模板相关度。视频文件显示源帧率，preview.py 显示实时处理帧率。CSV 保留 x/y 外接框中心，追加 mode、raw_x/raw_y 和 filtered_x/filtered_y。小目标和倒角会影响拟合，四角是灯框估计值，不能直接当作机械外壳角点测距。

## 多装甲模式

安装额外依赖 scipy（用于匈牙利匹配）。多目标摄像头预览已成为 preview.py 的默认模式，原单目标视频分析继续使用 armor.py。

```sh
python3 tools/armor/preview.py
python3 tools/armor/multi.py ~/下载/160877939.mp4 --color both --output multi
python3 -m pytest -q tools/armor
```

红蓝框分别对应检测的颜色。#8 R1 表示第 8 条局部轨迹，红方 1 号装甲。Panels 是本帧已确认且可见的板数，同一台车可以有多个框。每帧每块可见板在 CSV 中占一行，空帧 count 为 0。x/y 是滤波中心，raw_x/raw_y 为原始中心，均以像素计。

新目标要求模板相关度至少 0.62，连续匹配三帧才显示。按颜色、图案、预测位置和尺寸做一对一分配。遮挡时不画预测框，约 0.15 秒后释放轨迹。长期遮挡、完全重叠或换面可能更换 ID。实拍回放只覆盖同车红方 1 号，另有红蓝四类合成图案和模拟交叉、遮挡测试。

### 四角防抖

单目标和多目标都先用灯框边线估算交点，再对齐四角顺序，分别平滑整体位移和形状变化。四角相对上次显示位置的最大位移小于框高的 5%（上限 1.2 像素）时保持不动，因此缓慢移动可能出现轻微滞后。大幅移动直接更新，缺测清空角点历史。多目标回放可加 `--compare`，洋红色细线为原始轮廓拟合，红蓝粗线为稳定后的结果。

亚像素细化只处理目标附近的原始红色或蓝色通道。沿每条边中间 60% 选取 13 个采样位置，按 0.25 像素间距沿法线插值，根据亮度上升梯度估算灯框外缘。边缘支撑不足、越界或四边形形变过大时沿用原拟合。采样间距不代表实测定位精度。
