# 新版 LED 装甲视觉跟踪

[项目交接文档](HANDOVER.md) · 视觉分支 `codex/armor-vision`

## 快速开始

新环境可按以下步骤安装。已有仓库请跳过克隆，在仓库根目录运行后续命令。预览需要 Linux 桌面和支持 GUI 的 OpenCV。

```sh
git clone --branch codex/armor-vision --single-branch https://github.com/QWM9527/rm.git
cd rm
python3 -m venv .venv
. .venv/bin/activate
python3 -m pip install numpy scipy opencv-python pytest
python3 -m pytest -q tools/armor
python3 tools/armor/preview.py
```

视频不随仓库分发。下文示例路径请换成自己的视频。输出前缀会生成同名 MP4 和 CSV，重复运行可能覆盖旧文件。

## 单目标回放

```sh
python3 tools/armor/armor.py ~/下载/160877939.mp4 --color red --target 1 --output replay
python3 -m pytest -q tools/armor/test_armor.py
```

视频路径可换成相机编号 0。支持 red / blue，目标可选 1、3、base、outpost，默认从所有类别中选择一个。用 prepare.py 依次传入附录中 1/3、基地/前哨站两页可重建 templates.npy。

按颜色提取外框，归一化后比较内部亮度模板。连续三帧建立跟踪，允许在邻近的同车装甲间换板。短暂漏检保留身份约 120 ms，缺测不输出坐标。CSV 帧号从零开始，track 是跟踪身份，observed 是本帧识别结果，similarity 是最高模板相关度，非概率。x/y 为画面左上角起算的框中心像素，w/h 为像素宽高。只做单目标图像跟踪，多车靠近可能串号。无测距、云台控制和 ROS 发布。

参考 [同济 SuperPower](https://github.com/TongjiSuperPower/sp_vision_25) 和 [杭电 PHOENIX](https://github.com/HDU-PHOENIX/rm_auto_aim)。本目录独立实现，未引入外部模型或代码。回放素材参与调参，蓝色只做合成测试。

## 摄像头验证

在仓库根目录运行以下命令，每次只开一个程序。

- `python3 tools/armor/preview.py` 打开摄像头 0 实时预览。红蓝实线表示当前装甲，青点表示中心，绿色虚线表示预测位置。按 P 切换虚线，按 Esc 或 Q 退出。需要带窗口支持的 OpenCV。
- `python3 tools/armor/live_test.py` 对红方 1 号做 15 秒测试，在当前目录覆盖写入 live.csv，输出实际帧率、连续锁定帧数和横向范围。程序不保存画面。

单目标回放中，绿色 QUAD 表示从 LED 外轮廓凸包拟合四角，橙色 BOX 表示拟合失败，回退到水平框。白点是原始交点，青点和坐标是自适应平滑结果。缺测清空滤波，四角整体位移超过框高约 20% 时直接更新。NCC 是模板相关度。视频文件显示源帧率，preview.py 显示实时处理帧率。CSV 保留 x/y 外接框中心，追加 mode、raw_x/raw_y 和 filtered_x/filtered_y。小目标和倒角会影响拟合，四角是灯框估计值，不能直接当作机械外壳角点测距。

## 多装甲模式

多目标关联使用 SciPy，快速开始已包含该依赖。多目标摄像头预览已成为 preview.py 的默认模式，原单目标视频分析继续使用 armor.py。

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

### 移动预测框

摄像头预览及 multi.py 回放默认用绿色虚线和箭头标出约 100 ms 后的装甲位置。按 P 切换预览预测框。回放用 `--predict-ms 150` 调整时长（0 关闭，最大 500）。预测仅用于显示，CSV 仍记录当前观测。根据每条轨迹最近的中心位移做匀速外推，保持当前形状。刚出现、缺测、移动过小或检测到反向时暂时隐藏。快速转弯、换面或帧率波动会带来误差。

### 离线回放数据核验

在仓库根目录依次运行。第二步必须用同一视频和第一步生成的评估日志。

```sh
VIDEO="$HOME/下载/160877939.mp4"
python3 tools/armor/evaluate_forecast.py "$VIDEO" --output forecast_errors.csv
python3 tools/armor/audit_replay.py "$VIDEO" forecast_errors.csv > replay_audit.json
```

评估 CSV 中 matched 表示后续帧有同 ID 观测，missing 表示找不到，end 表示超出片尾。hold_px 和 forecast_px 分别记录沿用当前位置和使用预测位置时的像素误差。评估使用标称帧率换算帧数，变帧率素材存在时间偏差。

JSON 汇总媒体帧间隔和日志计数。重复或越界的日志项会报错。matched_fraction 只统计 matched 与 missing，不能解释为定位准确率。解码器时间戳异常需要用容器 PTS 交叉核查。
