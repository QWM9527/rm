# RMUL 2027 3V3 单局离线复盘

[组委会赛季概述](https://www.robomaster.com/zh-CN/robo/college-league)列出步兵、重装、哨兵。按概述，战场控制程度较高的一方可使对方控制度下降，先使对方控制度归零的一方获胜。[规则中心](https://bbs.robomaster.com/wiki/20204847)的完整手册条款本次未能核实，暂不推算单局时长、扣减速率、超时或同分结果。

## 核对范围

- [ACE](https://github.com/ACE-Algorithm/ACE_RM26_CustomClient) 的 proto/messages.proto 有局号及阶段，属于旧赛季。
- [复旦客户端](https://github.com/ClearWei/RM26_Client) 的本地扩展 src/rmul2027/HudData.cpp 按阵营映射累计控制度。扩展仅指本地版本。
- [北航 Transistor](https://github.com/BUAA-Transistor-alg/RM2027-CustomTerminal-CommunicationBackend) 的 V1.0.0 变更说明记录了累计控制度和结算原因编号变更。累计值不能当作剩余控制度。
- PolarBear d111b63 和 TARS a2f48a9 仅核对项目说明，均为 2025 项目。HUST 本地副本无有效 HEAD，未纳入。以上为抽查。

## 使用

在本目录运行 python -X utf8 review.py example.csv 和 python -B -m unittest。示例为虚构片段，每局单独使用一个 UTF-8 CSV，按记录顺序填写。

- remaining_s 为剩余整秒，可重复。校时回升时分文件记录。
- 双方比分及累计控制度按红、蓝顺序分别填非负整数。未知值留空，零保留。工具不补算缺失值。
- infantry、heavy、sentry 分别填写三类机器人的复盘负责人，可用代号。换人时更新对应列，其他人沿用原值并逐行填写。
- result 仅末行可填红胜、蓝胜、平局或作废。以上为本工具记录标签。未收到裁判结算时留空。

仅处理本地文件，不连接 ROS 或车辆。
