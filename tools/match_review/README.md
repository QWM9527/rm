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

## 单局管理模块

双击 demo.html，选左侧事件查看原始行号、阶段变化、分工交接、提示与当时的比分。round.csv 是虚构演示，不规定比赛时长。页面包含完整记录，分享前请检查姓名和备注。

以下是复盘工具内部约定，未对应官方协议枚举。所有输入均为人工整理的离线事件。无网络、ROS 或车辆输出。

```mermaid
stateDiagram-v2
    [*] --> 准备中 : 准备
    准备中 --> 准备中 : 检查
    准备中 --> 比赛中 : 开始
    比赛中 --> 比赛中 : 记录或校时
    比赛中 --> 暂停中 : 暂停
    暂停中 --> 暂停中 : 记录或校时
    暂停中 --> 比赛中 : 恢复
    准备中 --> 待结算 : 结束
    比赛中 --> 待结算 : 结束
    暂停中 --> 待结算 : 结束
    待结算 --> 已结算 : 结算
    已结算 --> [*]
```

每行在原有九列之前增加 event 和 note。每行重复填写完整快照，空白表示未知。准备阶段的时间独立于开始事件。比赛中倒计时可以不变或下降，暂停后到恢复时以及结束后到结算时保持不变。比赛中和暂停中允许有备注的校时。暂停和恢复必须由事件确认。结算行必须填结果，其他行不得填。结束可以早于零秒。未完结的记录也能回放。

处理顺序为校验事件与字段、校验时钟、对比负责人、记录缺项、选择管理分支。错误会中止整份导出。校时分支单独显示，保留原阶段。缺项只作提醒。判断历史按行重放，可用 JSON 中的 line 回查原表。

在此目录运行以下命令，HTML 输出须用新文件名。原有 review.py 继续读取 example.csv。

```shell
python -X utf8 -B match.py round.csv --html my-round.html
python -X utf8 -B match.py round.csv
python -B -m unittest
```
