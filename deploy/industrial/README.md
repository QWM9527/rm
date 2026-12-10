# 工控机远程开发

目标：`rm@192.168.10.111:22`，本机 SSH 别名 `rm-industrial`。

## 连接

先保证网络能访问工控机。执行 `ssh rm-industrial`，首次连接核对工控机 SSH 主机指纹后接受。若现有密钥未授权，首次需要账户密码登录，再将本机 `~/.ssh/id_ed25519.pub` 追加到工控机 `~/.ssh/authorized_keys`。只传公钥，私钥保留本机；不启用 root SSH 或免密码 sudo。

VS Code 已有 Remote SSH 扩展，打开本目录 `industrial.code-workspace`。此工作区依赖本机 SSH 配置，不存密码或私钥。

## 目录约定

- `/home/rm/robomaster/sentry`：唯一正式代码 checkout，origin 为 `QWM9527/rm`。
- `/home/rm/robomaster/runtime/logs`、`runtime/bags`：运行日志与录包。
- `/home/rm/robomaster/assets/maps`、`assets/calibration`：地图与标定数据，独立于源码。

连接验证后，以 rm 用户执行 `bootstrap_remote.sh` 初始化目录。脚本只克隆不存在的目录，保留已有代码，不自动 pull/reset，也不启动 ROS、电机或系统服务。目录中的工控机工作区以 /home/rm 为账户主目录；首次登录后必须核实实际 HOME，若不同则更新工作区 URI。

修改前检查 Git 状态；独立功能分支开发、测试后提交；大地图、录包、模型与构建产物不提交。不将 Windows/WSL 构建目录复制到工控机，首次在目标系统重新构建。部署前记录提交号及本机配置位置。

## 首次验证状态（2026-12-10）

本机已有 SSH 密钥与 VS Code Remote SSH。已添加别名并打开远程工作区；当时电脑地址 192.168.8.5，目标 IP ping 超时，TCP 22 和 SSH 均超时，因此尚未验证远端账户、主机指纹、SSH 授权及目录部署。网络恢复后需要更新此记录，不应将本文件视为已连接成功的证明。
