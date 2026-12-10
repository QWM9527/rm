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

已验证 ping、SSH 密钥登录及远端账户 rm（HOME=/home/rm）；VS Code Server 的管理连接与扩展宿主连接均已建立。Git 2.43.0 已安装，正式 checkout 已建立，main 跟踪 origin/main。已设置仓库级提交身份、仅允许快进拉取及 fetch prune。

工控机系统为 Ubuntu 24.04.5 LTS，尚无 ROS。当前导航工程面向 Ubuntu 22.04 / ROS 2 Humble，不能把本次远程连接验收视为 ROS 运行验收。后续单独决定容器隔离 Humble 或迁移系统/ROS 的路线。

工控机直连 GitHub 的首次测试超时，代码先通过 Windows 的已验证 checkout 生成 Git bundle，经 SSH 上传后恢复。后续同步保留完整提交历史：Windows 先推送并确认 GitHub，再传 bundle；工控机检查工作区干净后 fetch bundle 并仅快进合并。不拷贝 Windows GitHub 登录凭据到工控机，不自动配置全局代理或特权免密。

VS Code 工作区按源码、地图标定、运行数据分组。/home/rm/robomaster/README.md 为本说明的目录入口。需要系统安装时仍使用正常 sudo 验证；日常 SSH 与代码编辑使用普通用户密钥。
