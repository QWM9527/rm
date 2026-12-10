# 工控机 Humble 运行环境

阶段目标：在 Ubuntu 24.04 工控机中使用 rootless Podman 运行 Ubuntu 22.04 / ROS 2 Humble，编译两个自有包并执行已建立的检查。不更换宿主系统，不启动真实雷达、电机或过洞执行机构。

## 一次性主机安装

在工控机终端执行（需要 rm 的 sudo 密码）：

```bash
sudo apt-get update
sudo apt-get install -y podman uidmap slirp4netns fuse-overlayfs
```

Ubuntu 官方仓库提供 Podman，参见 https://podman.io/docs/installation 。现有 rm 已分配 subuid/subgid 范围；安装完成后需实测 rootless 启动。若出现用户命名空间/AppArmor 错误，先检查软件包和拒绝日志，不全局关闭安全机制。

## 构建与检查

```bash
cd ~/robomaster/sentry
podman info --format '{{.Host.Security.Rootless}}'
bash deploy/industrial/humble.sh build
bash deploy/industrial/humble.sh check
bash deploy/industrial/humble.sh shell
```

源码只读挂载，构建、安装与日志写入 ~/robomaster/runtime/humble。容器以用户映射运行，不使用 privileged、不挂载主机根目录或容器管理 socket。检查使用 ROS_DOMAIN_ID=117、ROS_LOCALHOST_ONLY=1，避免与后续真实机器人 DDS 域混用。此检查 shell 也默认处于该隔离域，尚不是实车启动入口。

镜像包含 Nav2/MPPI/Smac 和自有包所需构建依赖，但不包含尚未验证的完整 Point-LIO/GICP 源码依赖。先验证当前包与插件，再单独集成上游算法及真雷达。基础镜像配方使用 Humble Jammy 标签，本次实际使用的不可变摘要与构建镜像 ID 已记入同目录 runtime-manifest.json；重新构建后需重新验收并更新记录。

工控机无法直接访问镜像站时，可在 Windows 保持显式的 SSH 本地回环反向转发：

```powershell
ssh -N -o ExitOnForwardFailure=yes -R 127.0.0.1:17897:127.0.0.1:7897 rm-industrial
```

然后在远端本次构建进程设置 SENTRY_PROXY=http://127.0.0.1:17897，再执行 build。代理仅通过 SSH 暂时暴露到工控机回环端口，不设置系统全局代理；结束 SSH 即关闭。不要将 localhost 写成容器默认网络内的主机代理地址；构建脚本显式采用 host 网络。

## 当前验收状态

2026-12-10 已在工控机验证：Podman 4.9.3 rootless=true；容器内 UID/GID 为 rm:1000，构建卷可写；Humble 镜像构建返回0；两个自有包编译成功；7项 pytest/colcon 测试通过；ROS运动停止、安全节点失联锁止、Smac/MPPI配置检查全部通过，最终 CHECK_EXIT=0。完整源码挂载只读，没有启动真实传感器或电机。colcon test 已显式指定只读源目录，避免在构建输出目录中找不到包。

日志位于 ~/robomaster/runtime/humble/image-build-proxy.log 和 check-final.log。环境验收不等于整车导航验收；Point-LIO、GICP、实物雷达、地图、USB/串口权限和实际底盘闭环尚需后续接入。

VS Code：终端 → 运行任务 → Humble: compile and test，可复验上述检查；Humble: open isolated shell 进入容器终端。只有镜像更新才需重新执行 build，日常检查无需sudo或网络代理。
