# Navigation

当前配置与装配位于 rm_sentry_control/config/navigation.yaml 和 launch/navigation.launch.py。Smac 2D + MPPI Omni，base_link 机体系输出，标准 Nav2 启动路径不经过 fake_vel_transform。Point-LIO/GICP/terrain 使用 dependencies.repos 固定的上游算法。部署前按 docs/方案对照.md 完成标定与接口验收。
