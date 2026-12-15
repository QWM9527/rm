cmake_minimum_required(VERSION 3.8)
project(sentry_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationStatus.msg"
  "msg/TunnelState.msg"
  "msg/SafetyStatus.msg"
  "msg/ChassisHealth.msg"
  "msg/SentryMode.msg"
  "msg/AimStatus.msg"
  "msg/MatchState.msg"
  "msg/PerceptionContact.msg"
  "msg/PerceptionContacts.msg"
  "msg/StrategyState.msg"
  "msg/TacticalState.msg"
  "msg/TacticalIntent.msg"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
