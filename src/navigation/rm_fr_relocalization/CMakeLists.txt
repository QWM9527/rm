cmake_minimum_required(VERSION 3.22)
project(rm_fr_relocalization LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(Threads REQUIRED)
find_library(LZ4_LIBRARY NAMES lz4 REQUIRED)
set(deps rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs builtin_interfaces tf2 tf2_ros pcl_conversions)
foreach(dep IN LISTS deps)
  find_package(${dep} REQUIRED)
endforeach()
add_executable(relocalization
    src/loop/scan_context.cpp
    src/relocalization/relocalization.cpp
    src/relocalization/tracking_point_to_plane.cpp
)

target_include_directories(relocalization PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(relocalization
    rclcpp
    sensor_msgs
    nav_msgs
    geometry_msgs
    std_msgs
    std_srvs
    builtin_interfaces
    tf2
    tf2_ros
    pcl_conversions
)

target_link_libraries(relocalization
    ${PCL_LIBRARIES}
    Eigen3::Eigen
    Threads::Threads
    ${LZ4_LIBRARY}
)

target_compile_definitions(relocalization PRIVATE
    PCL_NO_PRECOMPILE
)
install(TARGETS relocalization DESTINATION lib/${PROJECT_NAME})
install(FILES LICENSE NOTICE DESTINATION share/${PROJECT_NAME})
ament_package()
