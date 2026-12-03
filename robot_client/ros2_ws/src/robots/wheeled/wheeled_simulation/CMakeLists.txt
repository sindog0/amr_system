cmake_minimum_required(VERSION 3.8)
project(wheeled_simulation)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GSTREAMER REQUIRED IMPORTED_TARGET
  gstreamer-app-1.0 gstreamer-video-1.0 gstreamer-rtsp-server-1.0)

add_executable(camera_rtsp src/camera_rtsp.cpp)
target_compile_features(camera_rtsp PRIVATE cxx_std_17)
ament_target_dependencies(camera_rtsp rclcpp sensor_msgs)
target_link_libraries(camera_rtsp PkgConfig::GSTREAMER)
install(TARGETS camera_rtsp DESTINATION lib/${PROJECT_NAME})

# launch / rviz 配置 / 可选的仿真附加 xacro 都是资源文件。
install(
  DIRECTORY launch rviz urdf config
  DESTINATION share/${PROJECT_NAME}
)

# 仿真辅助节点
install(
  PROGRAMS scripts/cmd_vel_relay.py scripts/sim_battery.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
