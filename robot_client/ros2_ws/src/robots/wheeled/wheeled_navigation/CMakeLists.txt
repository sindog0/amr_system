cmake_minimum_required(VERSION 3.8)
project(wheeled_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies 

find_package(ament_cmake REQUIRED)
find_package(nav2_bringup REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(frontier_explorer src/frontier_explorer.cpp)
target_compile_features(frontier_explorer PRIVATE cxx_std_17)
ament_target_dependencies(frontier_explorer rclcpp rclcpp_action geometry_msgs nav2_msgs nav_msgs nav2_map_server tf2 tf2_ros)
add_executable(stationary_localization src/stationary_localization.cpp)
target_compile_features(stationary_localization PRIVATE cxx_std_17)
ament_target_dependencies(stationary_localization rclcpp geometry_msgs nav_msgs sensor_msgs std_srvs tf2 tf2_ros)
install(TARGETS frontier_explorer stationary_localization DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
