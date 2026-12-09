cmake_minimum_required(VERSION 3.8)
project(robot_task_client)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)

add_executable(nav_goal_client src/nav_goal_client.cpp )
target_include_directories(nav_goal_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(nav_goal_client PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  nav_goal_client
  "rclcpp"
  "rclcpp_action"
  "nav2_msgs"
)

add_executable(task_executor src/task_executor.cpp src/dock_and_pick.cpp)
target_compile_features(task_executor PRIVATE cxx_std_17)
ament_target_dependencies(task_executor rclcpp rclcpp_action nav2_msgs robot_interfaces)

add_library(pick_executor STATIC src/pick_executor.cpp src/factory_rack_scene.cpp)
target_compile_features(pick_executor PUBLIC cxx_std_17)
ament_target_dependencies(pick_executor
  rclcpp
  rclcpp_action
  control_msgs
  geometry_msgs
  moveit_ros_planning_interface
  moveit_msgs
  ament_index_cpp
  nav_msgs
  shape_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
)
target_link_libraries(pick_executor tinyxml2::tinyxml2)

ament_target_dependencies(task_executor std_msgs tf2_geometry_msgs tf2_ros)
target_link_libraries(task_executor pick_executor gz-transport::gz-transport gz-msgs::gz-msgs)

add_executable(pick_demo src/pick_demo.cpp)
target_link_libraries(pick_demo pick_executor)
ament_target_dependencies(pick_demo std_msgs)

install(TARGETS nav_goal_client task_executor pick_demo
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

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

ament_package()
