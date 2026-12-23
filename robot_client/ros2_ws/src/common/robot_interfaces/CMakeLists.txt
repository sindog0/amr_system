cmake_minimum_required(VERSION 3.8)
project(robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickAtDock.action"
  "msg/TaskStatus.msg"
  "msg/FaultEvent.msg"
  "srv/SubmitTask.srv"
  "srv/CancelTask.srv"
  DEPENDENCIES builtin_interfaces
)
ament_export_dependencies(rosidl_default_runtime)
install(DIRECTORY include/ DESTINATION include/robot_interfaces)
ament_export_include_directories(include/robot_interfaces)
ament_package()
