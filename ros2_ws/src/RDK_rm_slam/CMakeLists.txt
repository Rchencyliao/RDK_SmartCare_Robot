cmake_minimum_required(VERSION 3.5)
project(rdk_rm_slam)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(serial REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/NavigationMsg.msg"
  "msg/OdoMsg.msg"
  DEPENDENCIES std_msgs
)

add_executable(odo src/odo.cpp)
target_link_libraries(odo ${PROJECT_NAME}__rosidl_typesupport_cpp)
ament_target_dependencies(odo
  rclcpp
  std_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(serial_port src/serial_port.cpp)
target_link_libraries(serial_port ${PROJECT_NAME}__rosidl_typesupport_cpp)
ament_target_dependencies(serial_port
  rclcpp
  serial
  std_msgs
)

add_executable(cmd_vel2serial src/cmd_vel2serial.cpp)
target_link_libraries(cmd_vel2serial ${PROJECT_NAME}__rosidl_typesupport_cpp)
ament_target_dependencies(cmd_vel2serial
  rclcpp
  std_msgs
  geometry_msgs
)

add_executable(clear_cost_map src/clear_cost_map.cpp)
ament_target_dependencies(clear_cost_map
  rclcpp
  std_msgs
  std_srvs
  nav2_msgs
)

install(TARGETS
  odo
  serial_port
  cmd_vel2serial
  clear_cost_map
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY maps/ DESTINATION share/${PROJECT_NAME}/maps)
install(DIRECTORY rviz/ DESTINATION share/${PROJECT_NAME}/rviz)

install(PROGRAMS
  scripts/cmd_vel2serial.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

