cmake_minimum_required(VERSION 3.5)
project(ros2_slam_nav_deploy)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch scripts
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
