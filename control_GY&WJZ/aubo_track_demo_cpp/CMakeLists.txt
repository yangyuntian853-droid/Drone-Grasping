cmake_minimum_required(VERSION 3.16)
project(aubo_track_demo_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

include_directories(include)

add_executable(cartesian_ptp_node src/cartesian_ptp_node.cpp)
ament_target_dependencies(cartesian_ptp_node
  rclcpp rclcpp_action std_msgs sensor_msgs geometry_msgs
  trajectory_msgs control_msgs moveit_msgs builtin_interfaces)

add_executable(pendulum_track_node src/pendulum_track_node.cpp)
ament_target_dependencies(pendulum_track_node
  rclcpp std_msgs sensor_msgs geometry_msgs trajectory_msgs
  control_msgs moveit_msgs builtin_interfaces)

add_executable(grading_track_node src/grading_track_node.cpp)
ament_target_dependencies(grading_track_node
  rclcpp std_msgs sensor_msgs geometry_msgs trajectory_msgs
  control_msgs moveit_msgs builtin_interfaces)

install(TARGETS cartesian_ptp_node pendulum_track_node grading_track_node
        DESTINATION lib/${PROJECT_NAME})

ament_package()

# ---- Gazebo 系统插件（摆动目标驱动）----
# 原来靠 plugins/build.sh 手工编译，组员 colcon build 时不会编；
# 改成 CMake 目标后 colcon build 自动带上，产物装到 lib/。
find_package(PkgConfig REQUIRED)
pkg_check_modules(GZSIM REQUIRED gz-sim8 gz-plugin2)

add_library(swing_pose_driver SHARED src/swing_pose_driver.cc)
target_include_directories(swing_pose_driver PRIVATE ${GZSIM_INCLUDE_DIRS})
target_link_libraries(swing_pose_driver ${GZSIM_LIBRARIES})
install(TARGETS swing_pose_driver DESTINATION lib)
