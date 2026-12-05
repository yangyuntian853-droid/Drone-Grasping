cmake_minimum_required(VERSION 3.16)
project(aubo_track_demo_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

include_directories(include ${EIGEN3_INCLUDE_DIRS} ${orocos_kdl_INCLUDE_DIRS})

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

ament_target_dependencies(grading_track_node kdl_parser)
target_link_libraries(grading_track_node "${orocos_kdl_LIBRARIES}")
add_executable(rgbd_target_node src/rgbd_target_node.cpp)
ament_target_dependencies(rgbd_target_node rclcpp sensor_msgs geometry_msgs std_msgs cv_bridge)
target_link_libraries(rgbd_target_node ${OpenCV_LIBS})
install(TARGETS rgbd_target_node cartesian_ptp_node pendulum_track_node grading_track_node
        DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_visual_control test/test_visual_control.cpp)
  target_link_libraries(test_visual_control ${OpenCV_LIBS})
endif()
add_executable(tracking_recorder src/tracking_recorder.cpp)
ament_target_dependencies(tracking_recorder rclcpp control_msgs geometry_msgs trajectory_msgs std_msgs kdl_parser)
target_link_libraries(tracking_recorder ${orocos_kdl_LIBRARIES})
install(TARGETS tracking_recorder DESTINATION lib/${PROJECT_NAME})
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
