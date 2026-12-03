cmake_minimum_required(VERSION 3.8)
project(waffle_navigation)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config maps DESTINATION share/${PROJECT_NAME})
# Cartographer: the packaged cartographer_node exits on a duplicate gflags flag (collect_metrics, defined in both
# libcartographer_ros and node_main), so a copy of ROBOTIS' online_node runs the same Node without it. Skipped where
# cartographer_ros is not installed (the Pi).
find_path(CARTOGRAPHER_ROS_INCLUDE cartographer_ros/node.h)
find_library(CARTOGRAPHER_ROS_LIBRARY cartographer_ros)
if(CARTOGRAPHER_ROS_INCLUDE AND CARTOGRAPHER_ROS_LIBRARY)
  find_package(rclcpp REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(urdf REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(cartographer_ros_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(cartographer REQUIRED)
  find_path(ABSL_INCLUDE absl/synchronization/mutex.h REQUIRED)
  find_path(LUA_INCLUDE lua.hpp PATH_SUFFIXES lua5.2 lua5.3 lua5.4 REQUIRED)
  find_library(GLOG_LIBRARY glog REQUIRED)
  add_executable(cartographer_online src/cartographer_online.cpp)
  target_compile_features(cartographer_online PRIVATE cxx_std_17)
  target_include_directories(cartographer_online PRIVATE ${CARTOGRAPHER_ROS_INCLUDE} ${ABSL_INCLUDE} ${LUA_INCLUDE})
  target_link_libraries(cartographer_online PRIVATE ${CARTOGRAPHER_ROS_LIBRARY} cartographer ${GLOG_LIBRARY}
    Eigen3::Eigen rclcpp::rclcpp tf2_ros::tf2_ros urdf::urdf ${cartographer_ros_msgs_TARGETS}
    ${visualization_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})
  install(TARGETS cartographer_online DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "cartographer_ros not found: cartographer_online not built")
endif()
ament_package()
