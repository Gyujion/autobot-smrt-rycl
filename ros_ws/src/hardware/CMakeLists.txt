cmake_minimum_required(VERSION 3.8)
project(waffle_hardware)
find_package(ament_cmake REQUIRED)
find_package(dynamixel_sdk REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(${PROJECT_NAME} SHARED src/opencr_system.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} PUBLIC
  dynamixel_sdk::dynamixel_sdk hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp)
pluginlib_export_plugin_description_file(hardware_interface plugin.xml)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_package()
