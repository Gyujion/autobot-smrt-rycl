cmake_minimum_required(VERSION 3.8)
project(waffle_description)
find_package(ament_cmake REQUIRED)

# One model for ROS and Isaac: install model/waffle.urdf with its relative mesh paths made package:// URIs.
set(MODEL ${CMAKE_CURRENT_SOURCE_DIR}/../../../model)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${MODEL}/waffle.urdf)
file(READ ${MODEL}/waffle.urdf urdf)
string(REPLACE "filename=\"meshes/" "filename=\"package://${PROJECT_NAME}/meshes/" urdf "${urdf}")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/waffle.urdf "${urdf}")

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/waffle.urdf urdf/waffle.urdf.xacro DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY ${MODEL}/meshes DESTINATION share/${PROJECT_NAME})
ament_package()
