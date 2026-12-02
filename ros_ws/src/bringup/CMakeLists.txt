cmake_minimum_required(VERSION 3.8)
project(waffle_bringup)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/bringup_status.py DESTINATION lib/${PROJECT_NAME})
# MoveIt semantics of the repo model (model/waffle.srdf).
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../../model/waffle.srdf DESTINATION share/${PROJECT_NAME}/config)
ament_package()
