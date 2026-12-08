cmake_minimum_required(VERSION 3.8)
project(recycling_perception)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/recycling_localizer.py scripts/localize.py scripts/vlm_node.py scripts/vlm_worker.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
