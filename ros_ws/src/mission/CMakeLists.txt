cmake_minimum_required(VERSION 3.8)
project(waffle_mission)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mission_fsm.py scripts/fake_servers.py scripts/dashboard.py scripts/chat.py scripts/command.py scripts/bag_report.py scripts/explore.py scripts/replay_check.py scripts/vlm_unit.py DESTINATION lib/${PROJECT_NAME})
ament_package()
