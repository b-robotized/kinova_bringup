cmake_minimum_required(VERSION 3.8)
project(kinova_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config moveit_config launch urdf srdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/wiggle_robot.py scripts/kortex_fault_test.py scripts/kortex_long_run_monitor.py
  scripts/kortex_reply_time_sampler.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
