cmake_minimum_required(VERSION 3.8)
project(lolo_controller)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/lift_supervisor.py scripts/safe_stop.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
