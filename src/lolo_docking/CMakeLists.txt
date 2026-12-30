cmake_minimum_required(VERSION 3.8)
project(lolo_docking)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
# tools/ (simulation test helpers) is not installed on purpose
install(PROGRAMS
  scripts/dock_verified.py
  scripts/insert_forks.py
  scripts/docking_manager.py
  scripts/localisation_gate.py
  scripts/check_placement.py
  scripts/correct_pose.py
  scripts/sim_charger.py
  scripts/charge_manager.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
