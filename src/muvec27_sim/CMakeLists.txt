cmake_minimum_required(VERSION 3.8)
project(muvec27_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  data
  scenarios
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/rov_controller.py
  scripts/rov_hud.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
