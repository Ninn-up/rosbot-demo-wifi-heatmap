cmake_minimum_required(VERSION 3.5)
project(limo_gazebo_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/bt_free_navigator.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
