cmake_minimum_required(VERSION 3.5)
project(franka_bt_planner)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  franka_bt_planner/bt_planner_node.py
  franka_bt_planner/mtc_retry_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
