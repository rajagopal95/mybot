cmake_minimum_required(VERSION 3.8)
project(mybot_control)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/collect_clicked_points.py
  scripts/navigate_points.py
  scripts/reverse_to_apriltag.py
  scripts/pallet_dock.py
  scripts/add_fork_collision.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
