cmake_minimum_required(VERSION 3.16)
project(yumi_launch)

find_package(ament_cmake REQUIRED)

# ROS 2 launch files are added incrementally during P6/P9. Legacy ROS 1 XML
# remains in the source tree as interface evidence but is not installed.
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py" PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS
  scripts/joint_state_aggregator.py
  scripts/test_right_wrist.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
