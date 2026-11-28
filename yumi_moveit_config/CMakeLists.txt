cmake_minimum_required(VERSION 3.16)
project(yumi_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
# Keep the ROS 1 XML launch files in the source tree.
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py" PATTERN "*.rviz" PATTERN "__pycache__" EXCLUDE)

ament_package()
