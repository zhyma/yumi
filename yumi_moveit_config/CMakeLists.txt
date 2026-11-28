cmake_minimum_required(VERSION 3.16)
project(yumi_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME}
  PATTERN "controllers.yaml" EXCLUDE
  PATTERN "fake_controllers.yaml" EXCLUDE
  PATTERN "yumi_monitor.rviz" EXCLUDE)
# Keep the ROS 1 XML launch files and RViz profile in the source tree as
# migration evidence, but do not expose them from the ROS 2 install space.
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py" PATTERN "__pycache__" EXCLUDE)
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
