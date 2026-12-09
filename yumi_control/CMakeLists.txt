cmake_minimum_required(VERSION 3.16)
project(yumi_control)

find_package(ament_cmake REQUIRED)

install(FILES config/controllers.yaml config/egm_controllers.yaml DESTINATION share/${PROJECT_NAME}/config)

ament_package()
