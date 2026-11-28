cmake_minimum_required(VERSION 3.16)
project(yumi_hw LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yumi_rapid_protocol REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/YumiGrasp.srv")

add_library(yumi_rapid_system SHARED src/yumi_rapid_system.cpp)
target_compile_features(yumi_rapid_system PUBLIC cxx_std_17)
target_compile_options(yumi_rapid_system PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(yumi_rapid_system PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(yumi_rapid_system
  hardware_interface pluginlib rclcpp rclcpp_lifecycle)
target_link_libraries(yumi_rapid_system
  yumi_rapid_protocol::yumi_rapid_protocol)

add_executable(yumi_gripper_node src/yumi_gripper_node_ros2.cpp)
target_compile_features(yumi_gripper_node PUBLIC cxx_std_17)
target_compile_options(yumi_gripper_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(yumi_gripper_node rclcpp sensor_msgs std_msgs)
target_link_libraries(yumi_gripper_node yumi_rapid_protocol::yumi_rapid_protocol)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(yumi_gripper_node "${cpp_typesupport_target}")

pluginlib_export_plugin_description_file(hardware_interface yumi_hw_plugins.xml)

install(TARGETS yumi_rapid_system
  EXPORT export_yumi_rapid_system
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS yumi_gripper_node DESTINATION lib/${PROJECT_NAME})
install(FILES include/yumi_hw/yumi_rapid_system.hpp DESTINATION include/yumi_hw)
install(FILES yumi_hw_plugins.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rapid DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_yumi_rapid_system HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib yumi_rapid_protocol)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_yumi_rapid_system test/test_yumi_rapid_system.cpp)
  target_link_libraries(test_yumi_rapid_system yumi_rapid_system)
  ament_target_dependencies(test_yumi_rapid_system hardware_interface rclcpp)
  ament_add_gtest(test_plugin_loading test/test_plugin_loading.cpp)
  ament_target_dependencies(test_plugin_loading hardware_interface pluginlib)
endif()

ament_package()
