cmake_minimum_required(VERSION 3.16)
project(yumi_description)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_program(XACRO_EXECUTABLE xacro)
  if(XACRO_EXECUTABLE)
    add_test(
      NAME expand_default_model
      COMMAND ${XACRO_EXECUTABLE}
        -o ${CMAKE_CURRENT_BINARY_DIR}/yumi_default.urdf
        ${CMAKE_CURRENT_SOURCE_DIR}/urdf/yumi.urdf.xacro
        yumi_setup:=default enable_ros2_control:=true)
    add_test(
      NAME expand_robot_centric_model
      COMMAND ${XACRO_EXECUTABLE}
        -o ${CMAKE_CURRENT_BINARY_DIR}/yumi_robot_centric.urdf
        ${CMAKE_CURRENT_SOURCE_DIR}/urdf/yumi.urdf.xacro
        yumi_setup:=robot_centric enable_ros2_control:=false)
    find_program(CHECK_URDF_EXECUTABLE check_urdf)
    if(CHECK_URDF_EXECUTABLE)
      add_test(
        NAME check_default_model
        COMMAND ${CHECK_URDF_EXECUTABLE} ${CMAKE_CURRENT_BINARY_DIR}/yumi_default.urdf)
      set_tests_properties(check_default_model PROPERTIES DEPENDS expand_default_model)
      add_test(
        NAME check_robot_centric_model
        COMMAND ${CHECK_URDF_EXECUTABLE} ${CMAKE_CURRENT_BINARY_DIR}/yumi_robot_centric.urdf)
      set_tests_properties(check_robot_centric_model PROPERTIES DEPENDS expand_robot_centric_model)
    endif()
  else()
    message(WARNING "xacro is unavailable; YuMi model expansion tests are not registered")
  endif()
endif()

install(DIRECTORY meshes urdf DESTINATION share/${PROJECT_NAME})
install(FILES yumi.rviz README.md DESTINATION share/${PROJECT_NAME})

ament_package()
