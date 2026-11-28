cmake_minimum_required(VERSION 3.16)
project(yumi_rapid_protocol LANGUAGES CXX)

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME}
  src/codec.cpp
  src/tcp_transport.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_codec test/test_codec.cpp)
  target_link_libraries(test_codec ${PROJECT_NAME})
  ament_add_gtest(test_tcp_transport test/test_tcp_transport.cpp)
  target_link_libraries(test_tcp_transport ${PROJECT_NAME})
endif()

ament_package()
