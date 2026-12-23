cmake_minimum_required(VERSION 3.8)
project(sura_safety)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/critical_safety_state.cpp
  src/diagnostics_monitor.cpp
  src/safety_diagnostic_nodes.cpp
  src/safety_blackboard.cpp
  src/register_nodes.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_compile_definitions(${PROJECT_NAME}
  PRIVATE BT_PLUGIN_EXPORT
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  diagnostic_msgs
  behaviortree_cpp_v3
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY trees
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  diagnostic_msgs
  behaviortree_cpp_v3
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_diagnostics test/test_diagnostics.cpp)
  target_link_libraries(test_diagnostics ${PROJECT_NAME})
  ament_target_dependencies(test_diagnostics rclcpp diagnostic_msgs behaviortree_cpp_v3)
endif()

ament_package()
