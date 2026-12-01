cmake_minimum_required(VERSION 3.16)
project(urg_node)

find_package(ament_cmake REQUIRED)

if(WIN32)
  message(WARNING "${PROJECT_NAME} is currently not supported on Windows")
  ament_package()
  return()
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# we currently still rely on boost for its `crc` component
find_package(Boost REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(laser_proc REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)
find_package(urg_c REQUIRED)
find_package(urg_node_msgs REQUIRED)

set(URG_SANITIZERS "" CACHE STRING "Sanitizers: address,undefined OR thread (separate build)")
if(URG_SANITIZERS)
  add_compile_options(-fsanitize=${URG_SANITIZERS} -fno-omit-frame-pointer)
  add_link_options(-fsanitize=${URG_SANITIZERS})
endif()

add_library(urg_node SHARED
  src/urg_c_wrapper.cpp
  src/urg_node.cpp
)
target_include_directories(urg_node
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(urg_node
  diagnostic_updater
  laser_proc
  rclcpp
  rclcpp_components
  sensor_msgs
  std_srvs
  urg_c
  urg_node_msgs
  Boost
)
target_link_libraries(urg_node Threads::Threads)
rclcpp_components_register_node(urg_node
  PLUGIN "urg_node::UrgNode"
  EXECUTABLE urg_node_driver)

add_executable(getID src/get_id.cpp)
target_link_libraries(getID urg_node)

install(TARGETS urg_node getID
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(PROGRAMS scripts/set_urg_ip.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(urg_test_container test/component_container.cpp)
  ament_target_dependencies(urg_test_container rclcpp rclcpp_components)
  add_executable(reliability_driver_test test/driver_test.cpp)
  target_link_libraries(reliability_driver_test urg_node Threads::Threads)
  ament_target_dependencies(reliability_driver_test urg_c)
  add_test(NAME reliability
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_reliability.py
    $<TARGET_FILE:reliability_driver_test> --plugin-prefix ${CMAKE_INSTALL_PREFIX}
    --test-container $<TARGET_FILE:urg_test_container>)
  set_tests_properties(reliability PROPERTIES TIMEOUT 180
    ENVIRONMENT "URG_TEST_SANITIZERS=${URG_SANITIZERS}")
  set(URG_BASELINE_PREFIX "" CACHE PATH "Optional unpatched urg_c prefix for baseline regression")
  if(URG_BASELINE_PREFIX)
    find_library(URG_BASELINE_LIBRARY urg_c PATHS ${URG_BASELINE_PREFIX}/lib NO_DEFAULT_PATH)
    find_path(URG_BASELINE_INCLUDE urg_c/urg_sensor.h
      PATHS ${URG_BASELINE_PREFIX}/include NO_DEFAULT_PATH)
  endif()
  if(URG_BASELINE_PREFIX AND URG_BASELINE_LIBRARY AND URG_BASELINE_INCLUDE)
    add_executable(urg_baseline_test test/baseline_test.cpp)
    target_include_directories(urg_baseline_test PRIVATE ${URG_BASELINE_INCLUDE})
    target_link_libraries(urg_baseline_test ${URG_BASELINE_LIBRARY})
    add_test(NAME upstream_checksum_regression
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_reliability.py
      $<TARGET_FILE:reliability_driver_test> --baseline $<TARGET_FILE:urg_baseline_test>
      Reliability.test_upstream_regression)
    set_tests_properties(upstream_checksum_regression PROPERTIES
      ENVIRONMENT "URG_BASELINE_LIBRARY_DIR=${URG_BASELINE_PREFIX}/lib")
  endif()
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  # Project policy forbids adding license headers to new code.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint)
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(src include test FILTERS "-legal/copyright")
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(urg_node_msgs)
ament_export_dependencies(
  diagnostic_updater
  laser_proc
  rclcpp
  sensor_msgs
  std_srvs
  urg_c
)
ament_export_include_directories(include)
ament_export_libraries(urg_node)
ament_package()
