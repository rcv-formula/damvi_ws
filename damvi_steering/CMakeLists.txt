cmake_minimum_required(VERSION 3.8)

project(damvi_steering CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ackermann_msgs REQUIRED)

# Portable steering calibration + RP2350 wire protocol (also unit-tested on the host).
add_library(damvi_steering_core
  src/steering.cpp
  src/protocol.cpp
)
target_include_directories(damvi_steering_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(damvi_steering_core PUBLIC cxx_std_17)
target_compile_options(damvi_steering_core PRIVATE -Wall -Wextra -Wpedantic -Werror=return-type)

# ROS 2 Jazzy node: VESC steering topic -> USB CDC binary frames.
add_executable(damvi_steering_node
  src/steering_node.cpp
  src/serial_link.cpp
)
target_link_libraries(damvi_steering_node damvi_steering_core)
ament_target_dependencies(damvi_steering_node
  rclcpp
  std_msgs
  rcl_interfaces
  ackermann_msgs
)
target_compile_options(damvi_steering_node PRIVATE -Wall -Wextra -Wpedantic -Werror=return-type)

install(TARGETS damvi_steering_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_steering test/test_steering.cpp)
  target_link_libraries(test_steering damvi_steering_core)
  target_compile_features(test_steering PRIVATE cxx_std_17)

  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol damvi_steering_core)
  target_compile_features(test_protocol PRIVATE cxx_std_17)
endif()

ament_export_include_directories(include)
ament_export_libraries(damvi_steering_core)
ament_package()
