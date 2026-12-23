cmake_minimum_required(VERSION 3.8)

project(damvi_steering CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

add_executable(damvi_steering_node src/steering_node.cpp)
target_include_directories(damvi_steering_node PRIVATE include)
ament_target_dependencies(damvi_steering_node rclcpp std_msgs rcl_interfaces)
target_compile_options(damvi_steering_node PRIVATE -Wall -Wextra -Wpedantic -Werror=return-type)

install(TARGETS damvi_steering_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_steering test/test_steering.cpp)
  target_include_directories(test_steering PRIVATE include)
  target_compile_features(test_steering PRIVATE cxx_std_17)
endif()

ament_package()
