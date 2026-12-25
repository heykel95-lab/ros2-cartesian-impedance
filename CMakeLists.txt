cmake_minimum_required(VERSION 3.16)
project(cartesian_impedance)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(core INTERFACE)
target_include_directories(core INTERFACE include)
target_link_libraries(core INTERFACE Eigen3::Eigen)

foreach(node simulation_node controller_node)
  add_executable(${node} src/${node}.cpp)
  target_link_libraries(${node} core)
  ament_target_dependencies(${node} rclcpp geometry_msgs sensor_msgs std_msgs)
endforeach()

install(TARGETS simulation_node controller_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_controller test/test_controller.cpp)
  target_link_libraries(test_controller core)
  add_launch_test(test/test_contact.launch.py TIMEOUT 60)
endif()

ament_package()
