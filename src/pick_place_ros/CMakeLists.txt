cmake_minimum_required(VERSION 3.16)
project(pick_place_ros CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(pick_place_core REQUIRED)
find_package(pick_place_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(conversions STATIC src/conversions.cpp)
target_include_directories(conversions PUBLIC include)
target_link_libraries(conversions PUBLIC pick_place_core::pick_place_core ${pick_place_msgs_TARGETS}
  ${trajectory_msgs_TARGETS} rclcpp::rclcpp)

foreach(node sim_node task_node perception_node)
  add_executable(${node} src/${node}.cpp)
  target_link_libraries(${node} PRIVATE conversions rclcpp_action::rclcpp_action ${control_msgs_TARGETS}
    ${rosgraph_msgs_TARGETS} ${sensor_msgs_TARGETS} ${visualization_msgs_TARGETS})
endforeach()

install(TARGETS sim_node task_node perception_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch urdf rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(kdl_parser REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(urdf REQUIRED)
  ament_add_gtest(test_description test/test_description.cpp)
  target_compile_definitions(test_description PRIVATE URDF_FILE="${CMAKE_CURRENT_SOURCE_DIR}/urdf/arm.urdf")
  target_link_libraries(test_description conversions)
  ament_target_dependencies(test_description kdl_parser urdf)
  add_launch_test(test/test_cell.py TIMEOUT 900)
endif()

ament_package()
