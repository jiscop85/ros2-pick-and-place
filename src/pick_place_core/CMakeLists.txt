cmake_minimum_required(VERSION 3.16)
project(pick_place_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME} src/geometry.cpp src/arm.cpp src/planning.cpp src/behaviour_tree.cpp src/simulator.cpp
  src/task.cpp src/camera.cpp src/perception.cpp)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

find_package(Threads REQUIRED)
foreach(app trials film)
  add_executable(${app} apps/${app}.cpp)
  target_link_libraries(${app} PRIVATE ${PROJECT_NAME} Threads::Threads)
endforeach()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS trials film DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name test_core test_perception)
    ament_add_gtest(${name} test/${name}.cpp TIMEOUT 180)
    target_link_libraries(${name} ${PROJECT_NAME})
  endforeach()
endif()

ament_package()
