cmake_minimum_required(VERSION 3.8)
project(patrol_safety)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(velocity_guard src/velocity_guard_node.cpp)
target_include_directories(velocity_guard PRIVATE include)
ament_target_dependencies(
  velocity_guard
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
)

install(TARGETS velocity_guard
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

include(CTest)
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_guard_policy test/test_guard_policy.cpp)
  target_include_directories(test_guard_policy PRIVATE include)
  add_test(NAME guard_policy COMMAND test_guard_policy)
endif()

ament_package()
