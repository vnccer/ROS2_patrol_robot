cmake_minimum_required(VERSION 3.8)
project(patrol_manager)

# 当前任务管理器使用 C++17。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找构建工具和节点代码使用的 ROS2 库。
find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(patrol_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 编译巡检与事件响应任务管理器。
add_executable(mission_manager src/mission_node.cpp)
target_include_directories(mission_manager PRIVATE include)
target_link_libraries(mission_manager Threads::Threads)
ament_target_dependencies(
  mission_manager
  rclcpp
  rclcpp_action
  geometry_msgs
  std_srvs
  nav2_msgs
  nav_msgs
  std_msgs
  diagnostic_msgs
  lifecycle_msgs
  patrol_interfaces
)

add_executable(obstacle_reporter_node src/obstacle_reporter_node.cpp)
target_include_directories(obstacle_reporter_node PRIVATE include)
ament_target_dependencies(
  obstacle_reporter_node
  rclcpp
  patrol_interfaces
  sensor_msgs
  geometry_msgs
  tf2_ros
)

# 将程序安装到 ROS2 可以通过 ros2 run 找到的位置。
install(TARGETS mission_manager obstacle_reporter_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
include(CTest)
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_mission test/test_mission.cpp)
  target_include_directories(test_mission PRIVATE include)
  add_test(NAME mission_core COMMAND test_mission)
  add_executable(test_feedback_path test/test_feedback_path.cpp)
  target_include_directories(test_feedback_path PRIVATE include)
  add_test(NAME feedback_path COMMAND test_feedback_path)
  add_executable(test_retreat_selector test/test_retreat_selector.cpp)
  target_include_directories(test_retreat_selector PRIVATE include)
  add_test(NAME retreat_selector COMMAND test_retreat_selector)
  add_executable(test_async_audit_logger test/test_async_audit_logger.cpp)
  target_include_directories(test_async_audit_logger PRIVATE include)
  target_link_libraries(test_async_audit_logger Threads::Threads)
  add_test(NAME async_audit_logger COMMAND test_async_audit_logger)
  add_executable(test_system_diagnostics test/test_system_diagnostics.cpp)
  target_include_directories(test_system_diagnostics PRIVATE include)
  add_test(NAME system_diagnostics COMMAND test_system_diagnostics)
endif()

ament_package()
