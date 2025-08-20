cmake_minimum_required(VERSION 3.11)
project(lcm_communication)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(lcm REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)


add_executable(lcm_to_ros2_bridge_node src/lcm_to_ros2_bridge_node.cpp)
add_executable(ros2_to_lcm_bridge_node src/ros2_to_lcm_bridge_node.cpp)
target_include_directories(ros2_to_lcm_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

  target_include_directories(lcm_to_ros2_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_features(ros2_to_lcm_bridge_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

ament_target_dependencies(
  ros2_to_lcm_bridge_node
  "rclcpp"
  "sensor_msgs"
  "nav_msgs"
)


ament_target_dependencies(
  lcm_to_ros2_bridge_node
  "rclcpp"
  "sensor_msgs"
  "nav_msgs"
  "tf2_ros"
  "geometry_msgs"
)

install(TARGETS ros2_to_lcm_bridge_node
  DESTINATION lib/${PROJECT_NAME})


# 安装可执行文件，以便 ros2 run 可以找到它
install(TARGETS
  lcm_to_ros2_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

target_link_libraries(ros2_to_lcm_bridge_node
  lcm
)


target_link_libraries(lcm_to_ros2_bridge_node
  lcm
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
