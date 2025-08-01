cmake_minimum_required(VERSION 3.10)
project(desktop_teleop_nodes)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(motion_estimation REQUIRED)

# teleop tracking node
add_executable(desktop_teleop_nodes src/teleop_tracking_node.cpp)
target_include_directories(
  desktop_teleop_nodes
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(desktop_teleop_nodes)

ament_target_dependencies(
  desktop_teleop_nodes
  rclcpp
  std_msgs
  image_transport
  OpenCV
  cv_bridge
  ament_index_cpp
  motion_estimation)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights comment the
  # line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo) comment the line
  # when this package is in a git repo and when a copyright and license is added
  # to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS desktop_teleop_nodes DESTINATION lib/${PROJECT_NAME})
install(FILES camera_calibration.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
