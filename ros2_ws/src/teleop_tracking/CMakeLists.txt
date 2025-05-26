cmake_minimum_required(VERSION 3.10)
project(teleop_tracking)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)

# teleop tracking node
add_executable(teleop_tracking src/teleop_tracking_node.cpp
                               src/motion_estimator.cpp)
target_include_directories(
  teleop_tracking PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(teleop_tracking rclcpp std_msgs image_transport
                          OpenCV cv_bridge)

# udp video receiver node
add_executable(udp_video_receiver src/udp_video_receiver.cpp)
ament_target_dependencies(udp_video_receiver rclcpp sensor_msgs OpenCV
                          cv_bridge)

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

install(TARGETS teleop_tracking DESTINATION lib/${PROJECT_NAME})
install(TARGETS udp_video_receiver DESTINATION lib/${PROJECT_NAME})
ament_package()
