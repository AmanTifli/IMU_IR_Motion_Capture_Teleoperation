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
find_package(moveit_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(teleop_messages REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)

# TF deps
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ----- tf_sensor_publisher_node -----
add_executable(tf_sensor_publisher_node src/tf_sensor_publisher_node.cpp)
target_include_directories(
  tf_sensor_publisher_node
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(tf_sensor_publisher_node)

ament_target_dependencies(
  tf_sensor_publisher_node
  Eigen3
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  teleop_messages
  ament_index_cpp)

# ----- teleop control node -----
add_executable(teleop_control_node src/teleop_control_node.cpp)
target_include_directories(
  teleop_control_node
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(teleop_control_node)
ament_target_dependencies(
  teleop_control_node
  rclcpp
  tf2
  tf2_ros
  teleop_messages
  tf2_geometry_msgs
  moveit_msgs
  std_srvs)

# ----- metrics analysis node -----
add_executable(metrics_analysis_node src/metrics_analysis_node.cpp)
target_include_directories(
  metrics_analysis_node
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(metrics_analysis_node)
ament_target_dependencies(
  metrics_analysis_node
  rclcpp
  tf2
  tf2_ros
  teleop_messages
  tf2_geometry_msgs
  sensor_msgs
  std_srvs
  moveit_msgs
  visualization_msgs)

# ----- gui data node -----
add_executable(gui_data_node src/gui_data_node.cpp)
target_include_directories(
  gui_data_node PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                       $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

target_link_libraries(gui_data_node)
ament_target_dependencies(gui_data_node rclcpp std_msgs moveit_msgs)

# ----- AruCo pose node -----
add_executable(aruco_pose_node src/aruco_pose_node.cpp)
target_include_directories(
  aruco_pose_node
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}> ${EIGEN3_INCLUDE_DIRS})
target_compile_features(aruco_pose_node PUBLIC c_std_99 cxx_std_17) # Require
# C99
ament_target_dependencies(
  aruco_pose_node
  rclcpp
  sensor_msgs
  OpenCV
  cv_bridge
  ament_index_cpp
  Eigen3
  std_srvs)

# add_executable(rpi_led_node src/rpi_led_tracking_node.cpp)
# target_include_directories( rpi_led_node PUBLIC
# $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
# $<INSTALL_INTERFACE:include/${PROJECT_NAME}> ${EIGEN3_INCLUDE_DIRS})
# target_compile_features(rpi_led_node PUBLIC c_std_99 cxx_std_17) # Require C99
# # and C++17
#
# ament_target_dependencies( rpi_led_node rclcpp std_msgs image_transport OpenCV
# cv_bridge ament_index_cpp motion_estimation teleop_messages)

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

install(TARGETS tf_sensor_publisher_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS teleop_control_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS metrics_analysis_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS gui_data_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS aruco_pose_node DESTINATION lib/${PROJECT_NAME})
install(FILES webcam_camera_calibration.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
