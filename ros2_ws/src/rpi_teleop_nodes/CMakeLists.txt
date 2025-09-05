cmake_minimum_required(VERSION 3.10)
project(rpi_teleop_nodes)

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
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(teleop_messages REQUIRED)

# ----- LED tracking node -----
add_executable(rpi_led_node src/rpi_led_tracking_node.cpp)
target_include_directories(
  rpi_led_node
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}> ${EIGEN3_INCLUDE_DIRS})
target_compile_features(rpi_led_node PUBLIC c_std_99 cxx_std_17) # Require C99
                                                                 # and C++17

ament_target_dependencies(
  rpi_led_node
  rclcpp
  std_msgs
  image_transport
  OpenCV
  cv_bridge
  ament_index_cpp
  motion_estimation
  teleop_messages)

# ----- IMU node -----
add_executable(imu_node src/rpi_imu_node.cpp)
target_include_directories(
  imu_node PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(imu_node PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(imu_node rclcpp std_msgs sensor_msgs geometry_msgs)

# ----- Olive IMU node (the more expensive one :o) -----
add_executable(olive_imu_node src/rpi_olive_imu_node.cpp)
target_include_directories(
  olive_imu_node PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(olive_imu_node PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(olive_imu_node rclcpp sensor_msgs)

# ----- teleop button node -----
add_executable(teleop_button_node src/rpi_teleop_button_node.cpp)
target_include_directories(
  olive_imu_node PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(teleop_button_node PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(teleop_button_node rclcpp teleop_messages)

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

install(TARGETS rpi_led_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS imu_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS olive_imu_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS teleop_button_node DESTINATION lib/${PROJECT_NAME})
install(FILES camera_calibration.yaml DESTINATION share/${PROJECT_NAME})

ament_package()
