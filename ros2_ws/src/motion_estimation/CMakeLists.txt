cmake_minimum_required(VERSION 3.8)
project(motion_estimation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)

add_library(motion_estimation src/base_led_motion_estimator.cpp
                              src/faessler_motion_estimator.cpp)

target_include_directories(
  motion_estimation
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

ament_target_dependencies(motion_estimation rclcpp OpenCV ament_index_cpp)

# Install headers and library
install(DIRECTORY include/ DESTINATION include)

install(
  TARGETS motion_estimation
  EXPORT export_motion_estimation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)

# Export for other packages
ament_export_targets(export_motion_estimation HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp std_msgs OpenCV ament_index_cpp)
ament_export_include_directories(include)
ament_export_libraries(motion_estimation)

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

ament_export_include_directories(include)
ament_export_libraries(motion_estimation)
ament_export_targets(export_motion_estimation HAS_LIBRARY_TARGET)
ament_package()
