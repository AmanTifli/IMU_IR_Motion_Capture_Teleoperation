cmake_minimum_required(VERSION 3.8)
project(teleop_messages)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# Add your message files
rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/ControllerPose.msg"
  "msg/LedPoseProfiling.msg"
  "msg/ControllerPressed.msg"
  "msg/FaesslerProfiling.msg"
  "msg/PoseRPY.msg"
  "msg/PoseStats.msg"
  "msg/CompensationMetrics.msg"
  DEPENDENCIES
  builtin_interfaces
  std_msgs
  geometry_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
