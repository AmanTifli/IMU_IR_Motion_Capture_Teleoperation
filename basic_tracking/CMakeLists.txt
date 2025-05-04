cmake_minimum_required(VERSION 3.10)

project(OpenCVTest)

# Find OpenCV package
find_package(OpenCV REQUIRED)

# Add the executable
add_executable(multipoint-tracking multipoint-tracking.cpp)

# Link OpenCV libraries
target_link_libraries(multipoint-tracking ${OpenCV_LIBS})
