# Comparison program: the unmodified Kinematic-ICP and KISS-ICP (v1.2.0) C++ libraries on exported scans.
cmake_minimum_required(VERSION 3.16)
project(compare_odometry LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
add_subdirectory(${KINEMATIC_ICP_DIR} kinematic_icp)
add_executable(compare_odometry compare_odometry.cpp)
target_link_libraries(compare_odometry PRIVATE kinematic_icp_pipeline kiss_icp_pipeline)
