cmake_minimum_required(VERSION 3.10)
project(modern_robotics CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 REQUIRED NO_MODULE)

add_library(modern_robotics modern_robotics/core.cpp)
target_include_directories(modern_robotics PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/modern_robotics)
target_link_libraries(modern_robotics PUBLIC Eigen3::Eigen)

find_package(GTest REQUIRED)
enable_testing()

add_executable(test_core modern_robotics/test_core.cpp)
target_link_libraries(test_core PRIVATE modern_robotics GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(test_core)
