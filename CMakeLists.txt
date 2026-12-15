cmake_minimum_required(VERSION 3.16)
project(stewart_platform_control VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(STEWART_BUILD_TESTS "Build the unit tests" ON)
option(STEWART_BUILD_EXAMPLES "Build the examples" ON)
option(STEWART_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

add_library(stewart
  src/pose.cpp
  src/geometry.cpp
  src/kinematics.cpp
  src/reachability.cpp
  src/blender.cpp
  src/presets.cpp
  src/simulated_controller.cpp
  src/motion_core.cpp
  src/motion_thread.cpp
  src/input.cpp
  src/plot.cpp
)
target_include_directories(stewart PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(stewart PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
if(STEWART_WARNINGS_AS_ERRORS)
  target_compile_options(stewart PRIVATE -Werror)
endif()
find_package(Threads REQUIRED)
target_link_libraries(stewart PUBLIC Threads::Threads)

if(STEWART_BUILD_EXAMPLES)
  foreach(example preset_demo live_control_demo)
    add_executable(${example} examples/${example}.cpp)
    target_link_libraries(${example} PRIVATE stewart)
    target_compile_options(${example} PRIVATE -Wall -Wextra -Wpedantic)
    if(STEWART_WARNINGS_AS_ERRORS)
      target_compile_options(${example} PRIVATE -Werror)
    endif()
  endforeach()
endif()

if(STEWART_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  enable_testing()
  add_executable(stewart_tests
    tests/test_kinematics.cpp
    tests/test_reachability.cpp
    tests/test_blender.cpp
    tests/test_presets.cpp
    tests/test_motion_core.cpp
    tests/test_input.cpp
    tests/test_motion_thread.cpp
  )
  target_link_libraries(stewart_tests PRIVATE stewart GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(stewart_tests)
endif()
