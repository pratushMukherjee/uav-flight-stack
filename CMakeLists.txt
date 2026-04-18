cmake_minimum_required(VERSION 3.20)
project(uav-flight-stack
    VERSION 1.0.0
    LANGUAGES CXX C
    DESCRIPTION "Multi-rate C++17 quadrotor flight controller with SITL and Tk GCS"
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")
include(CompilerWarnings)
include(FetchDeps)

# -------------------------------------------------------------------
# Python 3 for GCS unittest integration into ctest
# -------------------------------------------------------------------
find_package(Python3 COMPONENTS Interpreter REQUIRED)
message(STATUS "Found Python3: ${Python3_EXECUTABLE} (${Python3_VERSION})")

# -------------------------------------------------------------------
# Core library: fcs_core (C++17) — contains all flight control modules
# -------------------------------------------------------------------
add_library(fcs_core STATIC
    src/util/clock.cpp
    src/util/rng.cpp
    src/util/logger.cpp
    src/control/pid.cpp
    src/control/rate_controller.cpp
    src/control/attitude_controller.cpp
    src/control/position_controller.cpp
    src/mixer/quad_x_mixer.cpp
    src/estimation/complementary_filter.cpp
    src/estimation/ekf.cpp
    src/sitl/dynamics.cpp
    src/sitl/motor_model.cpp
    src/sitl/aero.cpp
    src/sitl/sensor_sim.cpp
)

target_include_directories(fcs_core PUBLIC
    ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries(fcs_core PRIVATE fcs_strict_warnings)

# -------------------------------------------------------------------
# MAVLink library: fcs_mavlink (C + C++17 shim)
# -------------------------------------------------------------------
add_library(fcs_mavlink STATIC
    src/mavlink/crc_x25.cpp
    src/mavlink/mavlink_v2.cpp
)

target_include_directories(fcs_mavlink PUBLIC
    ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries(fcs_mavlink PRIVATE fcs_strict_warnings)

# -------------------------------------------------------------------
# Applications
# -------------------------------------------------------------------
add_executable(fcs_sitl src/apps/fcs_sitl.cpp)
target_link_libraries(fcs_sitl PRIVATE fcs_core fcs_mavlink fcs_strict_warnings)

add_executable(ekf_tune src/apps/ekf_tune.cpp)
target_link_libraries(ekf_tune PRIVATE fcs_core fcs_strict_warnings)

# Windows: winsock2 for UDP in SITL app
if(WIN32)
    target_link_libraries(fcs_sitl PRIVATE ws2_32)
endif()

# -------------------------------------------------------------------
# Tests
# -------------------------------------------------------------------
option(BUILD_TESTS "Build unit tests" ON)
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# -------------------------------------------------------------------
# Python GCS tests (integrated into ctest)
# -------------------------------------------------------------------
if(BUILD_TESTS)
    add_test(
        NAME test_gcs_parser
        COMMAND ${Python3_EXECUTABLE} -m unittest discover -s ${CMAKE_SOURCE_DIR}/gcs -p "test_*.py" -v
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    )
    set_tests_properties(test_gcs_parser PROPERTIES LABELS "python")
endif()

message(STATUS "uav-flight-stack configured:")
message(STATUS "  Compiler:  ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
message(STATUS "  Build:     ${CMAKE_BUILD_TYPE}")
message(STATUS "  Python3:   ${Python3_EXECUTABLE}")
