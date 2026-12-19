cmake_minimum_required(VERSION 3.28)
project(glidepath CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

enable_testing()

# JSBSim takes most of a flight's time. Neither option changes a result:
# link-time inlining reaches into it, and no code here reads errno after a
# math call. The policy lets JSBSim's older CMake files follow the setting.
set(CMAKE_POLICY_DEFAULT_CMP0069 NEW)
include(CheckIPOSupported)
check_ipo_supported(RESULT GLIDEPATH_LTO OUTPUT GLIDEPATH_LTO_PROBLEM LANGUAGES CXX)
if(GLIDEPATH_LTO)
  set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
else()
  message(STATUS "No link-time optimisation: ${GLIDEPATH_LTO_PROBLEM}")
endif()
add_compile_options(-fno-math-errno)

include(FetchContent)

set(BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
  jsbsim
  GIT_REPOSITORY https://github.com/JSBSim-Team/jsbsim.git
  GIT_TAG v1.3.3
  GIT_SHALLOW TRUE
  SYSTEM
  EXCLUDE_FROM_ALL)

FetchContent_Declare(
  catch2
  GIT_REPOSITORY https://github.com/catchorg/Catch2.git
  GIT_TAG v3.7.1
  GIT_SHALLOW TRUE
  SYSTEM)

FetchContent_MakeAvailable(jsbsim catch2)

# Eigen is header-only. SOURCE_SUBDIR names no CMakeLists, so FetchContent
# only fetches it: Eigen 3.4.0's own CMake would register ~1000 of its tests
# with ctest, and its old policies ignore every switch that turns them off.
FetchContent_Declare(
  eigen
  GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
  GIT_TAG 3.4.0
  SOURCE_SUBDIR headers-only)
FetchContent_MakeAvailable(eigen)
add_library(Eigen3::Eigen INTERFACE IMPORTED)
target_include_directories(Eigen3::Eigen SYSTEM INTERFACE ${eigen_SOURCE_DIR})

include(${catch2_SOURCE_DIR}/extras/Catch.cmake)

add_library(glidepath_warnings INTERFACE)
target_compile_options(
  glidepath_warnings
  INTERFACE -Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wshadow
            -Wno-missing-field-initializers)

add_library(glidepath_fsw STATIC fsw/attitude.cpp fsw/autopilot.cpp
                                 fsw/estimator.cpp fsw/guidance.cpp
                                 fsw/landing.cpp fsw/pilot.cpp
                                 fsw/takeoff.cpp)
target_include_directories(glidepath_fsw PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(glidepath_fsw PUBLIC Eigen3::Eigen
                                             PRIVATE glidepath_warnings)

add_library(glidepath_sim STATIC sim/plant.cpp sim/sensors.cpp)
target_link_libraries(glidepath_sim PUBLIC glidepath_fsw PRIVATE libJSBSim
                                             glidepath_warnings)
target_compile_definitions(
  glidepath_sim PUBLIC GLIDEPATH_JSBSIM_ROOT="${jsbsim_SOURCE_DIR}")

add_library(glidepath_app STATIC app/flight.cpp app/scenarios.cpp)
target_link_libraries(glidepath_app PUBLIC glidepath_sim glidepath_fsw
                                    PRIVATE glidepath_warnings)

add_executable(glidepath app/main.cpp)
target_link_libraries(glidepath PRIVATE glidepath_app glidepath_warnings)

add_executable(glidepath_fsw_tests tests/fsw/allocation_counter.cpp
                                   tests/fsw/test_attitude.cpp
                                   tests/fsw/test_autopilot.cpp
                                   tests/fsw/test_estimator.cpp
                                   tests/fsw/test_ground.cpp
                                   tests/fsw/test_guidance.cpp
                                   tests/fsw/test_landing.cpp
                                   tests/fsw/test_nav_filter.cpp
                                   tests/fsw/test_pilot.cpp
                                   tests/fsw/test_takeoff.cpp)
target_link_libraries(
  glidepath_fsw_tests
  PRIVATE glidepath_fsw glidepath_warnings Catch2::Catch2WithMain)
catch_discover_tests(glidepath_fsw_tests)

add_executable(glidepath_tests tests/sim/test_plant.cpp
                               tests/sim/test_sensors.cpp
                               tests/app/test_estimate.cpp
                               tests/sim/test_autopilot_loop.cpp
                               tests/app/test_scenarios.cpp
                               tests/app/test_approach.cpp
                               tests/app/test_autoland.cpp
                               tests/app/test_takeoff.cpp)
target_link_libraries(glidepath_tests PRIVATE glidepath_app glidepath_warnings
                                              Catch2::Catch2WithMain)
catch_discover_tests(glidepath_tests)