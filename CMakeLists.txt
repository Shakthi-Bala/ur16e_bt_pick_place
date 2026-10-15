cmake_minimum_required(VERSION 3.16)
project(ur16e_bt_pick_place LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

option(URBT_BUILD_TESTS "Build the GoogleTest suite" ON)
option(URBT_BUILD_SIM "Build the MuJoCo simulation backend (needs MuJoCo + OSMesa)" OFF)
option(URBT_SANITIZE "Build with AddressSanitizer + UBSan" OFF)

if(URBT_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

find_package(behaviortree_cpp 4 REQUIRED)
# The ROS package exports behaviortree_cpp::behaviortree_cpp, a standalone build BT::behaviortree_cpp.
if(TARGET behaviortree_cpp::behaviortree_cpp)
  set(URBT_BT_TARGET behaviortree_cpp::behaviortree_cpp)
else()
  set(URBT_BT_TARGET BT::behaviortree_cpp)
endif()
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

# --- core: interfaces, BT leaf nodes, record/replay, scripted fake robot -----
add_library(urbt_core
  src/grasp_planner.cpp
  src/outcome_script.cpp
  src/skill_nodes.cpp
  src/trial.cpp
  src/fake_robot.cpp
)
target_include_directories(urbt_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(urbt_core PUBLIC ${URBT_BT_TARGET} Eigen3::Eigen)
target_compile_options(urbt_core PRIVATE -Wall -Wextra -Wpedantic)

set(URBT_TREES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/trees")

add_executable(urbt_replay src/replay_main.cpp)
target_link_libraries(urbt_replay PRIVATE urbt_core)
target_compile_definitions(urbt_replay PRIVATE URBT_TREES_DIR="${URBT_TREES_DIR}")

# --- tests ------------------------------------------------------------------
if(URBT_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(urbt_tests test/test_recovery.cpp test/test_failure_log.cpp)
  target_link_libraries(urbt_tests PRIVATE urbt_core GTest::gtest_main)
  target_compile_definitions(urbt_tests PRIVATE
    URBT_TREES_DIR="${URBT_TREES_DIR}"
    URBT_FAILURE_LOG="${CMAKE_CURRENT_SOURCE_DIR}/test/failure_log.csv")
  # Each failure_log.csv row is its own test case: editing the CSV rebuilds the
  # test binary, which re-runs test discovery.
  set_source_files_properties(test/test_failure_log.cpp PROPERTIES
    OBJECT_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/failure_log.csv)
  gtest_discover_tests(urbt_tests DISCOVERY_MODE PRE_TEST)
endif()

# --- MuJoCo backend -------------------------------------------------------------
if(URBT_BUILD_SIM)
  add_subdirectory(sim)
endif()
