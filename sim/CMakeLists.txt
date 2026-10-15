# MuJoCo backend: physics, wrist RGB-D perception, IK + RRT-Connect planning.

# MuJoCo from an official release (MUJOCO_DIR/{include,lib}) or the pip wheel
# (which ships libmujoco and the headers).
set(MUJOCO_DIR "" CACHE PATH "MuJoCo release dir, or the mujoco python package dir")
if(NOT MUJOCO_DIR)
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  execute_process(
    COMMAND ${Python3_EXECUTABLE} -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
    OUTPUT_VARIABLE MUJOCO_DIR OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
endif()
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h HINTS ${MUJOCO_DIR}/include REQUIRED)
file(GLOB MUJOCO_LIBRARY ${MUJOCO_DIR}/lib/libmujoco.so* ${MUJOCO_DIR}/libmujoco.so*)
if(NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR "libmujoco not found under MUJOCO_DIR=${MUJOCO_DIR}")
endif()
list(GET MUJOCO_LIBRARY 0 MUJOCO_LIBRARY)
message(STATUS "MuJoCo: ${MUJOCO_LIBRARY}")
add_library(mujoco::mujoco SHARED IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION ${MUJOCO_LIBRARY}
  INTERFACE_INCLUDE_DIRECTORIES ${MUJOCO_INCLUDE_DIR})

find_path(EGL_INCLUDE_DIR EGL/egl.h REQUIRED)
find_library(EGL_LIBRARY EGL REQUIRED)

add_library(urbt_sim_lib
  src/kinematics.cpp
  src/world.cpp
  src/planner.cpp
  src/camera.cpp
  src/sim_robot.cpp
  src/scenario.cpp
)
target_include_directories(urbt_sim_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include ${EGL_INCLUDE_DIR})
target_link_libraries(urbt_sim_lib PUBLIC urbt_core mujoco::mujoco ${EGL_LIBRARY})
target_compile_options(urbt_sim_lib PRIVATE -Wall -Wextra)
target_compile_definitions(urbt_sim_lib PUBLIC URBT_MODELS_DIR="${PROJECT_SOURCE_DIR}/models")

add_executable(urbt_sim apps/sim_main.cpp)
target_link_libraries(urbt_sim PRIVATE urbt_sim_lib)
target_compile_definitions(urbt_sim PRIVATE URBT_TREES_DIR="${URBT_TREES_DIR}")

if(URBT_BUILD_TESTS)
  add_executable(urbt_sim_tests test/test_kinematics.cpp)
  target_link_libraries(urbt_sim_tests PRIVATE urbt_sim_lib GTest::gtest_main)
  gtest_discover_tests(urbt_sim_tests DISCOVERY_MODE PRE_TEST)
endif()
