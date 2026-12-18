cmake_minimum_required(VERSION 3.24)
project(ur10_mac LANGUAGES C CXX)
if(APPLE)
  enable_language(OBJCXX)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Boost REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(glfw3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)

# MuJoCo itself comes from the Python package (pip install mujoco).
if(NOT MUJOCO_DIR)
  execute_process(COMMAND python3 -c "import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent)"
                  OUTPUT_VARIABLE MUJOCO_DIR OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
endif()
file(GLOB MUJOCO_LIBRARY "${MUJOCO_DIR}/libmujoco.*.dylib" "${MUJOCO_DIR}/libmujoco.so.*")
string(REGEX MATCH "[0-9]+\\.[0-9]+\\.[0-9]+" MUJOCO_VERSION "${MUJOCO_LIBRARY}")
if(NOT MUJOCO_VERSION)
  message(FATAL_ERROR "no MuJoCo library in ${MUJOCO_DIR}, set -DMUJOCO_DIR=...")
endif()
message(STATUS "MuJoCo ${MUJOCO_VERSION} from ${MUJOCO_DIR}")
if(APPLE)  # the library expects to live in an app bundle: use a copy with a plain name
  set(library "${CMAKE_BINARY_DIR}/mujoco/libmujoco.${MUJOCO_VERSION}.dylib")
  if(NOT EXISTS "${library}")
    file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/mujoco")
    file(COPY_FILE "${MUJOCO_LIBRARY}" "${library}.tmp")
    execute_process(COMMAND install_name_tool -id "@rpath/libmujoco.${MUJOCO_VERSION}.dylib" "${library}.tmp"
                    ERROR_QUIET COMMAND_ERROR_IS_FATAL ANY)
    execute_process(COMMAND codesign --force --sign - "${library}.tmp" ERROR_QUIET COMMAND_ERROR_IS_FATAL ANY)
    file(RENAME "${library}.tmp" "${library}")
  endif()
  set(MUJOCO_LIBRARY "${library}")
endif()
add_library(mujoco SHARED IMPORTED)
set_target_properties(mujoco PROPERTIES IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
                      INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_DIR}/include")

# The window: source code of MuJoCo's "simulate" in the same version, and two small libraries. Only downloaded here.
include(FetchContent)
FetchContent_Declare(simulate GIT_REPOSITORY https://github.com/google-deepmind/mujoco.git
                     GIT_TAG ${MUJOCO_VERSION} GIT_SHALLOW ON SOURCE_SUBDIR none)
FetchContent_Declare(lodepng GIT_REPOSITORY https://github.com/lvandeve/lodepng.git
                     GIT_TAG 22561883dd63fd1850f18e1f6adac321e4f609b0 SOURCE_SUBDIR none)
FetchContent_Declare(stb GIT_REPOSITORY https://github.com/nothings/stb.git
                     GIT_TAG 21866938dc8288aec83f31bb02e655a0d3847cd7 SOURCE_SUBDIR none)
FetchContent_MakeAvailable(simulate lodepng stb)
set(window "${simulate_SOURCE_DIR}/simulate")
add_library(simulate STATIC ${window}/simulate.cc ${window}/platform_ui_adapter.cc ${window}/glfw_adapter.cc
            ${window}/glfw_dispatch.cc ${lodepng_SOURCE_DIR}/lodepng.cpp)
target_include_directories(simulate SYSTEM PUBLIC ${window} PRIVATE ${lodepng_SOURCE_DIR})
target_link_libraries(simulate PUBLIC mujoco glfw Threads::Threads)
if(APPLE)
  target_sources(simulate PRIVATE ${window}/macos_gui.mm ${window}/glfw_corevideo.mm)
  target_compile_options(simulate PRIVATE -Wno-deprecated-declarations)
  target_link_libraries(simulate PUBLIC "-framework Cocoa" "-framework CoreVideo")
endif()

add_library(ur10 STATIC src/foxglove.cpp src/robot_link.cpp src/object_stream.cpp src/object_memory.cpp
            src/controller.cpp src/gripper_model.cpp src/pick_plan.cpp src/into_box.cpp src/arm_ik.cpp src/text_panel.cpp src/viewer.cpp src/control_options.cpp
            src/control_app.cpp)
target_include_directories(ur10 PUBLIC include)
target_include_directories(ur10 SYSTEM PRIVATE ${stb_SOURCE_DIR} ${Boost_INCLUDE_DIRS})
target_compile_definitions(ur10 PRIVATE MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../models")
target_compile_options(ur10 PUBLIC -Wall -Wextra)
target_link_libraries(ur10 PUBLIC mujoco simulate Eigen3::Eigen nlohmann_json::nlohmann_json Threads::Threads)

add_library(hand_teleop STATIC src/hand_receiver.cpp src/hand_control.cpp)
target_link_libraries(hand_teleop PUBLIC ur10)
add_executable(mujoco_hand apps/mujoco_hand.cpp)
target_link_libraries(mujoco_hand hand_teleop)
target_compile_definitions(mujoco_hand PRIVATE HAND_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../hand_tracking/config.json")

foreach(app mujoco_control mujoco_mirror monitor)
  add_executable(${app} apps/${app}.cpp)
  target_link_libraries(${app} ur10)
endforeach()

include(CTest)
if(BUILD_TESTING)
  FetchContent_Declare(googletest GIT_REPOSITORY https://github.com/google/googletest.git GIT_TAG v1.15.2 GIT_SHALLOW ON)
  FetchContent_MakeAvailable(googletest)
  add_executable(test_ur10 test/test_objects.cpp test/test_motion.cpp test/test_robot_link.cpp)
  target_include_directories(test_ur10 SYSTEM PRIVATE ${Boost_INCLUDE_DIRS})
  target_link_libraries(test_ur10 ur10 GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(test_ur10)
  add_executable(test_hand_control test/test_hand_control.cpp)
  target_link_libraries(test_hand_control hand_teleop GTest::gtest_main)
  gtest_discover_tests(test_hand_control)
endif()
