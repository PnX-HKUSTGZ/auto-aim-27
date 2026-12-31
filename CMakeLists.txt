cmake_minimum_required(VERSION 3.16.3)

set(_sentry_unavailable_targets
    sentry sentry_bp sentry_debug sentry_multithread publish_test subscribe_test)

# Reuse this file in script mode for build-time diagnostics, without a separate script.
if(CMAKE_SCRIPT_MODE_FILE)
  if(DEFINED SENTRY_REPORT_TARGET)
    set(_sentry_unavailable_targets "${SENTRY_REPORT_TARGET}")
  endif()
  set(_report "[构建警告] 缺少依赖: ${SENTRY_MISSING_DEPENDENCIES_TEXT}\n")
  foreach(_target IN LISTS _sentry_unavailable_targets)
    set(_program "${SENTRY_PROGRAM_DIRECTORY}/${_target}${SENTRY_EXECUTABLE_SUFFIX}")
    if(EXISTS "${_program}")
      string(APPEND _report
          "  [未被更新] ${_target}: ${_program}（现有文件被保留，不能视为本次构建产物）\n")
    else()
      string(APPEND _report
          "  [未被成功创建] ${_target}: ${_program}（缺少依赖，本次构建跳过）\n")
    endif()
  endforeach()
  string(APPEND _report
      "请 source ROS 2 和决策工作区的 install/setup.bash，再重新运行 cmake -S . -B build。\n"
      "若只需自瞄，可显式配置 -DSENTRY_AIM_ONLY=ON（禁用决策和导航通信）。\n"
      "其他目标不受影响。")
  execute_process(COMMAND ${CMAKE_COMMAND} -E env CLICOLOR_FORCE=1
      ${CMAKE_COMMAND} -E cmake_echo_color --red "${_report}")
  return()
endif()

project(sp_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
message(STATUS "--------------------CMAKE_BUILD_TYPE: ${CMAKE_BUILD_TYPE}--------------------")

option(
  SENTRY_AIM_ONLY
  "Build sentry without ROS 2 decision and navigation integration"
  OFF)

set(SENTRY_ROS2_AVAILABLE OFF)
set(_sentry_ros2_dependencies
    ament_cmake
    rclcpp
    std_msgs
    geometry_msgs
    std_srvs
    rosidl_typesupport_cpp
    sentry_interfaces)

if(SENTRY_AIM_ONLY)
  message(STATUS "Sentry mode: AIM ONLY (ROS 2 decision/navigation integration disabled)")
else()
  set(_sentry_missing_dependencies)
  foreach(package IN LISTS _sentry_ros2_dependencies)
    find_package(${package} QUIET)
    if(NOT ${package}_FOUND)
      list(APPEND _sentry_missing_dependencies ${package})
    endif()
  endforeach()

  if(_sentry_missing_dependencies)
    string(JOIN ", " SENTRY_MISSING_DEPENDENCIES_TEXT ${_sentry_missing_dependencies})
    set(_sentry_report_command ${CMAKE_COMMAND}
        "-DSENTRY_MISSING_DEPENDENCIES_TEXT=${SENTRY_MISSING_DEPENDENCIES_TEXT}"
        "-DSENTRY_PROGRAM_DIRECTORY=${CMAKE_CURRENT_BINARY_DIR}"
        "-DSENTRY_EXECUTABLE_SUFFIX=${CMAKE_EXECUTABLE_SUFFIX}")
    execute_process(COMMAND ${_sentry_report_command} -P "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt")
    # Repeat the warning on incremental builds, even when CMake does not reconfigure.
    add_custom_target(sentry_dependency_warning ALL
        COMMAND ${_sentry_report_command} -P "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt"
        VERBATIM)
  else()
    set(SENTRY_ROS2_AVAILABLE ON)
    message(STATUS "Sentry mode: FULL (ROS 2 decision/navigation integration enabled)")
  endif()
endif()

find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake/")
find_package(OpenVINO REQUIRED)

# Prefer the distribution Ceres package when it is available. A Ceres copy in
# /usr/local can otherwise take precedence even when it was built against an
# incompatible glog/SuiteSparse ABI. Set SP_VISION_CERES_DIR explicitly to use
# a different installation.
set(SP_VISION_CERES_DIR "" CACHE PATH "Ceres CMake package directory used by sp_vision")
if(CMAKE_LIBRARY_ARCHITECTURE)
  set(_sp_vision_system_ceres_dir
      "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/cmake/Ceres")
endif()
if(NOT SP_VISION_CERES_DIR
   AND EXISTS "${_sp_vision_system_ceres_dir}/CeresConfig.cmake")
  set(SP_VISION_CERES_DIR "${_sp_vision_system_ceres_dir}" CACHE PATH
      "Ceres CMake package directory used by sp_vision" FORCE)
endif()
if(SP_VISION_CERES_DIR)
  set(Ceres_DIR "${SP_VISION_CERES_DIR}" CACHE PATH "Ceres package directory" FORCE)
endif()
find_package(Ceres REQUIRED)

# The local g2o installation adds /usr/local/lib to generated runtime paths.
# Use the selected system Ceres before that directory, even when a shell has
# also placed /usr/local/lib first in LD_LIBRARY_PATH.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux"
   AND Ceres_DIR STREQUAL _sp_vision_system_ceres_dir)
  list(PREPEND CMAKE_BUILD_RPATH "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}")
endif()

# For a custom dependency installation, pass -DCMAKE_PREFIX_PATH=<install-prefix>.
find_package(g2o REQUIRED)
find_package(Sophus REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})


add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/auto_aim)
add_subdirectory(tasks/auto_buff)
add_subdirectory(tasks/omniperception)

####################src###################
add_executable(standard src/standard.cpp)
add_executable(mt_standard src/mt_standard.cpp)
add_executable(standard_mpc src/standard_mpc.cpp)
add_executable(
    auto_aim_debug_mpc
    src/auto_aim_debug_mpc.cpp
    tasks/auto_aim/auto_aim_scene.cpp)
add_executable(mt_auto_aim_debug src/mt_auto_aim_debug.cpp)
add_executable(auto_buff_debug src/auto_buff_debug.cpp)
add_executable(auto_buff_debug_mpc src/auto_buff_debug_mpc.cpp)

# Foxglove transport is linked into visualizers, sentry, and visualization tests.
find_package(Boost 1.70 REQUIRED)
find_package(Threads REQUIRED)
file(READ "${PROJECT_SOURCE_DIR}/assets/foxglove/SceneUpdate.json" FOXGLOVE_SCENE_SCHEMA)
file(READ "${PROJECT_SOURCE_DIR}/assets/foxglove/FrameTransform.json" FOXGLOVE_TRANSFORM_SCHEMA)
configure_file(tools/foxglove_scene_schema.hpp.in generated/foxglove_scene_schema.hpp @ONLY)
add_library(buff_visualization STATIC tools/foxglove_server.cpp tasks/auto_buff/rune_scene.cpp)
target_link_libraries(buff_visualization PUBLIC Boost::boost Threads::Threads nlohmann_json::nlohmann_json)
target_include_directories(buff_visualization PUBLIC "${PROJECT_BINARY_DIR}/generated")
target_link_libraries(auto_buff_debug_mpc buff_visualization)
target_link_libraries(auto_aim_debug_mpc buff_visualization)
add_executable(uav src/uav.cpp)
add_executable(uav_debug src/uav_debug.cpp)

target_link_libraries(standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(mt_standard ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(standard_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(auto_aim_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(mt_auto_aim_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(auto_buff_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
target_link_libraries(auto_buff_debug_mpc ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
target_link_libraries(uav ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim auto_buff tools io)
target_link_libraries(uav_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

##################calibration################
add_executable(capture calibration/capture.cpp)
add_executable(calibrate_camera calibration/calibrate_camera.cpp)
add_executable(calibrate_gimbal_imu calibration/calibrate_gimbal_imu.cpp)
add_executable(calibrate_handeye calibration/calibrate_handeye.cpp)
add_executable(calibrate_robotworld_handeye calibration/calibrate_robotworld_handeye.cpp)
add_library(handeye_vertical STATIC calibration/handeye_vertical.cpp)
target_link_libraries(handeye_vertical PUBLIC ${OpenCV_LIBS})
add_executable(calibrate_handeye_vertical calibration/calibrate_handeye_vertical.cpp)
target_link_libraries(calibrate_handeye_vertical handeye_vertical fmt::fmt yaml-cpp tools)
add_executable(split_video calibration/split_video.cpp)

target_link_libraries(capture ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(calibrate_gimbal_imu ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(calibrate_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(calibrate_robotworld_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp tools)
target_link_libraries(split_video ${OpenCV_LIBS} fmt::fmt tools)

##################tests##################
add_executable(
    auto_aim_test
    tests/auto_aim_test.cpp
    tasks/auto_aim/auto_aim_scene.cpp)
add_executable(
    auto_aim_scene_test
    tests/auto_aim_scene_test.cpp
    tasks/auto_aim/auto_aim_scene.cpp)
add_executable(auto_buff_test tests/auto_buff_test.cpp)
add_executable(rune_camera_test tests/rune_camera_test.cpp)
add_executable(rune_motion_estimator_test tests/rune_motion_estimator_test.cpp)
add_executable(rune_decision_state_machine_test tests/rune_decision_state_machine_test.cpp)
add_executable(rune_scene_test tests/rune_scene_test.cpp)
target_link_libraries(rune_scene_test buff_visualization auto_buff tools io ${OpenCV_LIBS} fmt::fmt yaml-cpp)
add_executable(camera_detect_test tests/camera_detect_test.cpp)
add_executable(camera_test tests/camera_test.cpp)
add_executable(camera_thread_test tests/camera_thread_test.cpp)
add_executable(cboard_test tests/cboard_test.cpp)
add_executable(fire_test tests/fire_test.cpp)
add_executable(detector_video_test tests/detector_video_test.cpp)
add_executable(gimbal_response_test tests/gimbal_response_test.cpp)
add_executable(multi_usbcamera_test tests/multi_usbcamera_test.cpp)
add_executable(usbcamera_detect_test tests/usbcamera_detect_test.cpp)
add_executable(usbcamera_test tests/usbcamera_test.cpp)
add_executable(handeye_test tests/handeye_test.cpp)
add_executable(dm_test tests/dm_test.cpp)
add_executable(minimum_vision_system tests/minimum_vision_system.cpp)

target_link_libraries(
    auto_aim_test
    buff_visualization ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
target_link_libraries(
    auto_aim_scene_test
    buff_visualization ${OpenCV_LIBS} fmt::fmt yaml-cpp nlohmann_json::nlohmann_json tools io auto_aim)
target_link_libraries(auto_buff_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
target_link_libraries(rune_camera_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
target_link_libraries(rune_motion_estimator_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
target_link_libraries(
    rune_decision_state_machine_test
    ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_buff tools io)
target_link_libraries(camera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools auto_aim io)
target_link_libraries(camera_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(camera_thread_test ${OpenCV_LIBS} fmt::fmt auto_aim tools io)
target_link_libraries(cboard_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(fire_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(detector_video_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
target_link_libraries(gimbal_response_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(multi_usbcamera_test ${OpenCV_LIBS} fmt::fmt tools io)
target_link_libraries(usbcamera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
target_link_libraries(usbcamera_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(handeye_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)
target_link_libraries(dm_test ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io)
target_link_libraries(minimum_vision_system ${OpenCV_LIBS} fmt::fmt yaml-cpp tools io auto_aim)

add_executable(gimbal_test tests/gimbal_test.cpp)
target_link_libraries(gimbal_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(planner_test tests/planner_test.cpp)
target_link_libraries(planner_test ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

add_executable(planner_test_offline tests/planner_test_offline.cpp)
target_link_libraries(planner_test_offline ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim tools io)

function(add_sentry_executable target source)
    add_executable(${target} ${source})
    if(SENTRY_ROS2_AVAILABLE)
        target_link_libraries(${target} sentry_ros2)
    endif()
    target_link_libraries(${target} ${OpenCV_LIBS} fmt::fmt yaml-cpp auto_aim omniperception tools io)
endfunction()

function(add_unavailable_sentry_target target)
    add_custom_target(${target}
        COMMAND ${_sentry_report_command} "-DSENTRY_REPORT_TARGET=${target}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt"
        COMMAND ${CMAKE_COMMAND} -E false
        VERBATIM)
endfunction()

if(SENTRY_AIM_ONLY OR SENTRY_ROS2_AVAILABLE)
    add_sentry_executable(sentry src/sentry.cpp)
    target_sources(sentry PRIVATE tasks/auto_aim/auto_aim_scene.cpp)
    target_link_libraries(sentry buff_visualization)
    add_sentry_executable(sentry_bp src/sentry_bp.cpp)
    add_sentry_executable(sentry_debug src/sentry_debug.cpp)
    add_sentry_executable(sentry_multithread src/sentry_multithread.cpp)
else()
    add_unavailable_sentry_target(sentry)
    add_unavailable_sentry_target(sentry_bp)
    add_unavailable_sentry_target(sentry_debug)
    add_unavailable_sentry_target(sentry_multithread)
endif()

# ROS 2 通信测试只在完整哨兵模式下有意义。
if(SENTRY_ROS2_AVAILABLE)
    add_executable(publish_test tests/publish_test.cpp)
    add_executable(subscribe_test tests/subscribe_test.cpp)
    # add_executable(topic_loop_test tests/topic_loop_test.cpp) sp_msgs强依赖，暂不处理

    ament_target_dependencies(publish_test rclcpp)
    ament_target_dependencies(subscribe_test rclcpp)
    # ament_target_dependencies(topic_loop_test rclcpp)

    target_link_libraries(publish_test ${OpenCV_LIBS} fmt::fmt tools io auto_aim sentry_ros2)
    target_link_libraries(subscribe_test ${OpenCV_LIBS} fmt::fmt tools io sentry_ros2)
    # target_link_libraries(topic_loop_test ${OpenCV_LIBS} fmt::fmt tools io)
elseif(NOT SENTRY_AIM_ONLY)
    add_unavailable_sentry_target(publish_test)
    add_unavailable_sentry_target(subscribe_test)
endif()
