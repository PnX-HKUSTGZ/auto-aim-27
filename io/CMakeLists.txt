cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_subdirectory(serial)

# 创建目标 io
add_library(io STATIC 
    hikrobot/hikrobot.cpp    
    mindvision/mindvision.cpp  
    usbcamera/usbcamera.cpp  
    camera.cpp
    cboard.cpp
    dm_imu/dm_imu.cpp
    gimbal/gimbal.cpp
    gimbal/gimbal_log.cpp
)

# hikrobot
target_include_directories(io PUBLIC hikrobot/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(io PUBLIC hikrobot/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(io PUBLIC hikrobot/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

# mindvision
target_include_directories(io PUBLIC mindvision/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(io PUBLIC mindvision/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(io PUBLIC mindvision/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

target_link_libraries(io MvCameraControl MVSDK usb-1.0 yaml-cpp serial)

if(SENTRY_ROS2_AVAILABLE)
    # ROS 2 只属于完整哨兵程序，不通过通用 io 传递给其他兵种。
    add_library(sentry_ros2 STATIC
        ros2/publish2nav.cpp
        ros2/publish2DecisionMaking.cpp
        ros2/ros2.cpp
        ros2/subscribe2decision.cpp
        ros2/subscribe2nav.cpp
    )
    target_compile_definitions(sentry_ros2 PUBLIC SP_VISION_WITH_ROS2)
    target_link_libraries(sentry_ros2 PUBLIC io)

    ament_target_dependencies(
        sentry_ros2 PUBLIC rclcpp std_msgs geometry_msgs std_srvs sentry_interfaces)
endif()
