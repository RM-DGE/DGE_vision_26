cmake_minimum_required(VERSION 3.16)

# libserial
find_package(libserial QUIET)

# 如果找不到，尝试使用pkg-config
if(NOT libserial_FOUND)
    message(STATUS "Using pkg-config to find libserial")
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(LIBSERIAL REQUIRED libserial)

    # 设置包含目录和链接库
    include_directories(${LIBSERIAL_INCLUDE_DIRS})
    link_directories(${LIBSERIAL_LIBRARY_DIRS})

    set(LIBSERIAL_LIBRARIES ${LIBSERIAL_LINK_LIBRARIES})
else()
    set(LIBSERIAL_LIBRARIES libserial::serial)
endif()

# 创建目标 io
add_library(io STATIC
    hikrobot/hikrobot.cpp
    usbcamera/usbcamera.cpp
    camera.cpp
    cboard.cpp
    Daedalus/daedalus_camera.cpp
)

# Daedalus 仿真器 IPC 适配层（协议头在 io/Daedalus/，header-only，无额外链接）
target_include_directories(io PUBLIC Daedalus)

# hikrobot
# x86_64 使用系统 MVS，aarch64 使用仓库中的 SDK。
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_include_directories(io PUBLIC /opt/MVS/include)
  target_link_directories(io PUBLIC /opt/MVS/lib/64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_include_directories(io PUBLIC hikrobot/include)
  target_link_directories(io PUBLIC hikrobot/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

target_link_libraries(io PUBLIC
    MvCameraControl
    ${LIBUSB_LIBRARIES}
    yaml-cpp
    ${LIBSERIAL_LIBRARIES}
)

# ---------- Foxglove（官方 C++ SDK，原样 vendor 在 foxglove/，用法同 hikrobot/）----------
# 只编 SDK 的 C++ 包装层（12 个源文件）；不要用 src/*.cpp 通配，
# 否则会引入 remote_access.cpp 的未实现 gateway 符号。
add_library(foxglove_cpp STATIC
    foxglove/src/channel.cpp
    foxglove/src/connection_graph.cpp
    foxglove/src/context.cpp
    foxglove/src/error.cpp
    foxglove/src/fetch_asset.cpp
    foxglove/src/foxglove.cpp
    foxglove/src/mcap.cpp
    foxglove/src/messages.cpp
    foxglove/src/parameter.cpp
    foxglove/src/service.cpp
    foxglove/src/websocket.cpp
    foxglove/src/system_info.cpp
)
target_include_directories(foxglove_cpp SYSTEM PUBLIC foxglove/include)
target_link_libraries(foxglove_cpp PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/foxglove/lib/libfoxglove.a"
    pthread dl m
)

target_link_libraries(io PUBLIC foxglove_cpp)

# ROS 2 桥接单独编译，主相机跟踪不依赖 ROS。
if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND sensor_msgs_FOUND
   AND geometry_msgs_FOUND AND sp_msgs_FOUND AND rosidl_typesupport_cpp_FOUND)
  message(STATUS "ROS2 found: building io_ros2 bridge")
  add_library(io_ros2 STATIC
    ros2/mcu_ros_bridge.cpp
  )
  target_include_directories(io_ros2 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(io_ros2 io)
  ament_target_dependencies(io_ros2 rclcpp std_msgs sensor_msgs geometry_msgs sp_msgs)
else()
  message(STATUS "ROS2/sp_msgs not found: skipping io_ros2 (build ros2_ws/build.sh first)")
endif()
