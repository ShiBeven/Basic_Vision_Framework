cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_subdirectory(serial)

# ---- HikRobot SDK (optional) ----
set(HIKROBOT_SDK_HINT_PATHS
  $ENV{HIKROBOT_SDK_ROOT}
  $ENV{MVCAM_SDK_ROOT}
  $ENV{MVCAM_COMMON_RUNENV}
  /opt/MVS
  /usr/local/MVS
  /opt/hikrobot/MVS
  /opt/HikRobot/MVS
  ${CMAKE_SOURCE_DIR}/../src/dependencies/hik_camera_ros2_driver/hikSDK
  ${CMAKE_CURRENT_SOURCE_DIR}/hikrobot
)

find_path(HIKROBOT_INCLUDE_DIR
  NAMES MvCameraControl.h
  PATHS ${HIKROBOT_SDK_HINT_PATHS}
  PATH_SUFFIXES include MvImport/include
)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(HIKROBOT_LIB_SUFFIXES lib lib/64 lib/amd64 MvImport/lib/64 MvImport/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(HIKROBOT_LIB_SUFFIXES lib lib/arm64 MvImport/lib/arm64)
else()
  message(WARNING "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}. HikRobot support disabled.")
  set(HIKROBOT_INCLUDE_DIR "")
  set(HIKROBOT_MVCAMERA_LIBRARY "")
endif()

if(HIKROBOT_INCLUDE_DIR)
  find_library(HIKROBOT_MVCAMERA_LIBRARY
    NAMES MvCameraControl
    PATHS ${HIKROBOT_SDK_HINT_PATHS}
    PATH_SUFFIXES ${HIKROBOT_LIB_SUFFIXES}
  )
endif()

if(NOT HIKROBOT_INCLUDE_DIR OR NOT HIKROBOT_MVCAMERA_LIBRARY)
  set(SP_VISION_HAS_HIKROBOT OFF)
  message(WARNING
    "HikRobot SDK not found. HikRobot camera support will be disabled. "
    "Set HIKROBOT_SDK_ROOT if you need it.")
else()
  set(SP_VISION_HAS_HIKROBOT ON)
  get_filename_component(HIKROBOT_LIBRARY_DIR "${HIKROBOT_MVCAMERA_LIBRARY}" DIRECTORY)
  message(STATUS "Using HikRobot SDK include dir: ${HIKROBOT_INCLUDE_DIR}")
  message(STATUS "Using HikRobot SDK library dir: ${HIKROBOT_LIBRARY_DIR}")
endif()

# ---- IO library sources ----
set(IO_SOURCES
  camera.cpp
  gimbal/gimbal.cpp
  usbcamera/usbcamera.cpp
)

if(SP_VISION_HAS_HIKROBOT)
  list(APPEND IO_SOURCES hikrobot/hikrobot.cpp)
endif()

add_library(io STATIC ${IO_SOURCES})

target_include_directories(io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(io yaml-cpp serial)

if(SP_VISION_HAS_HIKROBOT)
  target_include_directories(io PUBLIC "${HIKROBOT_INCLUDE_DIR}")
  target_link_directories(io PUBLIC "${HIKROBOT_LIBRARY_DIR}")
  target_link_libraries(io "${HIKROBOT_MVCAMERA_LIBRARY}")
  target_compile_definitions(io PUBLIC SP_VISION_HAS_HIKROBOT=1)
  # libusb 仅被 hikrobot.cpp 使用 (reset_usb)，故随 HikRobot 支持一并链接，
  # 避免在无 HikRobot SDK 的环境上仍强制要求 libusb。
  target_link_libraries(io usb-1.0)
endif()
