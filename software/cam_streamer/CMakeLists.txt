cmake_minimum_required(VERSION 3.16)
project(cam_streamer CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(CAM_STREAMER_NO_REALSENSE "Compilar sin librealsense2 (solo pruebas en PC)" OFF)

find_package(Threads REQUIRED)
find_package(JPEG REQUIRED)  # libjpeg-turbo8-dev (API libjpeg clasica)

add_executable(cam_streamer main.cpp)
target_compile_options(cam_streamer PRIVATE -Wall -Wextra)
target_link_libraries(cam_streamer PRIVATE Threads::Threads JPEG::JPEG)

if(NOT CAM_STREAMER_NO_REALSENSE)
  # En la Pi: source /opt/ros/jazzy/setup.bash (o -DCMAKE_PREFIX_PATH=/opt/ros/jazzy)
  find_package(realsense2 REQUIRED)
  target_compile_definitions(cam_streamer PRIVATE HAVE_REALSENSE)
  target_link_libraries(cam_streamer PRIVATE realsense2::realsense2)
endif()
