# Host build of the firmware cores as shared libraries for the simulators (ctypes).
#   cmake -S firmware -B firmware/build/cmake && cmake --build firmware/build/cmake
# Libraries are written to firmware/build/ (same place as the Makefile build).
cmake_minimum_required(VERSION 3.10)
project(slrc2016_firmware_cores CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(OUT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/build)
file(GLOB AUTO_SRC ${CMAKE_CURRENT_SOURCE_DIR}/auto_bot/src/*.cpp)
file(GLOB MANUAL_SRC ${CMAKE_CURRENT_SOURCE_DIR}/manual_bot/src/*.cpp)

add_library(auto_core SHARED ${AUTO_SRC})
add_library(manual_core SHARED ${MANUAL_SRC})
foreach(t auto_core manual_core)
  target_compile_options(${t} PRIVATE -Wall -Wextra)
  set_target_properties(${t} PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${OUT_DIR})
endforeach()
