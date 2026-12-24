cmake_minimum_required(VERSION 3.20)
project(mosaic_native LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
execute_process(
  COMMAND "${Python3_EXECUTABLE}" -m pybind11 --cmakedir
  OUTPUT_VARIABLE PYBIND11_CMAKE_DIR
  OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE PYBIND11_DIR_RESULT
)
if(NOT PYBIND11_DIR_RESULT EQUAL 0)
  message(FATAL_ERROR "Could not locate pybind11 CMake directory")
endif()
list(APPEND CMAKE_PREFIX_PATH "${PYBIND11_CMAKE_DIR}")
find_package(pybind11 CONFIG REQUIRED)

add_library(mosaic_core STATIC
  src/geometry.cpp
  src/collision.cpp
  src/uncertainty.cpp
  src/trajectory.cpp
)
target_include_directories(mosaic_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
if(MSVC)
  target_compile_options(mosaic_core PRIVATE $<$<CONFIG:Release>:/O2> /W4)
else()
  target_compile_options(mosaic_core PRIVATE -O3 -Wall -Wextra)
endif()

pybind11_add_module(mosaic_native src/bindings.cpp)
target_link_libraries(mosaic_native PRIVATE mosaic_core)

enable_testing()
add_executable(mosaic_core_tests
  tests/test_main.cpp
  tests/test_geometry.cpp
  tests/test_collision.cpp
  tests/test_uncertainty.cpp
)
target_link_libraries(mosaic_core_tests PRIVATE mosaic_core)
add_test(NAME mosaic_core_tests COMMAND mosaic_core_tests)
