cmake_minimum_required(VERSION 3.16)
project(cj4_systems VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(CJ4_BUILD_TESTS "Build the test suite" ON)
option(CJ4_SANITIZE "Build with address and undefined behaviour sanitizers" OFF)
set(XPLANE_SDK_DIR "" CACHE PATH "Unpacked X-Plane SDK; the plugin is built when this is set")

add_library(cj4_warnings INTERFACE)
if(MSVC)
  target_compile_options(cj4_warnings INTERFACE /W4)
else()
  target_compile_options(cj4_warnings INTERFACE -Wall -Wextra -Wshadow -Wpedantic)
endif()

if(CJ4_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer
                      -fno-sanitize-recover=undefined)
  add_link_options(-fsanitize=address,undefined)
endif()

file(GLOB CJ4_CORE_SOURCES CONFIGURE_DEPENDS core/src/*.cpp)
add_library(cj4_core STATIC ${CJ4_CORE_SOURCES})
target_include_directories(cj4_core PUBLIC core/include PRIVATE core/src)
target_link_libraries(cj4_core PRIVATE cj4_warnings)

add_executable(cj4_sim tools/cj4_sim.cpp tools/point_mass.cpp)
target_link_libraries(cj4_sim PRIVATE cj4_core cj4_warnings)

if(CJ4_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

if(XPLANE_SDK_DIR)
  add_subdirectory(plugin)
endif()
