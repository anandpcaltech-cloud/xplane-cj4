# X-Plane plugin. Needs XPLANE_SDK_DIR, the folder that holds CHeaders and Libraries.
if(NOT EXISTS "${XPLANE_SDK_DIR}/CHeaders/XPLM/XPLMDefs.h")
  message(FATAL_ERROR "XPLANE_SDK_DIR does not contain CHeaders/XPLM: ${XPLANE_SDK_DIR}")
endif()

add_library(cj4_plugin MODULE
  src/plugin.cpp src/navigation.cpp src/sim_link.cpp src/publisher.cpp src/commands.cpp
  src/panel_window.cpp)
target_include_directories(cj4_plugin SYSTEM PRIVATE "${XPLANE_SDK_DIR}/CHeaders/XPLM")
# The 3.0.1 interface level is the oldest that has everything used here, so one binary serves
# X-Plane 11 and 12.
target_compile_definitions(cj4_plugin PRIVATE XPLM200=1 XPLM210=1 XPLM300=1 XPLM301=1)
target_link_libraries(cj4_plugin PRIVATE cj4_core cj4_warnings)
find_package(Threads REQUIRED)
target_link_libraries(cj4_plugin PRIVATE Threads::Threads)

if(WIN32)
  set(CJ4_PLUGIN_NAME win)
  target_compile_definitions(cj4_plugin PRIVATE IBM=1 APL=0 LIN=0 NOMINMAX WIN32_LEAN_AND_MEAN)
  target_link_libraries(cj4_plugin PRIVATE "${XPLANE_SDK_DIR}/Libraries/Win/XPLM_64.lib")
  if(MINGW)
    target_link_options(cj4_plugin PRIVATE -static -s)
  endif()
elseif(APPLE)
  set(CJ4_PLUGIN_NAME mac)
  target_compile_definitions(cj4_plugin PRIVATE IBM=0 APL=1 LIN=0)
  target_link_options(cj4_plugin PRIVATE "-F${XPLANE_SDK_DIR}/Libraries/Mac" -framework XPLM)
else()
  set(CJ4_PLUGIN_NAME lin)
  target_compile_definitions(cj4_plugin PRIVATE IBM=0 APL=0 LIN=1)
  # X-Plane itself provides the XPLM functions when it loads the plugin.
  target_compile_options(cj4_plugin PRIVATE -fvisibility=hidden)
endif()

set(CJ4_PLUGIN_ROOT "${CMAKE_BINARY_DIR}/cj4_systems")
set_target_properties(cj4_plugin PROPERTIES
  PREFIX "" SUFFIX ".xpl" OUTPUT_NAME "${CJ4_PLUGIN_NAME}"
  LIBRARY_OUTPUT_DIRECTORY "${CJ4_PLUGIN_ROOT}/64"
  RUNTIME_OUTPUT_DIRECTORY "${CJ4_PLUGIN_ROOT}/64")
add_custom_command(TARGET cj4_plugin POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory "${CJ4_PLUGIN_ROOT}/data"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_SOURCE_DIR}/data/breakers.csv"
          "${CJ4_PLUGIN_ROOT}/data/breakers.csv")

if(CJ4_BUILD_TESTS AND CJ4_PLUGIN_NAME STREQUAL "lin")
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_subdirectory(test)
endif()
