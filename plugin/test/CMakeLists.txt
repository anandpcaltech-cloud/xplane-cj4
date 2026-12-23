# Loads the real plugin binary into a stand-in for X-Plane.
add_executable(cj4_plugin_test plugin_test.cpp fake_xplm.cpp)
target_include_directories(cj4_plugin_test SYSTEM PRIVATE "${XPLANE_SDK_DIR}/CHeaders/XPLM")
target_compile_definitions(cj4_plugin_test PRIVATE XPLM200=1 XPLM210=1 XPLM300=1 XPLM301=1 IBM=0
                           APL=0 LIN=1 CJ4_PLUGIN_PATH="$<TARGET_FILE:cj4_plugin>")
set_target_properties(cj4_plugin_test PROPERTIES ENABLE_EXPORTS ON)
target_link_libraries(cj4_plugin_test PRIVATE cj4_warnings GTest::gtest GTest::gtest_main
                      ${CMAKE_DL_LIBS})
add_dependencies(cj4_plugin_test cj4_plugin)
gtest_discover_tests(cj4_plugin_test)
