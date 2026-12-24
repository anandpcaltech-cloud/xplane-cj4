find_package(GTest REQUIRED)
include(GoogleTest)

file(GLOB CJ4_TEST_SOURCES CONFIGURE_DEPENDS test_*.cpp)
add_executable(cj4_tests ${CJ4_TEST_SOURCES} ../tools/point_mass.cpp)
target_include_directories(cj4_tests PRIVATE ../tools)
target_compile_definitions(cj4_tests PRIVATE CJ4_DATA_DIR="${CMAKE_SOURCE_DIR}/data")
target_link_libraries(cj4_tests PRIVATE cj4_core cj4_warnings GTest::gtest GTest::gtest_main)
gtest_discover_tests(cj4_tests)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME breaker_data COMMAND Python3::Interpreter ${CMAKE_SOURCE_DIR}/tools/check_breakers.py)
  add_test(NAME registry_is_current
           COMMAND Python3::Interpreter ${CMAKE_SOURCE_DIR}/tools/gen_registry.py --check)
endif()
