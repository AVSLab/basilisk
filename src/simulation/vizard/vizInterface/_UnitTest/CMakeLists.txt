# Copyright (c) 2026, Autonomous Vehicle Systems Lab, University of Colorado at Boulder
# Distributed under the ISC license; see LICENSE.

find_package(cppzmq CONFIG REQUIRED QUIET)
find_package(Threads REQUIRED)

add_executable(test_vizInterfaceCadence test_vizInterfaceCadence.cpp ../vizInterface.cpp)
target_link_libraries(test_vizInterfaceCadence PRIVATE
                      GTest::gtest_main architectureLib vizMessage cppzmq::cppzmq Threads::Threads)

# ARM integer division by zero need not trap. Instrument only this test's copy
# of the module, using traps to avoid adding a sanitizer runtime dependency.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang" AND NOT MSVC)
  target_compile_options(test_vizInterfaceCadence PRIVATE
                         -fsanitize=integer-divide-by-zero -fsanitize-undefined-trap-on-error)
endif()

if(WIN32)
  add_custom_command(
    TARGET test_vizInterfaceCadence
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_RUNTIME_DLLS:test_vizInterfaceCadence>
            $<TARGET_FILE_DIR:test_vizInterfaceCadence>
    COMMAND_EXPAND_LISTS)
endif()

if(CMAKE_HOST_SYSTEM_PROCESSOR STREQUAL "arm64" AND CMAKE_GENERATOR STREQUAL "Xcode")
  set(CMAKE_GTEST_DISCOVER_TESTS_DISCOVERY_MODE PRE_TEST)
endif()
# The module's blocking receives have no timeout. CTest isolates each case and
# bounds the entire process, including startup and teardown, if the protocol breaks.
gtest_discover_tests(test_vizInterfaceCadence PROPERTIES TIMEOUT 15) # [s]
