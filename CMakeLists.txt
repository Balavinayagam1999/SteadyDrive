cmake_minimum_required(VERSION 3.16)
project(SteadyDrive C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Hardware abstraction layer
add_library(hal STATIC
    hal/src/encoder.c
    hal/src/motor.c
    hal/src/hx711.c
    hal/src/ina260.c
)
target_include_directories(hal PUBLIC hal/include)

# Application
add_executable(steadydrive
    app/src/main.c
    app/src/pid.c
    app/src/feedforward.c
    app/src/state.c
    app/src/net.c
)
target_include_directories(steadydrive PRIVATE app/include)
target_link_libraries(steadydrive PRIVATE hal)

# Tests
enable_testing()
add_executable(test_encoder test/test_encoder.c)
target_link_libraries(test_encoder PRIVATE hal)
add_test(NAME test_encoder COMMAND test_encoder)

add_executable(test_pid test/test_pid.c app/src/pid.c)
target_include_directories(test_pid PRIVATE app/include)
if(NOT MSVC)
    target_link_libraries(test_pid PRIVATE m)
endif()
add_test(NAME test_pid COMMAND test_pid)

add_executable(test_feedforward test/test_feedforward.c app/src/feedforward.c app/src/pid.c)
target_include_directories(test_feedforward PRIVATE app/include)
if(NOT MSVC)
    target_link_libraries(test_feedforward PRIVATE m)
endif()
add_test(NAME test_feedforward COMMAND test_feedforward)
