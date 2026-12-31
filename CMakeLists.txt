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
find_package(Threads REQUIRED)
target_link_libraries(hal PUBLIC gpiod Threads::Threads m)

# Application
add_executable(steadydrive
    app/src/main.c
    app/src/control.c
    app/src/pid.c
    app/src/feedforward.c
    app/src/state.c
    app/src/net.c
)
target_include_directories(steadydrive PRIVATE app/include)
target_link_libraries(steadydrive PRIVATE hal)

# Deployment folder (as in Assignment 3; never a hard-coded user name)
set(MYAPPS_DIR "$ENV{HOME}/ensc351/public/myApps")

# Copy steadydrive to the NFS share so the board can run it
add_custom_command(TARGET steadydrive POST_BUILD
  COMMAND "${CMAKE_COMMAND}" -E copy "$<TARGET_FILE:steadydrive>" "${MYAPPS_DIR}/steadydrive"
  COMMENT "Copying steadydrive to ${MYAPPS_DIR}")

# Copy the NodeJS server on every build (node_modules excluded, see deploy.cmake)
add_custom_target(deploy_web ALL
  COMMAND "${CMAKE_COMMAND}"
          "-DSRC_DIR=${CMAKE_SOURCE_DIR}"
          "-DMYAPPS_DIR=${MYAPPS_DIR}"
          -P "${CMAKE_SOURCE_DIR}/deploy.cmake"
  COMMENT "Copying NodeJS server to ${MYAPPS_DIR}/steadydrive-server-copy")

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

# Motor demo (hardware test, run on the board)
add_executable(motor_demo test/motor_demo.c)
target_link_libraries(motor_demo PRIVATE hal)

# Copy it to the NFS share so the board can run it
add_custom_command(TARGET motor_demo POST_BUILD
  COMMAND "${CMAKE_COMMAND}" -E copy
     "$<TARGET_FILE:motor_demo>"
     "$ENV{HOME}/ensc351/public/myApps/motor_demo"
  COMMENT "Copying motor_demo to public NFS directory")

# Encoder phase check (hardware test, run on the board)
add_executable(encoder_phase test/encoder_phase.c)
target_link_libraries(encoder_phase PRIVATE hal)

# Closed-loop PID test with simulated load (hardware test, run on the board)
add_executable(pid_demo test/pid_demo.c app/src/pid.c)
target_include_directories(pid_demo PRIVATE app/include)
target_link_libraries(pid_demo PRIVATE hal)

# INA260 probe (hardware test, run on the board)
add_executable(ina260_probe test/ina260_probe.c)
target_link_libraries(ina260_probe PRIVATE hal)

# INA260 HAL demo (hardware test, run on the board)
add_executable(ina260_demo test/ina260_demo.c)
target_link_libraries(ina260_demo PRIVATE hal)

# HX711 load-cell demo through the HAL (hardware test, run on the board)
add_executable(hx711_demo test/hx711_demo.c)
target_link_libraries(hx711_demo PRIVATE hal)
