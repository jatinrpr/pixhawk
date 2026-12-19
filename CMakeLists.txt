cmake_minimum_required(VERSION 3.16)
project(pixhawk_flying_ev LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_TESTING "Build standalone unit tests" ON)

set(BLDC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/px4_modules/bldc_motor_control")

add_library(bldc_core STATIC
    ${BLDC_DIR}/src/pid_controller.cpp
    ${BLDC_DIR}/src/throttle_ramp.cpp
    ${BLDC_DIR}/src/safety_monitor.cpp
    ${BLDC_DIR}/src/bldc_controller.cpp
)

target_include_directories(bldc_core
    PUBLIC
        ${BLDC_DIR}/include
)

if(MSVC)
    target_compile_options(bldc_core PRIVATE /W4 /WX)
else()
    target_compile_options(bldc_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

add_executable(bldc_bench_demo
    ${BLDC_DIR}/sim/demo_bench_test.cpp
)
target_link_libraries(bldc_bench_demo PRIVATE bldc_core)
target_include_directories(bldc_bench_demo PRIVATE ${BLDC_DIR}/sim)

if(BUILD_TESTING)
    enable_testing()
    add_executable(test_bldc_control
        ${BLDC_DIR}/tests/test_bldc_control.cpp
    )
    target_link_libraries(test_bldc_control PRIVATE bldc_core)
    target_include_directories(test_bldc_control PRIVATE ${BLDC_DIR}/sim)
    add_test(NAME bldc_control_tests COMMAND test_bldc_control)
endif()
