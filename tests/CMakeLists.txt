# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# Reuse the custom board definition from the parent app directory
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ytm32_tests)

# Include FOC source directory so tests can use svpwm.h and angle_cache
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)

if(DEFINED ZTEST_SUITE_FILTER)
    # Only link the source file that registers the requested suite.
    # Ztest will only see that suite's tests, so only it runs.
    if("${ZTEST_SUITE_FILTER}" STREQUAL "as5047p")
        set(TEST_SOURCES src/test_as5047p.c ../src/foc/angle_cache.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "gate_driver")
        set(TEST_SOURCES src/test_6edl7141.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "foc_math")
        set(TEST_SOURCES src/test_foc_math.c ../src/foc/foc_loop.c ../src/foc/angle_cache.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "pwm_ovf")
        set(TEST_SOURCES src/test_pwm_ovf.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "can_loopback")
        set(TEST_SOURCES src/test_can_loopback.c)
    else()
        message(FATAL_ERROR "Unknown ZTEST_SUITE_FILTER: ${ZTEST_SUITE_FILTER}. "
            "Valid values: as5047p gate_driver foc_math pwm_ovf can_loopback")
    endif()
else()
    set(TEST_SOURCES
        src/test_foc_math.c
        src/test_pwm_ovf.c
        src/test_as5047p.c
        src/test_6edl7141.c
        src/test_can_loopback.c
        ../src/foc/foc_loop.c
        ../src/foc/angle_cache.c
    )
endif()

target_sources(app PRIVATE ${TEST_SOURCES} src/fault_reboot.c)
