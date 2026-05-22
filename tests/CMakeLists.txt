# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# Reuse the custom board definition from the parent app directory
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ytm32_tests)

# Include FOC source directory so tests can use svpwm.h and angle_cache
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)

target_sources(app PRIVATE
    src/test_foc_math.c
    src/test_pwm_ovf.c
    src/test_as5047p.c
    src/test_6edl7141.c
    src/test_can_loopback.c
    # FOC helpers used by test_foc_math
    ../src/foc/foc_loop.c
    # angle_cache.c is needed by test_as5047p and foc_loop.c
    ../src/foc/angle_cache.c
)
