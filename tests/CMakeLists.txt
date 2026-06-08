# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)

# Reuse the custom board definition from the parent app directory
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ytm32_tests)

# Include FOC source directory so tests can use svpwm.h and angle_cache
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)

if(DEFINED ZTEST_SUITE_FILTER)
    set(YTM32_TEST_EXPECTED_SUITE "${ZTEST_SUITE_FILTER}")

    # Only link the source file that registers the requested suite.
    # Ztest will only see that suite's tests, so only it runs.
    if("${ZTEST_SUITE_FILTER}" STREQUAL "as5047p")
        set(TEST_SOURCES src/test_as5047p.c ../src/foc/angle_cache.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "gate_driver")
        set(TEST_SOURCES src/test_6edl7141.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "shared_bus")
        set(TEST_SOURCES src/test_shared_bus.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "foc_math")
        set(TEST_SOURCES src/test_foc_math.c ../src/foc/foc_loop.c ../src/foc/angle_cache.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "pwm_ovf")
        set(TEST_SOURCES src/test_pwm_ovf.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "can_loopback")
        set(TEST_SOURCES src/test_can_loopback.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "flash_rw")
        # Requires Phase 2 flash driver (CONFIG_FLASH=y + flash-controller node).
        set(TEST_SOURCES src/test_flash_rw.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "adc_sample")
        # ADC Phase 1 (adc_read) + Phase 2 (adc_ytm32_dma_start) sampling tests.
        set(TEST_SOURCES src/test_adc_sample.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "trigger_chain")
        # Staged eTMR -> TMU -> ADC -> DMA hardware-trigger chain tests.
        # foc_loop.c + angle_cache.c are linked for stage8 (in-chain FOC timing
        # via foc_math_step); neither has boot-time side effects, so they are
        # inert unless the test calls foc_init().
        set(TEST_SOURCES src/test_trigger_chain.c ../src/foc/foc_loop.c ../src/foc/angle_cache.c)
        if(DEFINED TRIGGER_CHAIN_ADC_SMP_TICKS)
            add_compile_definitions(TRIGGER_CHAIN_ADC_SMP_TICKS=${TRIGGER_CHAIN_ADC_SMP_TICKS})
        endif()
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "clock_tree")
        # Clock-tree self-check: oscillators, PLL lock, source, frequencies,
        # limits, and flash wait-states vs DTS intent + YTM32B1MD1 ceilings.
        set(TEST_SOURCES src/test_clock_tree.c)
    elseif("${ZTEST_SUITE_FILTER}" STREQUAL "foc_openloop" OR
           "${ZTEST_SUITE_FILTER}" STREQUAL "foc_openloop_hw")
        # Open-loop rotation pipeline: pure math + hardware smoke (both in one file).
        # foc_openloop_hw uses foc_init/start/stop with the real PWM + encoder.
        # The motor rotation test inside foc_openloop_hw skips if gate driver absent.
        set(TEST_SOURCES src/test_foc_openloop.c ../src/foc/foc_loop.c ../src/foc/angle_cache.c)
    else()
        message(FATAL_ERROR "Unknown ZTEST_SUITE_FILTER: ${ZTEST_SUITE_FILTER}. "
            "Valid values: as5047p gate_driver shared_bus foc_math pwm_ovf can_loopback "
            "flash_rw adc_sample trigger_chain clock_tree foc_openloop foc_openloop_hw")
    endif()
else()
    set(YTM32_TEST_EXPECTED_SUITE "all")
    set(TEST_SOURCES
        src/test_foc_math.c
        src/test_foc_openloop.c
        src/test_pwm_ovf.c
        src/test_as5047p.c
        src/test_6edl7141.c
        src/test_shared_bus.c
        src/test_can_loopback.c
        src/test_clock_tree.c
        ../src/foc/foc_loop.c
        ../src/foc/angle_cache.c
        # src/test_flash_rw.c  # excluded from "all" until Phase 2 flash driver lands;
        #                      # run in isolation via ZTEST_SUITE_FILTER=flash_rw
    )
endif()

if(NOT DEFINED YTM32_TEST_BUILD_NAME)
    set(YTM32_TEST_BUILD_NAME "${PROJECT_NAME}")
endif()

string(TIMESTAMP YTM32_TEST_BUILD_UTC "%Y-%m-%dT%H:%M:%SZ" UTC)

execute_process(
    COMMAND git -C ${CMAKE_CURRENT_SOURCE_DIR} rev-parse --short=12 HEAD
    OUTPUT_VARIABLE YTM32_TEST_GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT YTM32_TEST_GIT_SHA)
    set(YTM32_TEST_GIT_SHA "unknown")
endif()
execute_process(
    COMMAND git -C ${CMAKE_CURRENT_SOURCE_DIR} status --porcelain
    OUTPUT_VARIABLE YTM32_TEST_GIT_STATUS
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(YTM32_TEST_GIT_STATUS)
    string(APPEND YTM32_TEST_GIT_SHA "-dirty")
endif()

set(YTM32_TEST_BUILD_ID_INPUT
    "suite=${YTM32_TEST_EXPECTED_SUITE};board=${BOARD};build=${YTM32_TEST_BUILD_NAME};utc=${YTM32_TEST_BUILD_UTC};git=${YTM32_TEST_GIT_SHA}"
)
string(SHA256 YTM32_TEST_BUILD_ID_FULL "${YTM32_TEST_BUILD_ID_INPUT}")
string(SUBSTRING "${YTM32_TEST_BUILD_ID_FULL}" 0 16 YTM32_TEST_BUILD_ID)

file(WRITE "${CMAKE_BINARY_DIR}/ytm32_test_identity.json"
    "{\n"
    "  \"suite\": \"${YTM32_TEST_EXPECTED_SUITE}\",\n"
    "  \"board\": \"${BOARD}\",\n"
    "  \"build_name\": \"${YTM32_TEST_BUILD_NAME}\",\n"
    "  \"build_utc\": \"${YTM32_TEST_BUILD_UTC}\",\n"
    "  \"git_sha\": \"${YTM32_TEST_GIT_SHA}\",\n"
    "  \"build_id\": \"${YTM32_TEST_BUILD_ID}\"\n"
    "}\n"
)

target_compile_definitions(app PRIVATE
    YTM32_TEST_EXPECTED_SUITE="${YTM32_TEST_EXPECTED_SUITE}"
    YTM32_TEST_BOARD="${BOARD}"
    YTM32_TEST_BUILD_NAME="${YTM32_TEST_BUILD_NAME}"
    YTM32_TEST_BUILD_UTC="${YTM32_TEST_BUILD_UTC}"
    YTM32_TEST_GIT_SHA="${YTM32_TEST_GIT_SHA}"
    YTM32_TEST_BUILD_ID="${YTM32_TEST_BUILD_ID}"
)

target_sources(app PRIVATE ${TEST_SOURCES} src/fault_reboot.c src/test_identity.c)
