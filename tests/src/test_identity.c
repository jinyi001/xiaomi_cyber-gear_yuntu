/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/sys/printk.h>
#include <zephyr/ztest.h>
#include <zephyr/ztest_test.h>

#ifndef YTM32_TEST_EXPECTED_SUITE
#define YTM32_TEST_EXPECTED_SUITE "unknown"
#endif

#ifndef YTM32_TEST_BOARD
#define YTM32_TEST_BOARD "unknown"
#endif

#ifndef YTM32_TEST_BUILD_NAME
#define YTM32_TEST_BUILD_NAME "unknown"
#endif

#ifndef YTM32_TEST_BUILD_UTC
#define YTM32_TEST_BUILD_UTC "unknown"
#endif

#ifndef YTM32_TEST_GIT_SHA
#define YTM32_TEST_GIT_SHA "unknown"
#endif

#ifndef YTM32_TEST_BUILD_ID
#define YTM32_TEST_BUILD_ID "unknown"
#endif

#if defined(CONFIG_ZTEST_REPEAT)
#define YTM32_TEST_SUITE_ITER CONFIG_ZTEST_SUITE_REPEAT_COUNT
#define YTM32_TEST_CASE_ITER  CONFIG_ZTEST_TEST_REPEAT_COUNT
#elif defined(CONFIG_ZTEST_SHUFFLE)
#define YTM32_TEST_SUITE_ITER CONFIG_ZTEST_SHUFFLE_SUITE_REPEAT_COUNT
#define YTM32_TEST_CASE_ITER  CONFIG_ZTEST_SHUFFLE_TEST_REPEAT_COUNT
#else
#define YTM32_TEST_SUITE_ITER 1
#define YTM32_TEST_CASE_ITER  1
#endif

void test_main(void)
{
	printk("YTM32_TEST_IDENTITY suite=%s board=%s build=%s build_utc=%s git=%s id=%s\n",
	       YTM32_TEST_EXPECTED_SUITE,
	       YTM32_TEST_BOARD,
	       YTM32_TEST_BUILD_NAME,
	       YTM32_TEST_BUILD_UTC,
	       YTM32_TEST_GIT_SHA,
	       YTM32_TEST_BUILD_ID);

#if defined(CONFIG_ZTEST_SHUFFLE)
	ztest_run_all(NULL, true, YTM32_TEST_SUITE_ITER, YTM32_TEST_CASE_ITER);
#else
	ztest_run_all(NULL, false, YTM32_TEST_SUITE_ITER, YTM32_TEST_CASE_ITER);
#endif
	ztest_verify_all_test_suites_ran();
}
