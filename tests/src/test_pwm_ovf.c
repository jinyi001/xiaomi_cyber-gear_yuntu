/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * PWM OVF ISR tests.
 * Hardware required: eTMR0 enabled (no motor connection needed).
 * The PWM outputs are driven at 50% duty; only ISR timing is verified.
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm/pwm_ytm32_etmr.h>

#define PWM_NODE DT_ALIAS(motor_pwm)

/* 20 kHz carrier → 50 µs period.  Allow ±10 % for clock tolerance. */
#define PERIOD_US_MIN  45U
#define PERIOD_US_MAX  55U
#define SAMPLE_COUNT   100U

static K_SEM_DEFINE(g_ovf_sem, 0, SAMPLE_COUNT + 2U);
static K_SEM_DEFINE(g_update_sem, 0, 1);

static volatile uint32_t g_cb_count;
static uint32_t g_t_start_cycles;
static uint32_t g_t_end_cycles;

/* ── callbacks ────────────────────────────────────────────────────────── */

static void counting_cb(void *user_data)
{
	ARG_UNUSED(user_data);

	uint32_t n = ++g_cb_count;

	if (n == 1U) {
		g_t_start_cycles = k_cycle_get_32();
	} else if (n == SAMPLE_COUNT + 1U) {
		g_t_end_cycles = k_cycle_get_32();
	}

	k_sem_give(&g_ovf_sem);
}

static void update_once_cb(void *user_data)
{
	const struct device *dev = user_data;

	/* Write 50% duty on all three phases */
	pwm_ytm32_update_3phase_isr(dev, 0x4000U, 0x4000U, 0x4000U);
	/* Self-deregister to run only once */
	pwm_ytm32_register_ovf_cb(dev, NULL, NULL);
	k_sem_give(&g_update_sem);
}

/* ── suite setup ──────────────────────────────────────────────────────── */

static void *pwm_ovf_setup(void)
{
	const struct device *dev = DEVICE_DT_GET(PWM_NODE);

	zassume_true(device_is_ready(dev), "motor-pwm not ready");
	return NULL;
}

ZTEST_SUITE(pwm_ovf, NULL, pwm_ovf_setup, NULL, NULL, NULL);

/* ── tests ────────────────────────────────────────────────────────────── */

/* Verify the OVF callback fires within 200 µs of registration. */
ZTEST(pwm_ovf, test_callback_fires)
{
	const struct device *dev = DEVICE_DT_GET(PWM_NODE);

	zassume_true(device_is_ready(dev), "motor-pwm not ready");

	k_sem_reset(&g_ovf_sem);
	g_cb_count = 0;
	pwm_ytm32_register_ovf_cb(dev, counting_cb, NULL);

	int ret = k_sem_take(&g_ovf_sem, K_USEC(200));

	pwm_ytm32_register_ovf_cb(dev, NULL, NULL);
	zassert_equal(ret, 0, "OVF callback did not fire within 200 µs");
}

/* Verify carrier frequency is within ±10 % of 20 kHz. */
ZTEST(pwm_ovf, test_carrier_frequency)
{
	const struct device *dev = DEVICE_DT_GET(PWM_NODE);

	zassume_true(device_is_ready(dev), "motor-pwm not ready");

	k_sem_reset(&g_ovf_sem);
	g_cb_count = 0;

	pwm_ytm32_register_ovf_cb(dev, counting_cb, NULL);

	for (uint32_t i = 0; i <= SAMPLE_COUNT; i++) {
		int ret = k_sem_take(&g_ovf_sem, K_USEC(500));

		zassert_equal(ret, 0, "timeout at callback %u", i);
	}

	pwm_ytm32_register_ovf_cb(dev, NULL, NULL);

	uint32_t elapsed_cycles = g_t_end_cycles - g_t_start_cycles;
	uint32_t elapsed_us = (uint32_t)k_cyc_to_us_near32(elapsed_cycles);
	uint32_t period_us = elapsed_us / SAMPLE_COUNT;

	zassert_true(period_us >= PERIOD_US_MIN && period_us <= PERIOD_US_MAX,
		     "period=%uµs outside [%u, %u]",
		     period_us, PERIOD_US_MIN, PERIOD_US_MAX);
}

/* Verify calling update_3phase_isr from OVF callback doesn't crash. */
ZTEST(pwm_ovf, test_3phase_update_from_isr)
{
	const struct device *dev = DEVICE_DT_GET(PWM_NODE);

	zassume_true(device_is_ready(dev), "motor-pwm not ready");

	k_sem_reset(&g_update_sem);
	pwm_ytm32_register_ovf_cb(dev, update_once_cb, (void *)dev);

	int ret = k_sem_take(&g_update_sem, K_USEC(500));

	zassert_equal(ret, 0, "update_3phase ISR callback timeout");
}
