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
static volatile uint32_t g_t_start_cycles;
static volatile uint32_t g_t_end_cycles;
static volatile uint32_t g_prev_cycles;
static uint32_t g_min_period_us;
static uint32_t g_max_period_us;
static volatile uint32_t g_period_cycles[SAMPLE_COUNT];
static volatile bool g_fire_once_done;
static volatile bool g_update_once_done;

/* ── callbacks ────────────────────────────────────────────────────────── */

static void fire_once_cb(void *user_data)
{
	ARG_UNUSED(user_data);

	if (g_fire_once_done) {
		return;
	}
	g_fire_once_done = true;
	g_cb_count++;
	k_sem_give(&g_ovf_sem);
}

static void counting_cb(void *user_data)
{
	ARG_UNUSED(user_data);

	uint32_t n = g_cb_count;

	if (n >= SAMPLE_COUNT + 1U) {
		return;
	}

	uint32_t now = k_cycle_get_32();

	n++;
	if (n == 1U) {
		g_t_start_cycles = now;
		g_prev_cycles = now;
	} else {
		g_period_cycles[n - 2U] = now - g_prev_cycles;
		g_prev_cycles = now;
		if (n == SAMPLE_COUNT + 1U) {
			g_t_end_cycles = now;
		}
	}
	g_cb_count = n;
}

static void update_once_cb(void *user_data)
{
	const struct device *dev = user_data;

	if (g_update_once_done) {
		return;
	}
	g_update_once_done = true;

	/* Write 50% duty on all three phases */
	pwm_ytm32_update_3phase_isr(dev, 0x4000U, 0x4000U, 0x4000U);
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
	g_fire_once_done = false;
	pwm_ytm32_register_ovf_cb(dev, fire_once_cb, NULL);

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
	g_min_period_us = UINT32_MAX;
	g_max_period_us = 0U;

	pwm_ytm32_register_ovf_cb(dev, counting_cb, NULL);

	for (uint32_t i = 0; i < 1000000U && g_cb_count <= SAMPLE_COUNT; i++) {
		__asm__ volatile("nop");
	}

	pwm_ytm32_register_ovf_cb(dev, NULL, NULL);

	zassert_true(g_cb_count > SAMPLE_COUNT,
		     "timeout waiting for %u callbacks, got %u",
		     SAMPLE_COUNT + 1U, g_cb_count);

	uint32_t elapsed_cycles = g_t_end_cycles - g_t_start_cycles;
	uint32_t elapsed_us = (uint32_t)k_cyc_to_us_near32(elapsed_cycles);
	uint32_t period_us = elapsed_us / SAMPLE_COUNT;

	g_min_period_us = UINT32_MAX;
	g_max_period_us = 0U;
	for (uint32_t i = 0; i < SAMPLE_COUNT; i++) {
		uint32_t sample_us = (uint32_t)k_cyc_to_us_near32(g_period_cycles[i]);

		if (sample_us < g_min_period_us) {
			g_min_period_us = sample_us;
		}
		if (sample_us > g_max_period_us) {
			g_max_period_us = sample_us;
		}
	}

	zassert_true(period_us >= PERIOD_US_MIN && period_us <= PERIOD_US_MAX,
		     "average period=%uµs outside [%u, %u] (min=%u max=%u) — "
		     "isolate eTMR clock/prescaler/period programming",
		     period_us, PERIOD_US_MIN, PERIOD_US_MAX,
		     g_min_period_us, g_max_period_us);
	zassert_true(g_min_period_us >= PERIOD_US_MIN && g_max_period_us <= PERIOD_US_MAX,
		     "period jitter outside bounds: min=%uµs max=%uµs expected [%u,%u] — "
		     "isolate OVF IRQ latency/flag-clear/retrigger path",
		     g_min_period_us, g_max_period_us, PERIOD_US_MIN, PERIOD_US_MAX);
}

/* Verify calling update_3phase_isr from OVF callback doesn't crash. */
ZTEST(pwm_ovf, test_z_3phase_update_from_isr)
{
	const struct device *dev = DEVICE_DT_GET(PWM_NODE);

	zassume_true(device_is_ready(dev), "motor-pwm not ready");

	k_sem_reset(&g_update_sem);
	g_update_once_done = false;
	pwm_ytm32_register_ovf_cb(dev, update_once_cb, (void *)dev);

	int ret = k_sem_take(&g_update_sem, K_USEC(500));

	pwm_ytm32_register_ovf_cb(dev, NULL, NULL);
	zassert_equal(ret, 0, "update_3phase ISR callback timeout");
}
