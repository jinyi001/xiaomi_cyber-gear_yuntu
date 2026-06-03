/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include "angle_cache.h"

#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor/ams_as5047p.h>
#include <zephyr/irq.h>

#include "arm_math.h"  /* arm_sin_cos_f32 */

static const struct device *g_enc;
static uint8_t g_pole_pairs;

/*
 * Pre-computed sin/cos of the electrical angle, updated in the SPI DMA
 * completion ISR (lower priority than the FOC OVF ISR).
 *
 * Write is protected with irq_lock() so the FOC ISR (higher priority) can
 * never observe a partially-updated pair.  The reader (FOC ISR) needs no
 * lock: irq_lock in the writer guarantees either the full old or full new
 * values are visible.
 */
static volatile float g_sin_e;
static volatile float g_cos_e;

/* Compute electrical angle, normalise to [0, 360), then store sin/cos. */
static void compute_and_store(float mech_deg)
{
	float elec_deg = mech_deg * (float)g_pole_pairs;

	/* Repeated subtraction: runs at most (pole_pairs − 1) times, avoids
	 * the 14-cycle FDIV that fmodf or the manual cast-divide would use. */
	while (elec_deg >= 360.0f) {
		elec_deg -= 360.0f;
	}

	float s, c;

	arm_sin_cos_f32(elec_deg, &s, &c);

	/* Brief IRQ-lock: two float stores, ~50 ns at 80 MHz. */
	unsigned int key = irq_lock();
	g_sin_e = s;
	g_cos_e = c;
	irq_unlock(key);
}

/* Fired from the SPI DMA completion ISR each time a new angle arrives. */
static void on_angle_ready(float mech_deg, void *user_data)
{
	ARG_UNUSED(user_data);
	compute_and_store(mech_deg);
}

void angle_cache_init(const struct device *enc, uint8_t pole_pairs)
{
	g_enc = enc;
	g_pole_pairs = pole_pairs;

	as5047p_set_angle_ready_cb(enc, on_angle_ready, NULL);

	/*
	 * Blocking read: primes async_angle_raw in the driver so the first
	 * angle_cache_get_mech_deg() / angle_cache_get_sincos() return valid
	 * data before any async reads have completed.
	 */
	sensor_sample_fetch(enc);
	compute_and_store(as5047p_mech_deg_isr(enc));
}

void angle_cache_trigger_read_isr(void)
{
	if (g_enc != NULL) {
		/*
		 * Ignore -EBUSY: if the previous read is still in-flight (should
		 * not happen at 20 kHz with a ~5 µs SPI sequence) the stale value
		 * is used for one more cycle, which is acceptable.
		 */
		(void)as5047p_read_angle_async(g_enc);
	}
}

float angle_cache_get_mech_deg(void)
{
	if (g_enc == NULL) {
		return 0.0f;
	}

	return as5047p_mech_deg_isr(g_enc);
}

void angle_cache_get_sincos(float *sin_e, float *cos_e)
{
	*sin_e = g_sin_e;
	*cos_e = g_cos_e;
}
