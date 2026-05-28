/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include "angle_cache.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/atomic.h>

#define STACK_SIZE 1024
#define PRIORITY   5
/* Read interval: 500 µs → up to 2 kHz angle update rate.
 * FOC ISR at 20 kHz will see angle data that is at most ~500 µs stale,
 * which is acceptable for open-loop operation. */
#define READ_INTERVAL_US 500

static atomic_t g_mech_deg_bits = ATOMIC_INIT(0);
static atomic_t g_started = ATOMIC_INIT(0);
static const struct device *g_enc;

static void angle_reader_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	struct sensor_value val;

	while (true) {
		if (sensor_sample_fetch(g_enc) == 0 &&
		    sensor_channel_get(g_enc, SENSOR_CHAN_ROTATION, &val) == 0) {
			/* AS5047P returns integer degrees in val1,
			 * micro-degree fraction in val2 */
			float deg = (float)val.val1 +
				    (float)val.val2 / 1000000.0f;

			/* Store float bits atomically (word write is atomic on M33) */
			uint32_t bits;
			__builtin_memcpy(&bits, &deg, sizeof(bits));
			atomic_set(&g_mech_deg_bits, (atomic_val_t)bits);
		}

		k_usleep(READ_INTERVAL_US);
	}
}

K_THREAD_STACK_DEFINE(angle_reader_stack, STACK_SIZE);
static struct k_thread angle_reader_tid;

void angle_cache_start(const struct device *enc)
{
	if (atomic_cas(&g_started, 0, 1) == false) {
		return;
	}

	g_enc = enc;
	k_thread_create(&angle_reader_tid, angle_reader_stack,
			K_THREAD_STACK_SIZEOF(angle_reader_stack),
			angle_reader_thread, NULL, NULL, NULL,
			PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&angle_reader_tid, "angle_reader");
}

float angle_cache_get_mech_deg(void)
{
	atomic_val_t bits = atomic_get(&g_mech_deg_bits);
	float deg;

	__builtin_memcpy(&deg, &bits, sizeof(deg));
	return deg;
}
