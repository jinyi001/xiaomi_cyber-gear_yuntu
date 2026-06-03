/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * AS5047P encoder tests.
 *
 * Hardware required:
 *   - SPI3 wiring intact (SCK: PTA12, MOSI: PTA10, MISO: PTA11)
 *   - AS5047P chip soldered (CS: PTA13)
 *   - 3.3 V supply to AS5047P
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>

#include "foc/angle_cache.h"

#define ENC_NODE DT_ALIAS(encoder0)

static const struct device *enc_dev(void)
{
	return DEVICE_DT_GET(ENC_NODE);
}

static void *as5047p_setup(void)
{
	const struct device *dev = enc_dev();

	zassume_true(device_is_ready(dev),
		     "AS5047P not ready — check SPI3 wiring and chip population");
	return NULL;
}

ZTEST_SUITE(as5047p, NULL, as5047p_setup, NULL, NULL, NULL);

/* Angle channel must be readable without error. */
ZTEST(as5047p, test_read_no_error)
{
	const struct device *dev = enc_dev();

	zassume_true(device_is_ready(dev), "AS5047P not ready");

	int ret = sensor_sample_fetch(dev);

	zassert_equal(ret, 0, "sensor_sample_fetch failed: %d", ret);

	struct sensor_value val;

	ret = sensor_channel_get(dev, SENSOR_CHAN_ROTATION, &val);
	zassert_equal(ret, 0, "sensor_channel_get failed: %d", ret);
}

/* Mechanical angle must be in [0°, 360°). */
ZTEST(as5047p, test_angle_in_valid_range)
{
	const struct device *dev = enc_dev();

	zassume_true(device_is_ready(dev), "AS5047P not ready");

	int ret = sensor_sample_fetch(dev);

	zassert_equal(ret, 0, "fetch failed");

	struct sensor_value val;

	ret = sensor_channel_get(dev, SENSOR_CHAN_ROTATION, &val);
	zassert_equal(ret, 0, "channel_get failed after successful fetch: %d", ret);

	/* val1 = integer degrees, val2 = micro-degree fraction */
	zassert_true(val.val1 >= 0 && val.val1 < 360,
		     "angle deg=%d out of range [0, 360)", val.val1);
	zassert_true(val.val2 >= 0 && val.val2 < 1000000,
		     "angle frac=%d out of range [0, 1e6)", val.val2);
}

/*
 * With the encoder stationary, ten consecutive readings should not
 * differ by more than 1° (0.02° resolution, some jitter expected).
 */
ZTEST(as5047p, test_static_angle_stable)
{
	const struct device *dev = enc_dev();

	zassume_true(device_is_ready(dev), "AS5047P not ready");

	struct sensor_value first;

	zassert_equal(sensor_sample_fetch(dev), 0, "initial fetch failed");
	zassert_equal(sensor_channel_get(dev, SENSOR_CHAN_ROTATION, &first), 0,
		      "initial channel_get failed");

	for (int i = 0; i < 10; i++) {
		struct sensor_value cur;

		zassert_equal(sensor_sample_fetch(dev), 0,
			      "fetch %d failed (SPI error?)", i);
		zassert_equal(sensor_channel_get(dev, SENSOR_CHAN_ROTATION, &cur), 0,
			      "channel_get %d failed after successful fetch", i);

		/* Compare integer-degree portion; wrap-around at 359→0 tolerated */
		int diff = cur.val1 - first.val1;

		if (diff > 180) {
			diff -= 360;
		} else if (diff < -180) {
			diff += 360;
		}

		zassert_true(diff >= -1 && diff <= 1,
			     "angle jumped %d° between reads (expected static)", diff);
	}
}

/* Angle cache thread: starts, reads once, value is populated from hardware. */
ZTEST(as5047p, test_angle_cache_updates)
{
	const struct device *dev = enc_dev();

	zassume_true(device_is_ready(dev), "AS5047P not ready");

	/* Verify a direct fetch works before testing the cache thread */
	zassert_equal(sensor_sample_fetch(dev), 0,
		      "sensor_sample_fetch failed — SPI issue, cache test meaningless");

	/* Initialise the ISR/DMA angle cache and verify it is primed from hardware. */
	angle_cache_init(dev, 4U);

	float deg = angle_cache_get_mech_deg();

	zassert_true(deg >= 0.0f && deg < 360.0f,
		     "angle_cache init returned %f (expected [0, 360))", (double)deg);

	angle_cache_trigger_read_isr();
	k_usleep(3000);
	deg = angle_cache_get_mech_deg();

	zassert_true(deg >= 0.0f && deg < 360.0f,
		     "angle_cache async update returned %f (expected [0, 360))", (double)deg);
}
