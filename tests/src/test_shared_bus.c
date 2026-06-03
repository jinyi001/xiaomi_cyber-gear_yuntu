/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shared-SPI-bus tests: 6EDL7141 gate driver + AS5047P encoder on SPI3.
 *
 * Both devices hang off the same SPI3 controller but request different bus
 * parameters; the only differences are word size and clock rate (both are
 * SPI mode 1):
 *   - 6EDL7141 : 8-bit words,  1 MHz,  CS = PTE1  (reg 0)
 *   - AS5047P  : 16-bit words, 10 MHz, CS = PTA13 (reg 1)
 *
 * Sharing the bus therefore relies on the SPI driver reconfiguring the
 * controller (bitcount + baud) on every device switch, and on the
 * spi_context bus mutex serialising concurrent callers.
 *
 * Hardware required:
 *   - SPI3 wiring intact (SCK PTA12, MOSI PTA10, MISO PTA11)
 *   - 6EDL7141 soldered (CS PTE1); DEVICE_ID is readable without PVCC, but
 *     without PVCC the chip may assert CP_FLT and fail init, which makes
 *     device_is_ready() false and skips this whole suite (same precondition
 *     as the gate_driver suite).
 *   - AS5047P soldered (CS PTA13) with 3.3 V supply
 */

#include <errno.h>
#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/gate_driver/6edl7141.h>
#include <zephyr/drivers/gate_driver/6edl7141_regs.h>

#define GD_NODE  DT_ALIAS(gate_driver0)
#define ENC_NODE DT_ALIAS(encoder0)

/*
 * Static guarantee: the whole point of this suite is that both devices share
 * one SPI controller.  If a future DTS edit moves either onto a different bus,
 * fail the build rather than silently testing nothing.
 */
BUILD_ASSERT(DT_SAME_NODE(DT_BUS(GD_NODE), DT_BUS(ENC_NODE)),
	     "shared_bus suite requires gate_driver0 and encoder0 on the same SPI bus");

#define INTERLEAVE_ITERS 20
#define CONCURRENT_ITERS 100

#define ENC_THREAD_STACK 2048
#define ENC_THREAD_PRIO  5

static const struct device *gd_dev(void)  { return DEVICE_DT_GET(GD_NODE); }
static const struct device *enc_dev(void) { return DEVICE_DT_GET(ENC_NODE); }

/* Read the gate-driver DEVICE_ID register (8-bit / 1 MHz transfer). */
static int read_gd_id(uint16_t *id)
{
	return edl7141_read_reg(gd_dev(), EDL7141_REG_DEVICE_ID, id);
}

static bool gd_id_valid(uint16_t id)
{
	return (id != 0x0000U) && (id != 0xFFFFU);
}

/* Fetch one encoder angle in integer degrees (16-bit / 10 MHz transfers). */
static int read_enc_angle_deg(int *deg)
{
	struct sensor_value val;
	int ret = sensor_sample_fetch(enc_dev());

	if (ret < 0) {
		return ret;
	}
	ret = sensor_channel_get(enc_dev(), SENSOR_CHAN_ROTATION, &val);
	if (ret < 0) {
		return ret;
	}
	*deg = val.val1;
	return 0;
}

static void *shared_bus_setup(void)
{
	zassume_true(device_is_ready(gd_dev()),
		     "6EDL7141 not ready — check SPI3 wiring / population / PVCC");
	zassume_true(device_is_ready(enc_dev()),
		     "AS5047P not ready — check SPI3 wiring / population");
	return NULL;
}

ZTEST_SUITE(shared_bus, NULL, shared_bus_setup, NULL, NULL, NULL);

/* Both devices enumerate on the same controller and report ready. */
ZTEST(shared_bus, test_both_devices_ready)
{
	zassert_true(device_is_ready(gd_dev()),  "gate driver not ready");
	zassert_true(device_is_ready(enc_dev()), "encoder not ready");
}

/*
 * Core test: GD -> ENC -> GD every iteration.  Each switch forces the SPI
 * controller to reconfigure (8-bit/1 MHz <-> 16-bit/10 MHz).  If the driver
 * failed to restore the gate-driver settings after the encoder's 16-bit
 * transfer, the trailing DEVICE_ID read would be corrupt.
 */
ZTEST(shared_bus, test_interleaved_access)
{
	uint16_t id_first = 0;

	zassert_equal(read_gd_id(&id_first), 0, "initial gate-driver read failed");
	zassert_true(gd_id_valid(id_first),
		     "DEVICE_ID=0x%04x invalid before interleaving", id_first);

	for (int i = 0; i < INTERLEAVE_ITERS; i++) {
		uint16_t id = 0;
		int deg = -1;
		int ret;

		ret = read_enc_angle_deg(&deg);          /* 16-bit / 10 MHz */
		zassert_equal(ret, 0, "iter %d: encoder read failed: %d", i, ret);
		zassert_true(deg >= 0 && deg < 360,
			     "iter %d: angle %d out of range", i, deg);

		ret = read_gd_id(&id);                    /* back to 8-bit / 1 MHz */
		zassert_equal(ret, 0, "iter %d: gate-driver read failed: %d", i, ret);
		zassert_equal(id, id_first,
			      "iter %d: DEVICE_ID=0x%04x != 0x%04x — bus not "
			      "reconfigured after 16-bit encoder transfer",
			      i, id, id_first);
	}
}

/* ---- concurrency: two threads, one bus ---- */

K_THREAD_STACK_DEFINE(enc_thread_stack, ENC_THREAD_STACK);
static struct k_thread enc_thread;

static volatile int      enc_err;        /* first errno seen by encoder thread */
static volatile int      enc_bad_angle;  /* count of out-of-range angles */
static volatile int      enc_fail_iter;  /* iteration that first failed */
static volatile int      enc_last_angle;
static volatile uint32_t enc_count;      /* successful encoder reads */

static void enc_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	for (int i = 0; i < CONCURRENT_ITERS; i++) {
		int deg = -1;
		int ret = read_enc_angle_deg(&deg);

		if (ret < 0) {
			enc_err = ret;
			enc_fail_iter = i;
			return;
		}
		enc_last_angle = deg;
		if (deg < 0 || deg >= 360) {
			enc_bad_angle++;
			enc_fail_iter = i;
			return;
		}
		enc_count++;
	}
}

/*
 * Hammer both devices from two threads at once.  The spi_context bus mutex
 * must serialise each (configure + CS + transfer) sequence; without it the
 * 8-bit and 16-bit transactions would interleave and corrupt each other.
 */
ZTEST(shared_bus, test_concurrent_access)
{
	uint16_t id_ref = 0;
	uint16_t gd_last_id = 0;
	int gd_err = 0;
	int gd_fail_iter = -1;

	enc_err = 0;
	enc_bad_angle = 0;
	enc_fail_iter = -1;
	enc_last_angle = -1;
	enc_count = 0;

	int ret = read_gd_id(&id_ref);   /* reference value for the gate driver */

	zassert_equal(ret, 0,
		      "initial gate-driver reference read failed before contention: %d", ret);
	zassert_true(gd_id_valid(id_ref),
		     "initial DEVICE_ID=0x%04x invalid before contention", id_ref);

	k_thread_create(&enc_thread, enc_thread_stack, ENC_THREAD_STACK,
			enc_thread_fn, NULL, NULL, NULL,
			ENC_THREAD_PRIO, 0, K_NO_WAIT);

	for (int i = 0; i < CONCURRENT_ITERS; i++) {
		uint16_t id = 0;
		int ret = read_gd_id(&id);

		if (ret < 0) {
			gd_err = ret;
			gd_fail_iter = i;
			break;
		}
		gd_last_id = id;
		/* DEVICE_ID must stay valid and constant under contention */
		if (!gd_id_valid(id) || id != id_ref) {
			gd_err = -EIO;
			gd_fail_iter = i;
			break;
		}
	}

	zassert_equal(k_thread_join(&enc_thread, K_SECONDS(5)), 0,
		      "encoder thread did not finish");
	zassert_equal(gd_err, 0,
		      "gate-driver read corrupted under contention: err=%d iter=%d "
		      "last_id=0x%04x ref=0x%04x — isolate SPI mutex/reconfigure/CS path",
		      gd_err, gd_fail_iter, gd_last_id, id_ref);
	zassert_equal(enc_err, 0,
		      "encoder read failed under contention: err=%d iter=%d last_angle=%d — "
		      "isolate SPI mutex/reconfigure/AS5047P transaction path",
		      enc_err, enc_fail_iter, enc_last_angle);
	zassert_equal(enc_bad_angle, 0,
		      "%d encoder angles out of range under contention: iter=%d last_angle=%d",
		      enc_bad_angle, enc_fail_iter, enc_last_angle);
	zassert_true(enc_count > 0, "encoder thread made no progress");
}
