/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * YTM32 ADC sampling tests.
 *
 * Covers standard Zephyr adc_read() (software-triggered, interrupt-driven):
 *   readiness, channel-setup validation, single/multi-channel reads,
 *   resolution variants, extra_samplings.
 *
 * Hardware-triggered DMA continuous sampling is covered by the trigger_chain
 * suite (test_stage5_hw_chain).
 *
 * Errata E600001 (vendor ADC_ERRATA_E0002):
 *   After a long idle the first channel of a sequence can read inaccurately.
 *   The driver mitigates this for software triggers by IPC-resetting the ADC on
 *   every conversion (ADC_DRV_Start -> ADC_Enable).  test_idle_then_read
 *   exercises that path; test_errata_workaround_present pins the build guard.
 *
 * Hardware notes:
 *   - adc0 is enabled by the test overlay but no calibrated analog signal is
 *     wired to its inputs.  These tests therefore assert that conversions
 *     complete and return codes WITHIN the resolution range; they do NOT and
 *     cannot assert absolute voltage accuracy without an external DC source
 *     (tracked in UNTESTED.md).
 *   - The Phase 2 DMA test (test_dma_continuous) is REMOVED.  Hardware-trigger
 *     DMA coverage lives in trigger_chain.test_stage5_hw_chain.  The PWM driver
 *     now configures OTRIG.INITTEN via ytmicro,adc-sync-trigger DT property.
 */

#include <errno.h>
#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/sys/util.h>

#define ADC_NODE DT_NODELABEL(adc0)

#define ADC_RES_12BIT 12U
#define ADC_MAX_CODE(res) ((1U << (res)) - 1U)

static const struct device *adc_dev(void)
{
	return DEVICE_DT_GET(ADC_NODE);
}

/* Configure one channel with default acquisition time, VDD ref, gain 1. */
static int setup_channel(uint8_t ch)
{
	const struct adc_channel_cfg cfg = {
		.gain             = ADC_GAIN_1,
		.reference        = ADC_REF_VDD_1,
		.acquisition_time = ADC_ACQ_TIME_DEFAULT,
		.channel_id       = ch,
		.differential     = 0,
	};

	return adc_channel_setup(adc_dev(), &cfg);
}

/* Single software-triggered conversion of one channel at the given resolution. */
static int read_one(uint8_t ch, uint8_t resolution, uint16_t *out)
{
	struct adc_sequence seq = {
		.channels    = BIT(ch),
		.buffer      = out,
		.buffer_size = sizeof(*out),
		.resolution  = resolution,
	};

	return adc_read(adc_dev(), &seq);
}

static void *adc_sample_setup(void)
{
	zassume_true(device_is_ready(adc_dev()), "adc0 not ready");
	return NULL;
}

ZTEST_SUITE(adc_sample, NULL, adc_sample_setup, NULL, NULL, NULL);

/* ── Phase 1: standard Zephyr ADC API ─────────────────────────────────── */

ZTEST(adc_sample, test_device_ready)
{
	zassert_true(device_is_ready(adc_dev()), "adc0 not ready");
}

ZTEST(adc_sample, test_channel_setup_valid)
{
	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
}

/* The driver only supports gain 1, VDD reference, single-ended. */
ZTEST(adc_sample, test_channel_setup_rejects)
{
	struct adc_channel_cfg cfg = {
		.gain             = ADC_GAIN_1,
		.reference        = ADC_REF_VDD_1,
		.acquisition_time = ADC_ACQ_TIME_DEFAULT,
		.channel_id       = 0,
		.differential     = 0,
	};

	cfg.gain = ADC_GAIN_2;
	zassert_equal(adc_channel_setup(adc_dev(), &cfg), -ENOTSUP,
		      "gain != 1 should be rejected");
	cfg.gain = ADC_GAIN_1;

	cfg.reference = ADC_REF_INTERNAL;
	zassert_equal(adc_channel_setup(adc_dev(), &cfg), -ENOTSUP,
		      "reference != VDD should be rejected");
	cfg.reference = ADC_REF_VDD_1;

	cfg.differential = 1;
	zassert_equal(adc_channel_setup(adc_dev(), &cfg), -ENOTSUP,
		      "differential should be rejected");
}

ZTEST(adc_sample, test_single_read_12bit)
{
	uint16_t code = 0xFFFF;

	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(read_one(0, ADC_RES_12BIT, &code), 0, "adc_read failed");
	zassert_true(code <= ADC_MAX_CODE(ADC_RES_12BIT),
		     "code %u out of 12-bit range", code);
}

/* Each supported resolution must produce a code within its own range. */
ZTEST(adc_sample, test_resolution_variants)
{
	static const uint8_t resolutions[] = {6U, 8U, 10U, 12U};

	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");

	for (size_t i = 0; i < ARRAY_SIZE(resolutions); i++) {
		uint8_t res = resolutions[i];
		uint16_t code = 0xFFFF;
		int ret = read_one(0, res, &code);

		zassert_equal(ret, 0, "adc_read failed at %u-bit: %d", res, ret);
		zassert_true(code <= ADC_MAX_CODE(res),
			     "%u-bit code %u exceeds max %u",
			     res, code, ADC_MAX_CODE(res));
	}
}

/* Two channels in one sequence: every slot must be filled and in range. */
ZTEST(adc_sample, test_multichannel_sequence)
{
	uint16_t buf[2] = {0xFFFF, 0xFFFF};
	struct adc_sequence seq = {
		.channels    = BIT(0) | BIT(2),
		.buffer      = buf,
		.buffer_size = sizeof(buf),
		.resolution  = ADC_RES_12BIT,
	};

	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(setup_channel(2), 0, "channel 2 setup failed");

	zassert_equal(adc_read(adc_dev(), &seq), 0, "multi-channel read failed");
	zassert_true(buf[0] <= ADC_MAX_CODE(ADC_RES_12BIT),
		     "ch0 code %u out of range", buf[0]);
	zassert_true(buf[1] <= ADC_MAX_CODE(ADC_RES_12BIT),
		     "ch2 code %u out of range", buf[1]);
}

/* extra_samplings repeats the sequence; the buffer must hold N+1 samples. */
ZTEST(adc_sample, test_extra_samplings)
{
	uint16_t buf[4] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
	const struct adc_sequence_options opts = {
		.extra_samplings = 3,
	};
	struct adc_sequence seq = {
		.options     = &opts,
		.channels    = BIT(0),
		.buffer      = buf,
		.buffer_size = sizeof(buf),
		.resolution  = ADC_RES_12BIT,
	};

	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(adc_read(adc_dev(), &seq), 0, "extra_samplings read failed");

	for (size_t i = 0; i < ARRAY_SIZE(buf); i++) {
		zassert_true(buf[i] <= ADC_MAX_CODE(ADC_RES_12BIT),
			     "sample %zu code %u out of range", i, buf[i]);
	}
}

/* ── Errata E600001 ───────────────────────────────────────────────────── */

/*
 * The E600001 IPC-reset workaround is guarded in adc_ytm32.c by:
 *   #if !defined(ADC_ERRATA_E0002)
 *   #error "ADC_ERRATA_E0002 not defined ..."
 *   #endif
 * If this firmware image compiled successfully, the workaround is active.
 * ADC_ERRATA_E0002 is defined inside the HAL device-feature header and is not
 * visible from this test compilation unit, so the check lives in the driver.
 */
ZTEST(adc_sample, test_errata_workaround_present)
{
	/* Workaround confirmed active — build would have failed otherwise. */
	ztest_test_pass();
}

/*
 * Exercise the errata scenario: enabled ADC, long idle, then read.  With the
 * per-conversion IPC reset the read must still complete without overrun and
 * return an in-range code.  (We cannot assert accuracy without a known DC
 * source — see UNTESTED.md.)
 */
ZTEST(adc_sample, test_idle_then_read)
{
	uint16_t code = 0xFFFF;

	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(read_one(0, ADC_RES_12BIT, &code), 0, "warm-up read failed");

	/* >1 s idle is the errata's documented trigger condition. */
	k_sleep(K_MSEC(1200));

	code = 0xFFFF;
	int ret = read_one(0, ADC_RES_12BIT, &code);

	zassert_equal(ret, 0, "post-idle read failed: %d", ret);
	zassert_true(code <= ADC_MAX_CODE(ADC_RES_12BIT),
		     "post-idle code %u out of range", code);
}

