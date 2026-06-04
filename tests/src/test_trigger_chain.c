/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Staged eTMR / TMU / ADC-DMA bring-up tests.
 *
 * Each stage isolates one layer so a failure pinpoints the broken piece:
 *
 *   stage1_pwm           eTMR0 runs and emits its INIT-match output trigger
 *                        (OVF ISR fires + OTRIG.INITTEN set by the PWM driver).
 *                        Fail here -> PWM / trigger-source side.
 *
 *   stage2_tmu_route     TMU routes eTMR0_INIT_TRIG -> ADC0_EXT_TRIG and the
 *                        route register reads back correctly.
 *                        Fail here (stage1 ok) -> TMU device / clock / routing.
 *
 *   stage3_adc_dma_sw    ADC -> DMA datapath (software/continuous trigger):
 *                        one batch is delivered with the right shape.
 *                        Fail here -> ADC FIFO/watermark or DMA request/move.
 *
 *   stage4_adc_dma_soak_sw  DMA soak (software trigger): several back-to-back
 *                        batches with correct shape, in-range data, re-arm.
 *
 * NOTE: stage3/4 use ADC_YTM32_DMA_TRIGGER_SOFTWARE (free-running continuous).
 * Stage5 verifies the PWM-synchronised hardware-trigger path
 * (ADC_YTM32_DMA_TRIGGER_HARDWARE, eTMR->TMU->ADC).  MD1 hardware testing
 * shows the working path is INIT_TRIG(22) + OTRIG.INITTEN + a widened
 * trigger pulse + CIM ADC0_TRIG_SEL=2.  The ME0 factory Adc_Demo uses
 * EXT_TRIG(23)+MIDTEN, but that line does not deliver the eTMR trigger on MD1.
 * PTU is NOT required (RM 29.4.3.4).
 *
 * Hardware notes:
 *   - adc0 inputs are not driven by a calibrated source, so data is only checked
 *     to be within the resolution range, never for absolute accuracy.
 *   - The board enables eTMR0 with `ytmicro,adc-sync-trigger`, so the PWM driver
 *     programs OTRIG.INITTEN itself; these tests do NOT poke that register.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/adc/adc_ytm32.h>
#include <zephyr/drivers/pwm/pwm_ytm32_etmr.h>
#include <zephyr/drivers/misc/ytm32_tmu.h>
#include <zephyr/dt-bindings/tmu/ytm32b1md1-tmu.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define PWM_NODE DT_ALIAS(motor_pwm)
#define ADC_NODE DT_NODELABEL(adc0)
#define TMU_NODE DT_NODELABEL(tmu0)

#define ETMR0_BASE         DT_REG_ADDR(PWM_NODE)
#define ETMR_OTRIG_OFF     0x18U
#define ETMR_OTRIG_INITTEN BIT(0)

#define ADC_RES_12BIT 12U
#define ADC_MAX_CODE(res) ((1U << (res)) - 1U)

#define DMA_DEPTH    4U
#define DMA_CHANNELS (BIT(0) | BIT(1))
#define DMA_CH_COUNT 2U

static const struct device *pwm_dev(void) { return DEVICE_DT_GET(PWM_NODE); }
static const struct device *adc_dev(void) { return DEVICE_DT_GET(ADC_NODE); }
static const struct device *tmu_dev(void) { return DEVICE_DT_GET(TMU_NODE); }

/* ── shared DMA callback ─────────────────────────────────────────────── */

static K_SEM_DEFINE(g_dma_sem, 0, 8);
static volatile uint8_t  g_dma_ch_count;
static volatile uint16_t g_dma_depth;
static volatile uint32_t g_dma_cb_count;
static uint16_t g_dma_buf[DMA_CH_COUNT * DMA_DEPTH];

static void dma_cb(const struct device *dev, uint16_t *buf,
		   uint8_t ch_count, uint16_t depth, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(buf);
	ARG_UNUSED(user_data);

	g_dma_ch_count = ch_count;
	g_dma_depth = depth;
	g_dma_cb_count++;
	k_sem_give(&g_dma_sem);
}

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

static bool otrig_initten_set(void)
{
	uint32_t v = sys_read32((mem_addr_t)(ETMR0_BASE + ETMR_OTRIG_OFF));

	return (v & ETMR_OTRIG_INITTEN) != 0U;
}

/* ── suite ───────────────────────────────────────────────────────────── */

static volatile uint32_t g_ovf_count;

static void ovf_counting_cb(void *user_data)
{
	ARG_UNUSED(user_data);
	g_ovf_count++;
}

static void *trigger_chain_setup(void)
{
	zassume_true(device_is_ready(pwm_dev()), "eTMR0 (motor-pwm) not ready");
	zassume_true(device_is_ready(adc_dev()), "adc0 not ready");
	zassume_true(device_is_ready(tmu_dev()), "tmu0 not ready");
	return NULL;
}

ZTEST_SUITE(trigger_chain, NULL, trigger_chain_setup, NULL, NULL, NULL);

/* ── stage 1: eTMR runs and emits its output trigger ─────────────────── */

ZTEST(trigger_chain, test_stage1_pwm)
{
	const struct device *dev = pwm_dev();

	zassume_true(device_is_ready(dev), "eTMR0 not ready");

	/* Counter is running: the OVF ISR must fire. */
	g_ovf_count = 0;
	pwm_ytm32_register_ovf_cb(dev, ovf_counting_cb, NULL);
	k_sleep(K_MSEC(2));
	pwm_ytm32_register_ovf_cb(dev, NULL, NULL);

	zassert_true(g_ovf_count > 0,
		     "eTMR0 OVF never fired — timer not counting");

	/* Trigger source is emitting: the driver programmed OTRIG.INITTEN
	 * (board sets ytmicro,adc-sync-trigger).  The INIT-match event rides the
	 * eTMR0_INIT_TRIG line that the ADC routes — this is what feeds the TMU.
	 */
	zassert_true(otrig_initten_set(),
		     "OTRIG.INITTEN not set — eTMR0 is not emitting INIT_TRIG; "
		     "check ytmicro,adc-sync-trigger on the etmr0 node");
}

/* ── stage 2: TMU routes the trigger to the ADC ──────────────────────── */

ZTEST(trigger_chain, test_stage2_tmu_route)
{
	const struct device *tmu = tmu_dev();
	int ret;

	zassume_true(device_is_ready(tmu), "tmu0 not ready");

	ret = ytm32_tmu_route(tmu, YTM32_TMU_SRC_ETMR0_INIT_TRIG,
			      YTM32_TMU_TARGET_ADC0_EXT_TRIG);
	zassert_equal(ret, 0, "ytm32_tmu_route failed: %d", ret);

	uint32_t src = ytm32_tmu_get_route(tmu, YTM32_TMU_TARGET_ADC0_EXT_TRIG);

	zassert_equal(src, (uint32_t)YTM32_TMU_SRC_ETMR0_INIT_TRIG,
		      "TMU route read-back = %u, expected %u (route register not "
		      "programmed — check TMU clock/device)",
		      src, YTM32_TMU_SRC_ETMR0_INIT_TRIG);
}

/* ── stage 3: ADC accepts the trigger and DMA moves one batch (SW) ────── */

ZTEST(trigger_chain, test_stage3_adc_dma_sw)
{
	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(setup_channel(1), 0, "channel 1 setup failed");

	struct adc_ytm32_dma_config cfg = {
		.channels   = DMA_CHANNELS,
		.trigger    = ADC_YTM32_DMA_TRIGGER_SOFTWARE,
		.resolution = ADC_RES_12BIT,
		.buf        = g_dma_buf,
		.depth      = DMA_DEPTH,
		.cb         = dma_cb,
		.user_data  = NULL,
	};

	memset(g_dma_buf, 0xFF, sizeof(g_dma_buf));
	k_sem_reset(&g_dma_sem);
	g_dma_ch_count = 0;
	g_dma_depth = 0;
	g_dma_cb_count = 0;

	int ret = adc_ytm32_dma_start(adc_dev(), &cfg);

	zassert_equal(ret, 0, "adc_ytm32_dma_start failed: %d", ret);

	/* Continuous conversion fills the first batch in well under 100 ms. */
	ret = k_sem_take(&g_dma_sem, K_MSEC(100));

	adc_ytm32_dma_stop(adc_dev());

	zassert_equal(ret, 0,
		      "no SW-trigger DMA batch in 100 ms — isolate ADC conversion, "
		      "FIFO watermark, DMA request source/channel, or DMA callback/reload; "
		      "this stage does not exercise eTMR/TMU hardware triggering");
	zassert_equal(g_dma_ch_count, DMA_CH_COUNT,
		      "callback reported %u channels (expected %u)",
		      g_dma_ch_count, DMA_CH_COUNT);
	zassert_equal(g_dma_depth, DMA_DEPTH,
		      "callback reported depth %u (expected %u)",
		      g_dma_depth, DMA_DEPTH);
}

/* ── stage 4: SW-trigger soak — multiple batches, shape, data, re-arm ── */

#define SOAK_BATCHES 5U

ZTEST(trigger_chain, test_stage4_adc_dma_soak_sw)
{
	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(setup_channel(1), 0, "channel 1 setup failed");

	struct adc_ytm32_dma_config cfg = {
		.channels   = DMA_CHANNELS,
		.trigger    = ADC_YTM32_DMA_TRIGGER_SOFTWARE,
		.resolution = ADC_RES_12BIT,
		.buf        = g_dma_buf,
		.depth      = DMA_DEPTH,
		.cb         = dma_cb,
		.user_data  = NULL,
	};

	memset(g_dma_buf, 0xFF, sizeof(g_dma_buf));
	k_sem_reset(&g_dma_sem);
	g_dma_cb_count = 0;

	int ret = adc_ytm32_dma_start(adc_dev(), &cfg);

	zassert_equal(ret, 0, "adc_ytm32_dma_start failed: %d", ret);

	uint32_t t0 = k_cycle_get_32();

	/* Collect several batches; re-arm from thread context after each. */
	for (uint32_t i = 0; i < SOAK_BATCHES; i++) {
		ret = k_sem_take(&g_dma_sem, K_MSEC(100));
		zassert_equal(ret, 0, "batch %u timed out — re-arm/continuous "
			      "mode broke after %u batches", i, g_dma_cb_count);
		zassert_equal(g_dma_ch_count, DMA_CH_COUNT,
			      "batch %u: ch_count=%u", i, g_dma_ch_count);
		zassert_equal(g_dma_depth, DMA_DEPTH,
			      "batch %u: depth=%u", i, g_dma_depth);
		/* Re-arm for next batch (not needed after the last one). */
		if (i + 1 < SOAK_BATCHES) {
			zassert_equal(adc_ytm32_dma_resume(adc_dev()), 0,
				      "batch %u: resume failed", i);
		}
	}

	uint32_t elapsed_us = k_cyc_to_us_near32(k_cycle_get_32() - t0);

	adc_ytm32_dma_stop(adc_dev());

	/* Data integrity: every slot of the last batch within 12-bit range. */
	for (size_t i = 0; i < ARRAY_SIZE(g_dma_buf); i++) {
		zassert_true(g_dma_buf[i] <= ADC_MAX_CODE(ADC_RES_12BIT),
			     "DMA sample %zu code %u out of range",
			     i, g_dma_buf[i]);
	}

	/*
	 * Cadence sanity: in continuous mode the ADC converts back-to-back, so
	 * 5 batches complete far under the cumulative 500 ms of timeouts.  Assert
	 * the soak was conversion-paced and not a single late burst.
	 */
	zassert_true(elapsed_us < 100000U,
		     "5 batches took %u µs — far slower than expected; "
		     "continuous-mode cadence is wrong", elapsed_us);

	TC_PRINT("stage4: %u batches in %u µs (~%u µs/batch)\n",
		 SOAK_BATCHES, elapsed_us, elapsed_us / SOAK_BATCHES);
}

/* ── stage 5: hardware-triggered full chain (eTMR -> TMU -> ADC -> DMA) ─── */

ZTEST(trigger_chain, test_stage5_hw_chain)
{
	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(setup_channel(1), 0, "channel 1 setup failed");

	/* HARDWARE trigger: each batch is paced by the eTMR INIT-match pulse
	 * (INIT_TRIG) routed through the TMU, NOT by free-running conversion.
	 * The PWM runs at 20 kHz, so one trigger arrives every ~50 µs and a
	 * DMA_DEPTH-deep batch completes in ~DMA_DEPTH*50 µs.
	 */
	struct adc_ytm32_dma_config cfg = {
		.channels   = DMA_CHANNELS,
		.trigger    = ADC_YTM32_DMA_TRIGGER_HARDWARE,
		.resolution = ADC_RES_12BIT,
		.buf        = g_dma_buf,
		.depth      = DMA_DEPTH,
		.cb         = dma_cb,
		.user_data  = NULL,
	};

	memset(g_dma_buf, 0xFF, sizeof(g_dma_buf));
	k_sem_reset(&g_dma_sem);
	g_dma_cb_count = 0;

	int ret = adc_ytm32_dma_start(adc_dev(), &cfg);

	zassert_equal(ret, 0, "adc_ytm32_dma_start (hardware) failed: %d", ret);


	uint32_t t0 = k_cycle_get_32();

	for (uint32_t i = 0; i < SOAK_BATCHES; i++) {
		ret = k_sem_take(&g_dma_sem, K_MSEC(100));
		zassert_equal(ret, 0,
			      "hw batch %u timed out after %u batches — no eTMR "
			      "trigger reached the ADC (check OTRIG.INITTEN, TMU "
			      "route to INIT_TRIG, CIM ADC0_TRIG_SEL=2)",
			      i, g_dma_cb_count);
		zassert_equal(g_dma_ch_count, DMA_CH_COUNT,
			      "hw batch %u: ch_count=%u", i, g_dma_ch_count);
		zassert_equal(g_dma_depth, DMA_DEPTH,
			      "hw batch %u: depth=%u", i, g_dma_depth);
		if (i + 1 < SOAK_BATCHES) {
			zassert_equal(adc_ytm32_dma_resume(adc_dev()), 0,
				      "hw batch %u: resume failed", i);
		}
	}

	uint32_t elapsed_us = k_cyc_to_us_near32(k_cycle_get_32() - t0);

	adc_ytm32_dma_stop(adc_dev());

	for (size_t i = 0; i < ARRAY_SIZE(g_dma_buf); i++) {
		zassert_true(g_dma_buf[i] <= ADC_MAX_CODE(ADC_RES_12BIT),
			     "hw DMA sample %zu code %u out of range",
			     i, g_dma_buf[i]);
	}

	/* Cadence must track the PWM trigger rate, not free-running conversion:
	 * each batch needs DMA_DEPTH triggers at ~50 µs, so a batch should take
	 * roughly DMA_DEPTH*50 µs (=200 µs).
	 * Lower bound >50 µs/batch: below this the ADC is self-clocking, not PWM-paced.
	 * Upper bound <2000 µs/batch: above this the trigger delivery is broken/absent.
	 */
	uint32_t us_per_batch = elapsed_us / SOAK_BATCHES;

	TC_PRINT("stage5: %u hw batches in %u µs (~%u µs/batch, PWM-paced)\n",
		 SOAK_BATCHES, elapsed_us, us_per_batch);
	zassert_true(us_per_batch > 50U,
		     "cadence %u µs/batch too fast — ADC is self-clocking, not PWM-paced",
		     us_per_batch);
	zassert_true(us_per_batch < 2000U,
		     "cadence %u µs/batch too slow — check PWM trigger delivery",
		     us_per_batch);
}
