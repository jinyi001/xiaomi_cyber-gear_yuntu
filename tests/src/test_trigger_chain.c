/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Staged eTMR / TMU / ADC-DMA bring-up tests.
 *
 * Each stage isolates one layer so a failure pinpoints the broken piece:
 *
 *   stage1_pwm           eTMR0 runs and emits the board-selected ADC trigger
 *                        (OVF ISR fires + trigger enable bit is set).
 *                        Fail here -> PWM / trigger-source side.
 *
 *   stage2_tmu_route     TMU routes the ADC node's configured eTMR source to
 *                        ADC0_EXT_TRIG and the route register reads back correctly.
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
 * (ADC_YTM32_DMA_TRIGGER_HARDWARE, eTMR->TMU->ADC).  The board selects the
 * eTMR trigger source in DTS (INIT_TRIG via ytmicro,adc-sync-trigger or
 * EXT_TRIG via ytmicro,adc-mid-trigger); ADC_HW_TRIG_SRC must match it.
 * PTU is NOT required (RM 29.4.3.4).
 *
 * Hardware notes:
 *   - adc0 inputs are not driven by a calibrated source, so data is only checked
 *     to be within the resolution range, never for absolute accuracy.
 *   - The board enables eTMR0 with either `ytmicro,adc-sync-trigger` or
 *     `ytmicro,adc-mid-trigger`, so the PWM driver programs the trigger
 *     source itself; these tests only verify the resulting register state.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/adc/adc_ytm32.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_ytm32_etmr.h>
#include <zephyr/drivers/misc/ytm32_tmu.h>
#include <zephyr/drivers/dma/ytm32_dma_zli_timing.h>
#include <zephyr/dt-bindings/tmu/ytm32b1md1-tmu.h>
#include <zephyr/sys/time_units.h>
#include <zephyr/sys/util.h>
#include <YTM32B1MD1.h>

#include "arm_math.h"               /* arm_sin_cos_f32 (stage8 angle table) */
#include "../../src/foc/foc_loop.h" /* foc_math_step, FOC_DUTY_MAX (stage8) */

#define PWM_NODE DT_ALIAS(motor_pwm)
#define ADC_NODE DT_NODELABEL(adc0)
#define TMU_NODE DT_NODELABEL(tmu0)

#define ETMR0_REG ((eTMR_Type *)DT_REG_ADDR(PWM_NODE))

#define LATENCY_DEPTH      1U   /* depth=1: one trigger → one DMA interrupt */
#define LATENCY_SAMPLES    9999U

#define ADC_RES_12BIT 12U
#define ADC_MAX_CODE(res) ((1U << (res)) - 1U)

#ifndef TRIGGER_CHAIN_ADC_SMP_TICKS
#define TRIGGER_CHAIN_ADC_SMP_TICKS 8U
#endif

#define DMA_DEPTH    4U
#define DMA_CHANNELS (BIT(0) | BIT(1))
#define DMA_CH_COUNT 2U

static const struct device *pwm_dev(void) { return DEVICE_DT_GET(PWM_NODE); }
static const struct device *adc_dev(void) { return DEVICE_DT_GET(ADC_NODE); }
static const struct device *tmu_dev(void) { return DEVICE_DT_GET(TMU_NODE); }
static const struct device *adc_clock_dev(void) { return DEVICE_DT_GET(DT_CLOCKS_CTLR(ADC_NODE)); }

#define ADC_FUNC_CLOCK_ID      DT_CLOCKS_CELL(ADC_NODE, id)
#define ADC_CFG1_PRS_VALUE()   ((ADC0->CFG1 & ADC_CFG1_PRS_MASK) >> ADC_CFG1_PRS_SHIFT)
#define ADC_CFG1_STCNT_VALUE() ((ADC0->CFG1 & ADC_CFG1_STCNT_MASK) >> ADC_CFG1_STCNT_SHIFT)
#define ADC_SMP_VALUE()        ((ADC0->SMP & ADC_SMP_SMP_MASK) >> ADC_SMP_SMP_SHIFT)

static int adc_functional_clock_hz(uint32_t *hz)
{
	return clock_control_get_rate(adc_clock_dev(),
				      (clock_control_subsys_t)ADC_FUNC_CLOCK_ID, hz);
}

static uint32_t adc_conversion_clock_hz(uint32_t func_hz)
{
	/* Vendor HAL semantics: ADC_DRV_ConfigConverter() asserts
	 * FADC = func_clk / (1 + clockDivider), and ADC_SetClockDivide()
	 * writes clockDivider directly to CFG1.PRS.  Do not use 2^PRS here.
	 */
	return func_hz / (ADC_CFG1_PRS_VALUE() + 1U);
}

static uint32_t adc_sequence_time_ns(uint32_t fadc_hz, uint32_t channels)
{
	/* RM timing model used by the vendor docs: startup = STCNT+1 ADCK,
	 * sample = SMP+1 ADCK (HAL clips 0 to 1), conversion = 12 ADCK/channel.
	 * Startup is paid once when the ADC is enabled/armed, not once per eTMR
	 * trigger, so this helper returns the per-trigger sequence time.
	 */
	uint32_t sample_clocks = ADC_SMP_VALUE() + 1U;
	uint32_t per_channel_clocks = sample_clocks + 12U;
	uint64_t ns = (uint64_t)per_channel_clocks * channels * 1000000000ULL;

	return (uint32_t)((ns + fadc_hz / 2U) / fadc_hz);
}

static void print_adc_clock_truth(const char *stage)
{
	uint32_t func_hz = 0U;
	int ret = adc_functional_clock_hz(&func_hz);

	zassert_equal(ret, 0, "clock_control_get_rate(adc0) failed: %d", ret);
	zassert_true(func_hz > 0U, "adc0 functional clock is 0");

	uint32_t fadc_hz = adc_conversion_clock_hz(func_hz);
	uint32_t sample_ns = (uint32_t)(((uint64_t)(ADC_SMP_VALUE() + 1U) * 1000000000ULL
				       + fadc_hz / 2U) / fadc_hz);
	uint32_t startup_ns = (uint32_t)(((uint64_t)(ADC_CFG1_STCNT_VALUE() + 1U) * 1000000000ULL
				        + fadc_hz / 2U) / fadc_hz);
	uint32_t seq_ns = adc_sequence_time_ns(fadc_hz, DMA_CH_COUNT);

	TC_PRINT("%s ADC clock truth: func=%u Hz  CFG1=0x%08x PRS=%u -> FADC=%u Hz "
		 "(func/(PRS+1))  STCNT=%u (%u ns startup)  SMP=%u (%u ns sample)  "
		 "%u-ch seq≈%u ns\n",
		 stage, func_hz, ADC0->CFG1, ADC_CFG1_PRS_VALUE(), fadc_hz,
		 ADC_CFG1_STCNT_VALUE(), startup_ns, ADC_SMP_VALUE(), sample_ns,
		 DMA_CH_COUNT, seq_ns);
}

/* ── shared DMA callback ─────────────────────────────────────────────── */

static K_SEM_DEFINE(g_dma_sem, 0, 8);

/* Drain stale normal-callback semaphore tokens before starting a new timed
 * sample.  With depth=1 and RAM-reload DMA, stage6/8 can produce one token per
 * PWM period.  If the test thread falls behind (stage8's FOC path is heavy), a
 * counting semaphore may retain old tokens; consuming one immediately after
 * ytm32_dma_zli_timing_reset() would pair a stale token with a freshly reset
 * timing snapshot and report snap.valid=false even though the ADC/DMA trigger
 * chain is still alive.  Draining makes the following k_sem_take() correspond
 * to a post-reset DMA interrupt.
 */
static void drain_dma_sem(void)
{
	while (k_sem_take(&g_dma_sem, K_NO_WAIT) == 0) {
	}
}

static volatile uint8_t  g_dma_ch_count;
static volatile uint16_t g_dma_depth;
static volatile uint32_t g_dma_cb_count;
static uint16_t g_dma_buf[DMA_CH_COUNT * DMA_DEPTH];

/* stage6: latency measurement */
static uint16_t          g_latency_buf[DMA_CH_COUNT * LATENCY_DEPTH];
static volatile uint32_t g_dma_cnt;    /* eTMR CNT read at DMA ISR entry */
static volatile uint32_t g_lat_cnt_entry; /* eTMR CNT at stage6 zl_cb entry */
static volatile uint32_t g_lat_cnt_exit;  /* eTMR CNT after stage6 PWM write */
static volatile uint32_t g_cal_t0;     /* CPU cycle at first OVF */
static volatile uint32_t g_cal_t1;     /* CPU cycle at second OVF */
static volatile uint8_t  g_cal_count;  /* counts OVF firings during calibration */
static volatile bool     g_irq_lock_active;
static volatile bool     g_zli_during_lock;
static volatile bool     g_notify_during_lock;
static volatile uint32_t g_zli_lock_count;
static volatile uint32_t g_notify_lock_count;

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
		/* Front-end 100 Ω + 1 nF settles in ~407 ns (τ=R·C=100 ns).
		 * TRIGGER_CHAIN_ADC_SMP_TICKS lets the suite sweep the raw ADC SMP
		 * register value when FADC changes (for example 6/8/13 at FADC=16 MHz).
		 */
		.acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS,
						     TRIGGER_CHAIN_ADC_SMP_TICKS),
		.channel_id       = ch,
		.differential     = 0,
	};

	return adc_channel_setup(adc_dev(), &cfg);
}

/* TMU source that adc0 is configured to use (drives stage2 route check). */
#define ADC_HW_TRIG_SRC DT_PROP(ADC_NODE, ytmicro_hw_trigger_source)

#if DT_PROP(PWM_NODE, ytmicro_adc_sync_trigger)
#define EXPECTED_ADC_HW_TRIG_SRC YTM32_TMU_SRC_ETMR0_INIT_TRIG
#elif DT_NODE_HAS_PROP(PWM_NODE, ytmicro_adc_mid_trigger)
#define EXPECTED_ADC_HW_TRIG_SRC YTM32_TMU_SRC_ETMR0_EXT_TRIG
#else
#define EXPECTED_ADC_HW_TRIG_SRC UINT32_MAX
#endif

#if EXPECTED_ADC_HW_TRIG_SRC != UINT32_MAX
BUILD_ASSERT(ADC_HW_TRIG_SRC == EXPECTED_ADC_HW_TRIG_SRC,
	     "adc0 ytmicro,hw-trigger-source does not match the eTMR ADC trigger source");
#endif

static bool otrig_initten_set(void)
{
	return (ETMR0_REG->OTRIG & eTMR_OTRIG_INITTEN_MASK) != 0U;
}

/* ── suite ───────────────────────────────────────────────────────────── */

static volatile uint32_t g_ovf_count;

static void ovf_counting_cb(void *user_data)
{
	ARG_UNUSED(user_data);
	g_ovf_count++;
}

/* Liveness/jitter probe: capture DWT timestamps for two consecutive OVFs. */
static void cal_ovf_cb(void *user_data)
{
	ARG_UNUSED(user_data);
	/* DWT->CYCCNT counts CPU core cycles.  The delta between two OVF
	 * callbacks is useful as a jitter/liveness probe, but not as a stable
	 * clock-frequency measurement because interrupt-entry latency varies.
	 */
	uint32_t t = DWT->CYCCNT;

	if (g_cal_count == 0U) {
		g_cal_t0 = t;
		g_cal_count = 1U;
	} else if (g_cal_count == 1U) {
		g_cal_t1 = t;
		g_cal_count = 2U;
		k_sem_give(&g_dma_sem);
	}
}

/*
 * Zero-latency callback for latency measurement.
 * Called from ZL DMA ISR (NVIC prio 0, never masked).
 * MUST NOT call any Zephyr kernel APIs.
 */
static void latency_zl_cb(const struct device *dev, uint16_t *buf,
			   uint8_t ch_count, uint16_t depth, void *user_data)
{
	g_dma_cnt = ETMR0_REG->CNT;
	ARG_UNUSED(dev);
	ARG_UNUSED(buf);
	ARG_UNUSED(user_data);
	g_dma_ch_count = ch_count;
	g_dma_depth    = depth;
	g_dma_cb_count++;
	g_zli_lock_count++;
	if (g_irq_lock_active) {
		g_zli_during_lock = true;
	}
}

/*
 * stage6 zero-latency callback: same actuation shape as stage8's foc_zl_cb
 * (record entry CNT, write the three PWM duties, record exit CNT) but WITHOUT
 * the FOC math, so stage6 measures the bare datapath's trigger→PWM-write-done
 * latency.  Writes a neutral mid-scale duty on all three phases (equal duties =
 * no net motor drive).  Runs in the ZL DMA ISR (NVIC prio 0, never masked):
 * register writes only, no Zephyr kernel APIs.
 */
static void latency_pwm_zl_cb(const struct device *dev, uint16_t *buf,
			      uint8_t ch_count, uint16_t depth, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(buf);
	ARG_UNUSED(user_data);

	uint32_t entry = ETMR0_REG->CNT;

	g_lat_cnt_entry = entry;
	g_dma_cnt = entry;   /* trigger→ISR-entry latency (diagnostic, unchanged) */

	/* Real actuation: write three equal mid-scale duties — mirrors the PWM-write
	 * cost of stage8's foc_zl_cb without computing FOC. */
	pwm_ytm32_update_3phase_isr(pwm_dev(), FOC_DUTY_MID, FOC_DUTY_MID, FOC_DUTY_MID);

	g_dma_ch_count = ch_count;
	g_dma_depth    = depth;
	g_dma_cb_count++;
	g_lat_cnt_exit = ETMR0_REG->CNT;
}

/*
 * Notification callback for latency measurement.
 * Called from the ADC driver's software-pended normal ISR context.
 * Safe to call k_sem_give here.
 */
static void latency_notify_cb(const struct device *dev, uint16_t *buf,
			      uint8_t ch_count, uint16_t depth, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(buf);
	ARG_UNUSED(ch_count);
	ARG_UNUSED(depth);
	ARG_UNUSED(user_data);
	g_notify_lock_count++;
	if (g_irq_lock_active) {
		g_notify_during_lock = true;
	}
	k_sem_give(&g_dma_sem);
}

static void *trigger_chain_setup(void)
{
	zassume_true(device_is_ready(pwm_dev()), "eTMR0 (motor-pwm) not ready");
	zassume_true(device_is_ready(adc_dev()), "adc0 not ready");
	zassume_true(device_is_ready(tmu_dev()), "tmu0 not ready");

#if defined(CONFIG_DMA_YTM32_CH8_ZLI_TIMING)
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0U;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	zassert_true((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0U,
		     "DWT cycle counter not implemented on this CPU");
#endif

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

	/* Trigger source is emitting.  Two mutually exclusive DTS configurations:
	 *   ytmicro,adc-sync-trigger → OTRIG.INITTEN → TMU slot 22 (INIT_TRIG)
	 *   ytmicro,adc-mid-trigger  → OTRIG.MIDTEN  → TMU slot 23 (EXT_TRIG)
	 */
#if DT_PROP(PWM_NODE, ytmicro_adc_sync_trigger)
	zassert_true(otrig_initten_set(),
		     "OTRIG.INITTEN not set — eTMR0 is not emitting INIT_TRIG; "
		     "check ytmicro,adc-sync-trigger on the etmr0 node");
#elif DT_NODE_HAS_PROP(PWM_NODE, ytmicro_adc_mid_trigger)
	zassert_true((ETMR0_REG->OTRIG & eTMR_OTRIG_MIDTEN_MASK) != 0U,
		     "OTRIG.MIDTEN not set — eTMR0 is not emitting EXT_TRIG; "
		     "check ytmicro,adc-mid-trigger on the etmr0 node");
#else
	ztest_test_skip();
#endif
}

/* ── stage 2: TMU routes the trigger to the ADC ──────────────────────── */

ZTEST(trigger_chain, test_stage2_tmu_route)
{
	const struct device *tmu = tmu_dev();
	int ret;

	zassume_true(device_is_ready(tmu), "tmu0 not ready");

	ret = ytm32_tmu_route(tmu, ADC_HW_TRIG_SRC,
			      YTM32_TMU_TARGET_ADC0_EXT_TRIG);
	zassert_equal(ret, 0, "ytm32_tmu_route failed: %d", ret);

	uint32_t src = ytm32_tmu_get_route(tmu, YTM32_TMU_TARGET_ADC0_EXT_TRIG);

	zassert_equal(src, (uint32_t)ADC_HW_TRIG_SRC,
		      "TMU route read-back = %u, expected %u (route register not "
		      "programmed — check TMU clock/device)",
		      src, (uint32_t)ADC_HW_TRIG_SRC);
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

	/* HARDWARE trigger: each batch is paced by the eTMR trigger routed
	 * through the TMU, NOT by free-running conversion.  The PWM runs at
	 * 20 kHz, so one trigger arrives every ~50 µs and a DMA_DEPTH-deep
	 * batch completes in ~DMA_DEPTH*50 µs.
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
			      "trigger reached the ADC (check trigger-enable bit, TMU"
			      "route, CIM ADC0_TRIG_SEL=2)",
			      i, g_dma_cb_count);
		zassert_equal(g_dma_ch_count, DMA_CH_COUNT,
			      "hw batch %u: ch_count=%u", i, g_dma_ch_count);
		zassert_equal(g_dma_depth, DMA_DEPTH,
			      "hw batch %u: depth=%u", i, g_dma_depth);
		/* RAM-reload DMA: no resume needed — channel auto-restarts. */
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

/* ── stage 6: single-trigger latency (eTMR trigger → DMA ISR entry) ──── */

ZTEST(trigger_chain, test_stage6_hw_trigger_latency)
{
	/* Step 1: capture period geometry from hardware.
	 * MOD-INIT+1 is the inclusive eTMR period in counter ticks.
	 * The DWT timestamp delta from two OVF callbacks is printed only as a
	 * jitter/liveness observation; it is not used for cycle→µs conversion
	 * because interrupt-entry latency varies between the two callbacks.
	 */
	g_cal_count = 0U;
	k_sem_reset(&g_dma_sem);
	pwm_ytm32_register_ovf_cb(pwm_dev(), cal_ovf_cb, NULL);
	int ret = k_sem_take(&g_dma_sem, K_MSEC(10));
	pwm_ytm32_register_ovf_cb(pwm_dev(), NULL, NULL);
	zassert_equal(ret, 0, "calibration OVF timeout — eTMR not running");

	uint32_t observed_ovf_cyc = g_cal_t1 - g_cal_t0;
	uint32_t init_val       = ETMR0_REG->INIT;
	uint32_t mod_val        = ETMR0_REG->MOD;
	uint32_t period_ticks   = mod_val - init_val + 1U;
	/* Convert eTMR ticks and DWT cycles with their own clock domains.
	 *
	 * eTMR ticks use the PWM driver's counter clock (post-prescaler, derived
	 * from the actual SCU status at init).  DWT->CYCCNT counts CPU core cycles,
	 * so DWT durations must use sys_clock_hw_cycles_per_sec(), not the noisy
	 * delta between two OVF ISR timestamps.  Keep observed_ovf_cyc only as a
	 * debug value: it includes interrupt-entry jitter and can vary run to run.
	 */
	uint64_t etmr_clk_hz = 0U;
	ret = pwm_get_cycles_per_sec(pwm_dev(), 0U, &etmr_clk_hz);
	zassert_equal(ret, 0, "pwm_get_cycles_per_sec failed: %d", ret);
	zassert_true(etmr_clk_hz > 0U, "eTMR counter clock is 0");
	uint32_t dwt_clk_hz = sys_clock_hw_cycles_per_sec();
	zassert_true(dwt_clk_hz > 0U, "DWT/core clock is 0");
	uint32_t period_us = (uint32_t)(((uint64_t)period_ticks * 1000000ULL
				       + etmr_clk_hz / 2U) / etmr_clk_hz);
	uint32_t period_dwt_cyc = (uint32_t)(((uint64_t)period_ticks * dwt_clk_hz
					     + etmr_clk_hz / 2U) / etmr_clk_hz);

	TC_PRINT("stage6 cal debug: t0=%u t1=%u observed_ovf_cyc=%u "
		 "period_dwt_cyc=%u ticks=%u etmr_clk=%llu dwt_clk=%u\n",
		 g_cal_t0, g_cal_t1, observed_ovf_cyc,
		 period_dwt_cyc, period_ticks,
		 (unsigned long long)etmr_clk_hz, dwt_clk_hz);
	uint32_t trigger_ref;
	const char *trigger_name;

#if ADC_HW_TRIG_SRC == YTM32_TMU_SRC_ETMR0_INIT_TRIG
	/* INIT_TRIG fires one tick after TOF/OVF, when the counter just wrapped. */
	trigger_ref = init_val + 1U;
	trigger_name = "INIT_TRIG";
#elif ADC_HW_TRIG_SRC == YTM32_TMU_SRC_ETMR0_EXT_TRIG
	/* MIDTEN fires when counter = MID register (MID = MOD/2). */
	trigger_ref = ETMR0_REG->MID;
	trigger_name = "EXT_TRIG";
#else
	ztest_test_skip();
#endif

	TC_PRINT("stage6 cal: period=%u µs  period_ticks=%u  init=%u  mod=%u  %s_ref=%u\n",
		 period_us, period_ticks, init_val, mod_val, trigger_name, trigger_ref);

	zassert_true(period_ticks > 0U, "invalid eTMR period");

	/* Deadline window: trigger → current period's MOD (when shadow duties latch
	 * at MOD→INIT).  EXT_TRIG fires at MID (half-period) so the budget is MID→MOD
	 * = half the period — same model as stage8.
	 */
	uint32_t deadline_ticks = period_ticks - trigger_ref;
	uint32_t miss = 0U, worst_done = 0U;

	/* Step 2: start hardware-triggered DMA with depth=1 so each eTMR trigger
	 * produces exactly one DMA interrupt, giving a true per-trigger latency.
	 */
	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(setup_channel(1), 0, "channel 1 setup failed");

	struct adc_ytm32_dma_config cfg = {
		.channels   = DMA_CHANNELS,
		.trigger    = ADC_YTM32_DMA_TRIGGER_HARDWARE,
		.resolution = ADC_RES_12BIT,
		.buf        = g_latency_buf,
		.depth      = LATENCY_DEPTH,
		.zl_cb      = latency_pwm_zl_cb,  /* CNT entry + PWM write + CNT exit */
		.cb         = latency_notify_cb,  /* k_sem_give from normal callback */
		.user_data  = NULL,
	};

	memset(g_latency_buf, 0xFF, sizeof(g_latency_buf));
	k_sem_reset(&g_dma_sem);
	g_dma_cb_count = 0U;

	ytm32_dma_zli_timing_reset(8U);
	ret = adc_ytm32_dma_start(adc_dev(), &cfg);
	zassert_equal(ret, 0, "adc_ytm32_dma_start (latency) failed: %d", ret);
	print_adc_clock_truth("stage6");

	/* Step 3: collect LATENCY_SAMPLES measurements.
	 * latency_ticks = CNT_at_DMA_ISR - counter value at the configured trigger.
	 * If the counter wrapped before the ISR, account for the inclusive period.
	 */
	uint32_t lat_min = UINT32_MAX, lat_max = 0U, lat_sum = 0U;

#if defined(CONFIG_DMA_YTM32_CH8_ZLI_TIMING)
	/* DWT cycle-level per-stage accumulation. */
	uint32_t zli_total_min = UINT32_MAX, zli_total_max = 0U, zli_total_sum = 0U;
	uint32_t adc_top_min = UINT32_MAX, adc_top_max = 0U, adc_top_sum = 0U;
	uint32_t dma_stop_min = UINT32_MAX, dma_stop_max = 0U, dma_stop_sum = 0U;
	uint32_t zlcb_min = UINT32_MAX, zlcb_max = 0U, zlcb_sum = 0U;
	uint32_t nvic_pend_min = UINT32_MAX, nvic_pend_max = 0U, nvic_pend_sum = 0U;
	uint32_t hal_irq_min = UINT32_MAX, hal_irq_max = 0U, hal_irq_sum = 0U;
	uint32_t vendor_bridge_min = UINT32_MAX, vendor_bridge_max = 0U, vendor_bridge_sum = 0U;
	uint32_t notify_lat_min = UINT32_MAX, notify_lat_max = 0U, notify_lat_sum = 0U;
	uint32_t notify_captured = 0U;
	struct ytm32_dma_zli_timing_snapshot snap;
#endif

	for (uint32_t i = 0U; i < LATENCY_SAMPLES; i++) {
		ytm32_dma_zli_timing_reset(8U);
		drain_dma_sem();
		/* RAM-reload DMA: no resume — channel auto-restarts. */
		ret = k_sem_take(&g_dma_sem, K_MSEC(100));
		zassert_equal(ret, 0, "sample %u timed out", i);

		uint32_t cnt = g_dma_cnt;
		uint32_t lat_ticks = (cnt >= trigger_ref) ?
			(cnt - trigger_ref) : (period_ticks - trigger_ref + cnt);

		lat_min = MIN(lat_min, lat_ticks);
		lat_max = MAX(lat_max, lat_ticks);
		lat_sum += lat_ticks;

		/* trigger→PWM-write-done deadline (same wraparound disambiguation as
		 * stage8): if the callback entered before trigger_ref, or the counter
		 * wrapped between entry and exit, this conversion's write lands in the
		 * next PWM cycle relative to its trigger.
		 */
		uint32_t entry_cnt = g_lat_cnt_entry;
		uint32_t exit_cnt = g_lat_cnt_exit;
		bool wrapped_after_trigger = (entry_cnt < trigger_ref) ||
					  (exit_cnt < entry_cnt);
		uint32_t done_ticks = wrapped_after_trigger
			? (period_ticks - trigger_ref + exit_cnt)
			: (exit_cnt - trigger_ref);

		worst_done = MAX(worst_done, done_ticks);
		if (done_ticks > deadline_ticks) {
			miss++;
		}

#if defined(CONFIG_DMA_YTM32_CH8_ZLI_TIMING)
		ytm32_dma_zli_timing_snapshot(&snap);
		zassert_true(snap.valid, "sample %u: ZLI timing snapshot invalid", i);

		uint32_t d;
		d = snap.irq_exit - snap.irq_entry;
		zli_total_min = MIN(zli_total_min, d);
		zli_total_max = MAX(zli_total_max, d);
		zli_total_sum += d;

		d = snap.hal_irq_exit - snap.hal_irq_entry;
		hal_irq_min = MIN(hal_irq_min, d);
		hal_irq_max = MAX(hal_irq_max, d);
		hal_irq_sum += d;

		d = snap.vendor_bridge_exit - snap.vendor_bridge_entry;
		vendor_bridge_min = MIN(vendor_bridge_min, d);
		vendor_bridge_max = MAX(vendor_bridge_max, d);
		vendor_bridge_sum += d;

		d = snap.adc_dma_cb_exit - snap.adc_dma_cb_entry;
		adc_top_min = MIN(adc_top_min, d);
		adc_top_max = MAX(adc_top_max, d);
		adc_top_sum += d;

		d = snap.dma_stop_end - snap.dma_stop_begin;
		dma_stop_min = MIN(dma_stop_min, d);
		dma_stop_max = MAX(dma_stop_max, d);
		dma_stop_sum += d;

		d = snap.zl_cb_end - snap.zl_cb_begin;
		zlcb_min = MIN(zlcb_min, d);
		zlcb_max = MAX(zlcb_max, d);
		zlcb_sum += d;

		d = snap.nvic_pend_end - snap.nvic_pend_begin;
		nvic_pend_min = MIN(nvic_pend_min, d);
		nvic_pend_max = MAX(nvic_pend_max, d);
		nvic_pend_sum += d;

		if (snap.notify_isr_entry > snap.nvic_pend_end) {
			d = snap.notify_isr_entry - snap.nvic_pend_end;
			notify_lat_min = MIN(notify_lat_min, d);
			notify_lat_max = MAX(notify_lat_max, d);
			notify_lat_sum += d;
			notify_captured++;
		}
#endif
	}

	adc_ytm32_dma_stop(adc_dev());

	/* Convert ticks → µs using calibrated period. */
	uint32_t lat_avg = lat_sum / LATENCY_SAMPLES;
	uint32_t min_us  = lat_min * period_us / period_ticks;
	uint32_t avg_us  = lat_avg * period_us / period_ticks;
	uint32_t max_us  = lat_max * period_us / period_ticks;

	TC_PRINT("stage6: %s→user-zl_cb latency (n=%u, depth=1):\n"
		 "  ticks: min=%u  avg=%u  max=%u  (period=%u ticks)\n"
		 "  time:  min=%u µs  avg=%u µs  max=%u µs\n",
		 trigger_name, LATENCY_SAMPLES,
		 lat_min, lat_avg, lat_max, period_ticks,
		 min_us, avg_us, max_us);

	uint32_t window_us = (uint32_t)(((uint64_t)deadline_ticks * 1000000ULL
					+ etmr_clk_hz / 2U) / etmr_clk_hz);
	uint32_t worst_done_us = (uint32_t)(((uint64_t)worst_done * 1000000ULL
					    + etmr_clk_hz / 2U) / etmr_clk_hz);

	TC_PRINT("stage6 DEADLINE (trigger→PWM-write-done vs trigger→MOD):\n"
		 "  window=%u ticks (%u µs)  worst-done=%u ticks (%u µs)  "
		 "met=%u/%u  missed=%u/%u\n",
		 deadline_ticks, window_us, worst_done, worst_done_us,
		 LATENCY_SAMPLES - miss, LATENCY_SAMPLES, miss, LATENCY_SAMPLES);

	zassert_equal(miss, 0U,
		      "trigger→PWM-write-done missed deadline %u/%u times — "
		      "worst=%u ticks (%u µs) vs window=%u ticks (%u µs)",
		      miss, LATENCY_SAMPLES,
		      worst_done, worst_done_us, deadline_ticks, window_us);

#if defined(CONFIG_DMA_YTM32_CH8_ZLI_TIMING)
	TC_PRINT("stage6 DWT ZLI breakdown (n=%u, cycles):\n"
		 "  eTMR period: %u DWT cycles (%u µs)\n"
		 "  DMA8 ZLI total:  min=%u  avg=%u  max=%u\n"
		 "  vendor HAL IRQ:  min=%u  avg=%u  max=%u\n"
		 "  vendor bridge:   min=%u  avg=%u  max=%u\n"
		 "  ADC top-half:    min=%u  avg=%u  max=%u\n"
		 "  DMA stop:        min=%u  avg=%u  max=%u\n"
		 "  user zl_cb:      min=%u  avg=%u  max=%u\n"
		 "  NVIC pend:       min=%u  avg=%u  max=%u\n"
		 "  pend→notify ISR: min=%u  avg=%u  max=%u\n",
		 LATENCY_SAMPLES,
		 period_dwt_cyc, period_us,
		 zli_total_min, zli_total_sum / LATENCY_SAMPLES, zli_total_max,
		 hal_irq_min, hal_irq_sum / LATENCY_SAMPLES, hal_irq_max,
		 vendor_bridge_min, vendor_bridge_sum / LATENCY_SAMPLES, vendor_bridge_max,
		 adc_top_min, adc_top_sum / LATENCY_SAMPLES, adc_top_max,
		 dma_stop_min, dma_stop_sum / LATENCY_SAMPLES, dma_stop_max,
		 zlcb_min, zlcb_sum / LATENCY_SAMPLES, zlcb_max,
		 nvic_pend_min, nvic_pend_sum / LATENCY_SAMPLES, nvic_pend_max,
		 notify_lat_min, notify_lat_sum / LATENCY_SAMPLES, notify_lat_max);

	/* MIDTEN triggers at MOD/2 — FOC must complete within the remaining
	 * half-period (MID → MOD).  Budget = period/2 in DWT cycles.
	 */
	uint32_t zli_max_us = (period_dwt_cyc > 0U)
		? (uint32_t)(((uint64_t)zli_total_max * period_us) / period_dwt_cyc)
		: 0U;

	zassert_true(zli_total_max <= period_dwt_cyc / 2U,
		     "DMA8 ZLI path exceeded half eTMR period (MID→MOD budget): "
		     "max=%u cycles > budget=%u cycles (%u µs > %u µs)",
		     zli_total_max, period_dwt_cyc / 2U,
		     zli_max_us, period_us / 2U);

	/* notify (normal-prio) ISR must follow the ZLI NVIC pend within one eTMR
	 * period; a chronically late notify path would otherwise stay hidden behind
	 * the 100 ms k_sem_take timeout and let the test "barely pass". */
	zassert_true(notify_captured >= LATENCY_SAMPLES / 2U,
		     "pend→notify ISR latency captured only %u/%u times — notify path "
		     "not exercised, assertion would be vacuous",
		     notify_captured, LATENCY_SAMPLES);
	zassert_true(notify_lat_max <= period_dwt_cyc,
		     "pend→notify ISR latency exceeded one eTMR period: max=%u cycles "
		     "> budget=%u cycles — notify callback chronically delayed",
		     notify_lat_max, period_dwt_cyc);
#endif
}

/* ── stage 7: DMA ZLI bypasses irq_lock; normal cb is deferred ───────── */

ZTEST(trigger_chain, test_stage7_dma_zli_during_irq_lock)
{
	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(setup_channel(1), 0, "channel 1 setup failed");

	struct adc_ytm32_dma_config cfg = {
		.channels   = DMA_CHANNELS,
		.trigger    = ADC_YTM32_DMA_TRIGGER_HARDWARE,
		.resolution = ADC_RES_12BIT,
		.buf        = g_latency_buf,
		.depth      = LATENCY_DEPTH,
		.zl_cb      = latency_zl_cb,
		.cb         = latency_notify_cb,
		.user_data  = NULL,
	};

	memset(g_latency_buf, 0xFF, sizeof(g_latency_buf));
	k_sem_reset(&g_dma_sem);
	g_dma_cb_count = 0U;
	g_zli_lock_count = 0U;
	g_notify_lock_count = 0U;
	g_zli_during_lock = false;
	g_notify_during_lock = false;
	g_irq_lock_active = false;

	int ret = adc_ytm32_dma_start(adc_dev(), &cfg);
	zassert_equal(ret, 0, "adc_ytm32_dma_start (zli lock) failed: %d", ret);

	/* Hold irq_lock across several PWM periods.  A real zero-latency DMA ISR
	 * must still execute and record g_zli_during_lock while the normal notify
	 * ISR remains masked until irq_unlock().
	 */
	unsigned int key = irq_lock();
	g_irq_lock_active = true;
	for (volatile uint32_t i = 0U; i < 200000U && !g_zli_during_lock; i++) {
	}
	bool zli_hit = g_zli_during_lock;
	bool notify_hit_while_locked = g_notify_during_lock;
	g_irq_lock_active = false;
	irq_unlock(key);

	ret = k_sem_take(&g_dma_sem, K_MSEC(100));
	adc_ytm32_dma_stop(adc_dev());

	zassert_true(zli_hit,
		     "DMA zl_cb did not run while irq_lock was active — DMA ch8 is not zero-latency");
	zassert_false(notify_hit_while_locked,
		      "normal DMA cb ran while irq_lock was active — notify callback is not deferred");
	zassert_equal(ret, 0, "normal DMA callback did not run after irq_unlock");
	zassert_true(g_notify_lock_count > 0U, "normal DMA callback never ran");
}

/* ── stage 8: FOC current-loop compute inside the live trigger chain ──── */

/*
 * stage8 runs the real FOC math (foc_math_step) inside the ADC-DMA zero-latency
 * callback of a live eTMR→TMU→ADC→DMA chain, so the measured cost includes what
 * an offline benchmark cannot: ADC→DMA→ISR-entry latency, FPU lazy-stacking on
 * the first float use inside the ZLI ISR, and preemption relative to the eTMR
 * OVF ISR.  The ADC driver already brackets the zl_cb with DWT marks
 * (ZL_CB_BEGIN/END), so the FOC cost lands in snap.zl_cb_{begin,end} with no
 * driver changes.  This also prototypes moving the production foc_adc_dma_cb
 * logic onto the zl_cb path and validates that floating point is usable from a
 * prio-0 zero-latency ISR.
 */
#define FOC_TAB_SIZE       256U
#define FOC_WARMUP_SAMPLES 8U              /* one-shot FPU/ZLI startup outliers */
#define FOC_FAKE_VQ        6.0f            /* quadrature voltage command (V) */
#define FOC_FAKE_INV_VBUS  (1.0f / 24.0f) /* 1 / nominal 24 V PVDD bus */
#define FOC_FAKE_ADC_ZERO  2048.0f        /* 12-bit mid-scale = zero current */
#define FOC_FAKE_ADC_SCALE 0.01f          /* arbitrary LSB->A; cost is data-independent */

static float g_foc_sin_tab[FOC_TAB_SIZE];
static float g_foc_cos_tab[FOC_TAB_SIZE];
static volatile uint16_t g_foc_idx;
static volatile float    g_foc_da, g_foc_db, g_foc_dc;
static volatile uint32_t g_foc_cnt_entry;  /* eTMR CNT at zl_cb entry  */
static volatile uint32_t g_foc_cnt_exit;   /* eTMR CNT after PWM write */

/*
 * Zero-latency FOC callback.  Runs in the DMA top-half (NVIC prio 0, never
 * masked by irq_lock).  MUST NOT use Zephyr kernel APIs — only float math and
 * register writes, which is exactly the production current-loop work.
 */
static void foc_zl_cb(const struct device *dev, uint16_t *buf,
		      uint8_t ch_count, uint16_t depth, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ch_count);
	ARG_UNUSED(depth);
	ARG_UNUSED(user_data);

	g_foc_cnt_entry = ETMR0_REG->CNT;

	/* Fake rotor angle: read precomputed sin/cos (mirrors angle_cache_get_sincos). */
	uint16_t idx = g_foc_idx;
	float sin_e = g_foc_sin_tab[idx];
	float cos_e = g_foc_cos_tab[idx];

	/* Real ADC samples from the DMA buffer, scaled by fake calibration
	 * (mirrors foc_current_from_adc).  Uncalibrated values are fine — the FOC
	 * cycle cost is effectively data-independent.
	 */
	float ia = ((float)buf[0] - FOC_FAKE_ADC_ZERO) * FOC_FAKE_ADC_SCALE;
	float ib = ((float)buf[1] - FOC_FAKE_ADC_ZERO) * FOC_FAKE_ADC_SCALE;

	float da, db, dc;

	foc_math_step(sin_e, cos_e, FOC_FAKE_VQ, FOC_FAKE_INV_VBUS, ia, ib, &da, &db, &dc);

	/* Real actuation: write the three duties to the eTMR shadow registers. */
	pwm_ytm32_update_3phase_isr(pwm_dev(),
				    (uint16_t)(da * (float)FOC_DUTY_MAX),
				    (uint16_t)(db * (float)FOC_DUTY_MAX),
				    (uint16_t)(dc * (float)FOC_DUTY_MAX));

	g_foc_da = da;
	g_foc_db = db;
	g_foc_dc = dc;
	g_foc_idx = (uint16_t)((idx + 1U) & (FOC_TAB_SIZE - 1U));
	g_foc_cnt_exit = ETMR0_REG->CNT;
	g_dma_cb_count++;
}

ZTEST(trigger_chain, test_stage8_foc_in_chain)
{
	/* Step 1: period geometry (same derivation as stage6). */
	uint32_t init_val     = ETMR0_REG->INIT;
	uint32_t mod_val      = ETMR0_REG->MOD;
	uint32_t period_ticks = mod_val - init_val + 1U;

	zassert_true(period_ticks > 0U, "invalid eTMR period");

	uint64_t etmr_clk_hz = 0U;
	int ret = pwm_get_cycles_per_sec(pwm_dev(), 0U, &etmr_clk_hz);

	zassert_equal(ret, 0, "pwm_get_cycles_per_sec failed: %d", ret);
	zassert_true(etmr_clk_hz > 0U, "eTMR counter clock is 0");

	uint32_t dwt_clk_hz = sys_clock_hw_cycles_per_sec();

	zassert_true(dwt_clk_hz > 0U, "DWT/core clock is 0");

	uint32_t period_us = (uint32_t)(((uint64_t)period_ticks * 1000000ULL
				       + etmr_clk_hz / 2U) / etmr_clk_hz);
	uint32_t period_dwt_cyc = (uint32_t)(((uint64_t)period_ticks * dwt_clk_hz
					     + etmr_clk_hz / 2U) / etmr_clk_hz);

	uint32_t trigger_ref;

#if ADC_HW_TRIG_SRC == YTM32_TMU_SRC_ETMR0_INIT_TRIG
	trigger_ref = init_val + 1U;
#elif ADC_HW_TRIG_SRC == YTM32_TMU_SRC_ETMR0_EXT_TRIG
	trigger_ref = ETMR0_REG->MID;
#else
	ztest_test_skip();
	return;
#endif
	/* Compute window: trigger -> current period's MOD (when shadow duties latch
	 * at the MOD→INIT transition).  Trigger fires at MID (half-period), so the
	 * deadline is MID→MOD = half the period.
	 */
	uint32_t deadline_ticks = period_ticks - trigger_ref;

	/* Step 2: build a fake rotor-angle sin/cos table over one electrical rev.
	 * Done in thread context so arm_sin_cos_f32 never runs in the hot path —
	 * production reads cached sin/cos, so the zl_cb only does a table read.
	 */
	for (uint32_t i = 0U; i < FOC_TAB_SIZE; i++) {
		float deg = (float)i * (360.0f / (float)FOC_TAB_SIZE) - 180.0f;

		arm_sin_cos_f32(deg, &g_foc_sin_tab[i], &g_foc_cos_tab[i]);
	}
	g_foc_idx = 0U;

	/* Step 3: start the hardware-triggered chain with FOC in the zl_cb. */
	zassert_equal(setup_channel(0), 0, "channel 0 setup failed");
	zassert_equal(setup_channel(1), 0, "channel 1 setup failed");

	struct adc_ytm32_dma_config cfg = {
		.channels   = DMA_CHANNELS,
		.trigger    = ADC_YTM32_DMA_TRIGGER_HARDWARE,
		.resolution = ADC_RES_12BIT,
		.buf        = g_latency_buf,
		.depth      = LATENCY_DEPTH,
		.zl_cb      = foc_zl_cb,          /* FOC runs here, in the ZLI ISR */
		.cb         = latency_notify_cb,  /* k_sem_give from normal context */
		.user_data  = NULL,
	};

	memset(g_latency_buf, 0, sizeof(g_latency_buf));
	k_sem_reset(&g_dma_sem);
	g_dma_cb_count = 0U;

	ytm32_dma_zli_timing_reset(8U);
	ret = adc_ytm32_dma_start(adc_dev(), &cfg);
	zassert_equal(ret, 0, "adc_ytm32_dma_start (foc) failed: %d", ret);
	print_adc_clock_truth("stage8");

	/* Capture live ADC timing registers while the converter is still configured.
	 * adc_ytm32_dma_stop() disables/resets the ADC path, so reading CFG1/SMP after
	 * stop would report reset/default values rather than the values measured here.
	 */
	uint32_t adc_func_hz = 0U;
	int clk_ret = adc_functional_clock_hz(&adc_func_hz);

	zassert_equal(clk_ret, 0, "clock_control_get_rate(adc0) failed: %d", clk_ret);
	zassert_true(adc_func_hz > 0U, "adc0 functional clock is 0");
	uint32_t adc_prs = ADC_CFG1_PRS_VALUE();
	uint32_t adc_smp = ADC_SMP_VALUE();
	uint32_t adc_fadc_hz = adc_func_hz / (adc_prs + 1U);
	uint32_t adc_sample_ns = (uint32_t)(((uint64_t)(adc_smp + 1U) * 1000000000ULL
					 + adc_fadc_hz / 2U) / adc_fadc_hz);
	uint32_t adc_seq_ns = adc_sequence_time_ns(adc_fadc_hz, DMA_CH_COUNT);

	/* Step 4: collect LATENCY_SAMPLES cycle counts + deadline outcomes. */
	uint32_t foc_min = UINT32_MAX, foc_max = 0U, foc_sum = 0U;  /* zl_cb (FOC)  */
	uint32_t tot_min = UINT32_MAX, tot_max = 0U, tot_sum = 0U;  /* full ZLI ISR */
	uint32_t adc_min = UINT32_MAX, adc_max = 0U, adc_sum = 0U;  /* ADC top-half */
	uint32_t notify_lat_max = 0U, notify_captured = 0U;        /* pend→notify ISR */
	uint32_t miss = 0U, worst_done = 0U;
	struct ytm32_dma_zli_timing_snapshot snap;

	for (uint32_t sample = 0U; sample < LATENCY_SAMPLES + FOC_WARMUP_SAMPLES; sample++) {
		ytm32_dma_zli_timing_reset(8U);
		drain_dma_sem();
		/* RAM-reload DMA: no resume — channel auto-restarts. */
		ret = k_sem_take(&g_dma_sem, K_MSEC(100));
		zassert_equal(ret, 0, "sample %u timed out", sample);

		ytm32_dma_zli_timing_snapshot(&snap);
		zassert_true(snap.valid, "sample %u: ZLI timing snapshot invalid", sample);

		if (sample < FOC_WARMUP_SAMPLES) {
			continue;
		}

		uint32_t d;

		d = snap.zl_cb_end - snap.zl_cb_begin;
		foc_min = MIN(foc_min, d);
		foc_max = MAX(foc_max, d);
		foc_sum += d;

		d = snap.irq_exit - snap.irq_entry;
		tot_min = MIN(tot_min, d);
		tot_max = MAX(tot_max, d);
		tot_sum += d;

		d = snap.adc_dma_cb_exit - snap.adc_dma_cb_entry;
		adc_min = MIN(adc_min, d);
		adc_max = MAX(adc_max, d);
		adc_sum += d;

		if (snap.notify_isr_entry > snap.nvic_pend_end) {
			d = snap.notify_isr_entry - snap.nvic_pend_end;
			notify_lat_max = MAX(notify_lat_max, d);
			notify_captured++;
		}

		/* Real deadline: ticks from trigger to PWM-write-done.  Use the entry
		 * counter to disambiguate wraparound: if the DMA/FOC callback entered
		 * before trigger_ref, it is already in the next PWM cycle relative to the
		 * trigger that produced this conversion.  In that case an exit_cnt greater
		 * than trigger_ref is still late-by-one-period, not a same-cycle result.
		 */
		uint32_t entry_cnt = g_foc_cnt_entry;
		uint32_t exit_cnt = g_foc_cnt_exit;
		bool wrapped_after_trigger = (entry_cnt < trigger_ref) ||
					  (exit_cnt < entry_cnt);
		uint32_t done_ticks = wrapped_after_trigger
			? (period_ticks - trigger_ref + exit_cnt)
			: (exit_cnt - trigger_ref);

		worst_done = MAX(worst_done, done_ticks);
		if (done_ticks > deadline_ticks) {
			miss++;
		}
	}

	adc_ytm32_dma_stop(adc_dev());

	/* Output sanity: SVPWM duties must be valid [0,1] (also catches NaN). */
	zassert_true(g_foc_da >= 0.0f && g_foc_da <= 1.0f, "da=%d/1000 out of range",
		     (int)(g_foc_da * 1000.0f));
	zassert_true(g_foc_db >= 0.0f && g_foc_db <= 1.0f, "db=%d/1000 out of range",
		     (int)(g_foc_db * 1000.0f));
	zassert_true(g_foc_dc >= 0.0f && g_foc_dc <= 1.0f, "dc=%d/1000 out of range",
		     (int)(g_foc_dc * 1000.0f));

	uint32_t foc_max_us = (uint32_t)(((uint64_t)foc_max * 1000000ULL
					+ dwt_clk_hz / 2U) / dwt_clk_hz);
	uint32_t tot_max_us = (uint32_t)(((uint64_t)tot_max * 1000000ULL
					+ dwt_clk_hz / 2U) / dwt_clk_hz);
	uint32_t window_us  = (uint32_t)(((uint64_t)deadline_ticks * 1000000ULL
					+ etmr_clk_hz / 2U) / etmr_clk_hz);
	/* Worst-case end-to-end: trigger → PWM-write-done, in µs. */
	uint32_t worst_done_us = (uint32_t)(((uint64_t)worst_done * 1000000ULL
					     + etmr_clk_hz / 2U) / etmr_clk_hz);

	TC_PRINT("stage8 FOC-in-chain (n=%u, warmup=%u), eTMR period=%u DWT cyc (%u µs):\n"
		 "  ADC: PRS=%u -> FADC=%u Hz, SMP=%u -> TSAMPLE=%u ns, "
		 "%u-ch seq≈%u ns\n"
		 "  FOC compute (zl_cb): min=%u  avg=%u  max=%u cyc  (max=%u µs)\n"
		 "  ADC top-half:        min=%u  avg=%u  max=%u cyc\n"
		 "  full ZLI ISR:        min=%u  avg=%u  max=%u cyc  (max=%u µs)\n"
		 "  half-period budget:  %u cyc (%u µs)\n",
		 LATENCY_SAMPLES, FOC_WARMUP_SAMPLES, period_dwt_cyc, period_us,
		 adc_prs, adc_fadc_hz, adc_smp, adc_sample_ns,
		 DMA_CH_COUNT, adc_seq_ns,
		 foc_min, foc_sum / LATENCY_SAMPLES, foc_max, foc_max_us,
		 adc_min, adc_sum / LATENCY_SAMPLES, adc_max,
		 tot_min, tot_sum / LATENCY_SAMPLES, tot_max, tot_max_us,
		 period_dwt_cyc / 2U, period_us / 2U);

	TC_PRINT("stage8 DEADLINE (trigger→ADC+FOC+PWM-write-done vs trigger→MOD):\n"
		 "  window=%u ticks (%u µs)  worst-done=%u ticks (%u µs)  "
		 "met=%u/%u  missed=%u/%u\n",
		 deadline_ticks, window_us, worst_done, worst_done_us,
		 LATENCY_SAMPLES - miss, LATENCY_SAMPLES, miss, LATENCY_SAMPLES);

	/* Full pipeline assertion: ADC sampling + conversion + FOC compute + PWM
	 * write must all complete before the next MOD reload (when duties latch).
	 * ADC timing is printed from live registers above (func clock via
	 * clock_control_get_rate(), FADC = func/(CFG1.PRS+1)); a miss means the
	 * ISR entry latency (ADC→DMA IRQ) was too large, OR FOC compute overran.
	 */
	zassert_equal(miss, 0U,
		      "full pipeline missed deadline %u/%u times — "
		      "worst=%u ticks (%u µs) vs window=%u ticks (%u µs); "
		      "ADC acq too slow or FOC+FIFO-exceeded budget",
		      miss, LATENCY_SAMPLES,
		      worst_done, worst_done_us, deadline_ticks, window_us);

	/* notify (normal-prio) ISR must follow the ZLI NVIC pend within one eTMR
	 * period; a chronically late notify path would otherwise stay hidden behind
	 * the 100 ms k_sem_take timeout and let the test "barely pass". */
	zassert_true(notify_captured >= LATENCY_SAMPLES / 2U,
		     "pend→notify ISR latency captured only %u/%u times — notify path "
		     "not exercised, assertion would be vacuous",
		     notify_captured, LATENCY_SAMPLES);
	zassert_true(notify_lat_max <= period_dwt_cyc,
		     "pend→notify ISR latency exceeded one eTMR period: max=%u cycles "
		     "> budget=%u cycles — notify callback chronically delayed",
		     notify_lat_max, period_dwt_cyc);

	/* DWT brackets are diagnostic only here.  The functional deadline is measured
	 * with eTMR CNT at the actual PWM write point above; occasional DWT outliers can
	 * come from first-use FPU/ZLI startup or snapshot races and must not turn a
	 * 9999/9999 deadline pass into a false failure.
	 */
}
