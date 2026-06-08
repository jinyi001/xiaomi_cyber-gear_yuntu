/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include "foc_loop.h"
#include "angle_cache.h"
#include "svpwm.h"

#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/adc/adc_ytm32.h>
#include <zephyr/drivers/pwm/pwm_ytm32_etmr.h>
#include "arm_math.h"  /* arm_sin_cos_f32, arm_clarke_f32, arm_park_f32, arm_inv_park_f32 */

/* ── Module state ─────────────────────────────────────────────────────── */

static const struct device *g_pwm;
static const struct device *g_adc;
static volatile float g_vq;
static volatile float g_inv_vbus;
static volatile bool  g_running;

static struct foc_motor_params g_motor;
static foc_current_fn          g_current_fn;
static void                   *g_current_ud;

/* Measured Id/Iq from last cycle; written in ISR, readable from thread. */
static volatile float g_id_meas;
static volatile float g_iq_meas;

/* ── ADC DMA buffer ───────────────────────────────────────────────────── */

#define FOC_ADC_CHANNELS  (BIT(0) | BIT(1))
#define FOC_ADC_CH_COUNT  2U
#define FOC_ADC_DMA_DEPTH 1U
#define FOC_ADC_RESOLUTION 12U

static uint16_t g_adc_dma_buf[FOC_ADC_CH_COUNT * FOC_ADC_DMA_DEPTH];

/* ── Built-in ADC current source ─────────────────────────────────────── */

bool foc_current_from_adc(float *ia, float *ib, void *user_data)
{
	ARG_UNUSED(user_data);
	/* g_adc_dma_buf is already written by DMA before this callback fires. */
	*ia = ((float)g_adc_dma_buf[0] - g_motor.adc_zero) * g_motor.adc_scale;
	*ib = ((float)g_adc_dma_buf[1] - g_motor.adc_zero) * g_motor.adc_scale;
	return true;
}

/* ── ISR helpers ─────────────────────────────────────────────────────── */

static inline void foc_update_pwm_from_sincos(float sin_e, float cos_e)
{
	float Valpha, Vbeta;

	arm_inv_park_f32(0.0f, g_vq, &Valpha, &Vbeta, sin_e, cos_e);

	float da, db, dc;

	svpwm(Valpha, Vbeta, g_inv_vbus, &da, &db, &dc);

	uint16_t da_q15 = (uint16_t)(da * (float)FOC_DUTY_MAX);
	uint16_t db_q15 = (uint16_t)(db * (float)FOC_DUTY_MAX);
	uint16_t dc_q15 = (uint16_t)(dc * (float)FOC_DUTY_MAX);

	pwm_ytm32_update_3phase_isr(g_pwm, da_q15, db_q15, dc_q15);
}

/* Runs in ADC DMA completion ISR, triggered by eTMR at carrier frequency. */
static void foc_adc_dma_cb(const struct device *dev, uint16_t *buf,
			    uint8_t ch_count, uint16_t depth, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(buf);
	ARG_UNUSED(ch_count);
	ARG_UNUSED(depth);
	ARG_UNUSED(user_data);

	if (!g_running) {
		pwm_ytm32_update_3phase_isr(g_pwm, FOC_DUTY_MID, FOC_DUTY_MID, FOC_DUTY_MID);
		return;
	}

	float sin_e, cos_e;

	angle_cache_get_sincos(&sin_e, &cos_e);

	/* Sample phase currents and transform to d/q frame. */
	if (g_current_fn != NULL) {
		float ia, ib;

		if (g_current_fn(&ia, &ib, g_current_ud)) {
			/* Clarke: 2-sensor variant, Ic = -Ia - Ib */
			float Ialpha, Ibeta;

			arm_clarke_f32(ia, ib, &Ialpha, &Ibeta);

			/* Park: αβ → dq using current electrical angle */
			float id, iq;

			arm_park_f32(Ialpha, Ibeta, &id, &iq, sin_e, cos_e);

			/* Store for thread-level telemetry / future PI controllers. */
			g_id_meas = id;
			g_iq_meas = iq;
		}
	}

	foc_update_pwm_from_sincos(sin_e, cos_e);
	angle_cache_trigger_read_isr();
}

/* Called from eTMR OVF ISR; zero-voltage hold until ADC DMA fires. */
static void foc_isr(void *user_data)
{
	ARG_UNUSED(user_data);

	if (!g_running) {
		pwm_ytm32_update_3phase_isr(g_pwm, FOC_DUTY_MID, FOC_DUTY_MID, FOC_DUTY_MID);
		angle_cache_trigger_read_isr();
	}
}

/* ── test / benchmark helper ─────────────────────────────────────────── */

/*
 * Pure-math FOC step (declared in foc_loop.h, for unit tests / timing
 * benchmarks only).  Mirrors the compute pipeline of foc_adc_dma_cb()
 * line-for-line — Clarke → Park → InvPark → SVPWM — minus the hardware
 * writes and the g_id_meas/g_iq_meas telemetry stores.  Keep in sync with
 * foc_adc_dma_cb() / foc_update_pwm_from_sincos() above.
 */
void foc_math_step(float sin_e, float cos_e,
		   float vq, float inv_vbus,
		   float ia, float ib,
		   float *out_da, float *out_db, float *out_dc)
{
	float Ialpha, Ibeta;

	arm_clarke_f32(ia, ib, &Ialpha, &Ibeta);

	float id, iq;

	arm_park_f32(Ialpha, Ibeta, &id, &iq, sin_e, cos_e);
	(void)id;
	(void)iq;

	float Valpha, Vbeta;

	arm_inv_park_f32(0.0f, vq, &Valpha, &Vbeta, sin_e, cos_e);

	svpwm(Valpha, Vbeta, inv_vbus, out_da, out_db, out_dc);
}

/* ── ADC channel setup ───────────────────────────────────────────────── */

static int foc_setup_adc_channel(uint8_t channel)
{
	const struct adc_channel_cfg cfg = {
		.gain             = ADC_GAIN_1,
		.reference        = ADC_REF_VDD_1,
		/* sampleTime=4 ticks.  With the board's 100 Ω + 1 nF current-sense
		 * filter, front-end settling is ~407 ns (τ=R·C=100 ns); the trigger_chain
		 * hardware test verifies that the YTM32 ADC driver now preserves explicit
		 * SMP values below the SDK default instead of clamping them back to 12.
		 */
		.acquisition_time = ADC_ACQ_TIME(ADC_ACQ_TIME_TICKS, 4),
		.channel_id       = channel,
		.differential     = 0,
	};

	return adc_channel_setup(g_adc, &cfg);
}

/* ── Public API ──────────────────────────────────────────────────────── */

void foc_init(const struct device *pwm_dev,
	      const struct device *enc_dev,
	      const struct device *adc_dev,
	      float vbus,
	      const struct foc_motor_params *motor,
	      foc_current_fn current_src,
	      void *current_ud)
{
	g_pwm        = pwm_dev;
	g_adc        = adc_dev;
	g_inv_vbus   = 1.0f / vbus;
	g_vq         = 0.0f;
	g_running    = false;
	g_motor      = *motor;
	g_current_fn = current_src;
	g_current_ud = current_ud;
	g_id_meas    = 0.0f;
	g_iq_meas    = 0.0f;

	angle_cache_init(enc_dev, motor->pole_pairs);
	pwm_ytm32_register_ovf_cb(pwm_dev, foc_isr, NULL);

	if (adc_dev != NULL) {
		(void)foc_setup_adc_channel(0U);
		(void)foc_setup_adc_channel(1U);

		const struct adc_ytm32_dma_config cfg = {
			.channels   = FOC_ADC_CHANNELS,
			.trigger    = ADC_YTM32_DMA_TRIGGER_HARDWARE,
			.resolution = FOC_ADC_RESOLUTION,
			.buf        = g_adc_dma_buf,
			.depth      = FOC_ADC_DMA_DEPTH,
			.cb         = foc_adc_dma_cb,
			.user_data  = NULL,
		};

		(void)adc_ytm32_dma_start(adc_dev, &cfg);
	}
}

void foc_start(float vq)
{
	g_vq     = vq;
	g_running = true;
}

void foc_stop(void)
{
	g_running = false;
}
