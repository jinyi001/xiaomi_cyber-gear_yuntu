/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include "foc_loop.h"
#include "angle_cache.h"
#include "svpwm.h"

#include <zephyr/drivers/pwm/pwm_ytm32_etmr.h>
#include "arm_math.h"  /* arm_sin_cos_f32, arm_inv_park_f32 */

static const struct device *g_pwm;
static volatile float g_vq;
static volatile float g_inv_vbus;
static volatile bool g_running;

void foc_compute_duty_q15(float mech_deg, float vq, float inv_vbus,
				  uint16_t *da_q15, uint16_t *db_q15,
				  uint16_t *dc_q15)
{
	float elec_deg = mech_deg * FOC_POLE_PAIRS;

	if (elec_deg >= 360.0f) {
		elec_deg -= (float)((int)(elec_deg / 360.0f)) * 360.0f;
	}

	float sin_val, cos_val;
	arm_sin_cos_f32(elec_deg, &sin_val, &cos_val);

	float Valpha, Vbeta;
	arm_inv_park_f32(0.0f, vq, &Valpha, &Vbeta, sin_val, cos_val);

	float da, db, dc;
	svpwm(Valpha, Vbeta, inv_vbus, &da, &db, &dc);

	*da_q15 = (uint16_t)(da * (float)FOC_DUTY_MAX);
	*db_q15 = (uint16_t)(db * (float)FOC_DUTY_MAX);
	*dc_q15 = (uint16_t)(dc * (float)FOC_DUTY_MAX);
}

/* Called from eTMR OVF ISR at carrier frequency (20 kHz). */
static void foc_isr(void *user_data)
{
	ARG_UNUSED(user_data);

	if (!g_running) {
		pwm_ytm32_update_3phase_isr(g_pwm, FOC_DUTY_MID, FOC_DUTY_MID, FOC_DUTY_MID);
		return;
	}

	uint16_t da_q15, db_q15, dc_q15;

	foc_compute_duty_q15(angle_cache_get_mech_deg(), g_vq, g_inv_vbus,
				     &da_q15, &db_q15, &dc_q15);

	pwm_ytm32_update_3phase_isr(g_pwm, da_q15, db_q15, dc_q15);
}

void foc_init(const struct device *pwm_dev, const struct device *enc_dev,
	      float vbus)
{
	g_pwm = pwm_dev;
	g_inv_vbus = 1.0f / vbus;
	g_vq = 0.0f;
	g_running = false;

	angle_cache_start(enc_dev);
	pwm_ytm32_register_ovf_cb(pwm_dev, foc_isr, NULL);
}

void foc_start(float vq)
{
	g_vq = vq;
	g_running = true;
}

void foc_stop(void)
{
	g_running = false;
}
