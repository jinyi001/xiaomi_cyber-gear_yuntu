/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Open-loop angle-feedforward FOC.
 *
 * Control path (runs in eTMR OVF ISR at carrier frequency):
 *   1. Read cached mechanical angle from AS5047P background thread
 *   2. Compute electrical angle = mech_angle × POLE_PAIRS
 *   3. arm_sin_cos_f32 → inverse Park (Vd=0, Vq=g_vq) → Vα, Vβ
 *   4. SVPWM → duty cycles → eTMR shadow registers
 */

#ifndef APP_FOC_FOC_LOOP_H_
#define APP_FOC_FOC_LOOP_H_

#include <stdint.h>
#include <zephyr/device.h>

/* ── Motor-specific constants — adjust to match your hardware ────────── */
#define FOC_POLE_PAIRS  4       /* electrical / mechanical ratio */
#define FOC_DUTY_MAX    0x8000U
#define FOC_DUTY_MID    (FOC_DUTY_MAX / 2U)

void foc_compute_duty_q15(float mech_deg, float vq, float inv_vbus,
				  uint16_t *da_q15, uint16_t *db_q15,
				  uint16_t *dc_q15);

/**
 * @brief Initialise FOC: register OVF callback on the PWM device.
 *
 * @param pwm_dev  eTMR0 PWM device (must be ready)
 * @param enc_dev  AS5047P sensor device (must be ready)
 * @param vbus     DC-link voltage in volts
 */
void foc_init(const struct device *pwm_dev, const struct device *enc_dev,
	      float vbus);

/**
 * @brief Start generating voltage.
 *
 * @param vq  Quadrature voltage in volts (controls torque / speed).
 *            Keep below Vbus / sqrt(3) ≈ 0.577 × Vbus.
 */
void foc_start(float vq);

/** @brief Stop output (all duties → 50 %, zero net voltage). */
void foc_stop(void);

#endif /* APP_FOC_FOC_LOOP_H_ */
