/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Open-loop angle-feedforward FOC.
 *
 * Control path (runs in ADC DMA completion ISR at carrier frequency):
 *   1. Read cached sin/cos of electrical angle from angle_cache
 *   2. Optionally sample phase currents via foc_current_fn → Clarke → Park → Id/Iq
 *   3. arm_inv_park_f32 (Vd=0, Vq=g_vq) → Vα, Vβ
 *   4. SVPWM → duty cycles → eTMR shadow registers
 */

#ifndef APP_FOC_FOC_LOOP_H_
#define APP_FOC_FOC_LOOP_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

/* ── PWM hardware constants — not motor-specific ─────────────────────── */
#define FOC_DUTY_MAX    0x8000U
#define FOC_DUTY_MID    (FOC_DUTY_MAX / 2U)

/**
 * Motor electrical and physical parameters.
 * Fill this struct once in main.c; it is passed to foc_init() and copied
 * internally, so the original can be const/static.
 */
struct foc_motor_params {
	uint8_t pole_pairs; /* electrical-to-mechanical ratio */
	float   Rs;         /* phase resistance, Ω */
	float   Ld;         /* d-axis inductance, H */
	float   Lq;         /* q-axis inductance, H */
	float   flux;       /* rotor flux linkage, Wb (= ke / pole_pairs) */
	float   i_rated;    /* rated phase current, A (peak) */
	/* ADC current-sensing calibration */
	float   adc_scale;  /* LSB → A: Vref / (2^res × R_shunt × amp_gain) */
	float   adc_zero;   /* ADC count at zero current, typically 2^(res−1) */
};

/**
 * Phase current source callback — called from ADC DMA completion ISR.
 *
 * Fills *ia and *ib with phase-A and phase-B currents in Amps.
 * Returns true when valid data is available, false to skip current feedback
 * for this cycle.
 *
 * For real hardware: pass foc_current_from_adc.
 * For simulation / open-loop testing: provide your own function returning
 * fixed or model-computed currents.
 */
typedef bool (*foc_current_fn)(float *ia, float *ib, void *user_data);

/**
 * Built-in current source that reads phase currents from the ADC DMA buffer.
 * Only meaningful when foc_init() was called with a valid adc_dev.
 */
bool foc_current_from_adc(float *ia, float *ib, void *user_data);

/**
 * @brief Initialise FOC.
 *
 * @param pwm_dev      eTMR0 PWM device (must be ready)
 * @param enc_dev      AS5047P sensor device (must be ready)
 * @param adc_dev      ADC device for current sensing; NULL to skip ADC setup
 * @param vbus         DC-link voltage in volts
 * @param motor        Motor parameters (copied internally)
 * @param current_src  Phase current source callback; NULL to run open-loop
 *                     without current feedback
 * @param current_ud   Opaque pointer forwarded to current_src
 */
void foc_init(const struct device *pwm_dev,
	      const struct device *enc_dev,
	      const struct device *adc_dev,
	      float vbus,
	      const struct foc_motor_params *motor,
	      foc_current_fn current_src,
	      void *current_ud);

/**
 * @brief Start generating voltage.
 *
 * @param vq  Quadrature voltage in volts (controls torque / speed).
 *            Keep below Vbus / sqrt(3) ≈ 0.577 × Vbus.
 */
void foc_start(float vq);

/** @brief Stop output (all duties → 50 %, zero net voltage). */
void foc_stop(void);

/**
 * @brief Pure-math FOC step — no hardware side effects.
 *
 * Runs Clarke → Park → InvPark → SVPWM on the supplied inputs and writes
 * the three duty cycles to the output pointers.  Intended for unit tests
 * and timing benchmarks only; production code uses foc_adc_dma_cb().
 *
 * @param sin_e, cos_e  Electrical angle (sin/cos)
 * @param vq            Quadrature voltage command (V)
 * @param inv_vbus      Reciprocal of DC-link voltage (1/V)
 * @param ia, ib        Phase-A and phase-B currents (A)
 * @param out_da/db/dc  Duty cycle outputs [0, 1]
 */
void foc_math_step(float sin_e, float cos_e,
		   float vq, float inv_vbus,
		   float ia, float ib,
		   float *out_da, float *out_db, float *out_dc);

#endif /* APP_FOC_FOC_LOOP_H_ */
