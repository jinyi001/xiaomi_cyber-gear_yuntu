/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Space-vector PWM via min-max injection (equivalent to full SVM,
 * no sector lookup required).
 *
 * Inputs:  Valpha, Vbeta — stator-frame voltages (volts)
 *          inv_vbus      — 1 / DC-link voltage (pre-computed to avoid ISR division)
 * Outputs: da, db, dc    — phase duty cycles in [0.0, 1.0]
 *                          0.0 = always low, 0.5 = zero net, 1.0 = always high
 */

#ifndef APP_FOC_SVPWM_H_
#define APP_FOC_SVPWM_H_

static inline void svpwm(float Valpha, float Vbeta, float inv_vbus,
			  float *da, float *db, float *dc)
{
	/* Inverse Clarke: αβ → three-phase natural voltages */
	float Va =  Valpha;
	float Vb = -0.5f * Valpha + 0.8660254f * Vbeta;
	float Vc = -0.5f * Valpha - 0.8660254f * Vbeta;

	/* Min-max zero-sequence injection centres the three voltages */
	float vmax = (Va > Vb) ? ((Va > Vc) ? Va : Vc) : ((Vb > Vc) ? Vb : Vc);
	float vmin = (Va < Vb) ? ((Va < Vc) ? Va : Vc) : ((Vb < Vc) ? Vb : Vc);
	float offset = -0.5f * (vmax + vmin);

	/* Scale to [0, 1] duty; clamp to guard against numerical overshoot */
	float a = (Va + offset) * inv_vbus + 0.5f;
	float b = (Vb + offset) * inv_vbus + 0.5f;
	float c = (Vc + offset) * inv_vbus + 0.5f;

	*da = (a < 0.0f) ? 0.0f : ((a > 1.0f) ? 1.0f : a);
	*db = (b < 0.0f) ? 0.0f : ((b > 1.0f) ? 1.0f : b);
	*dc = (c < 0.0f) ? 0.0f : ((c > 1.0f) ? 1.0f : c);
}

#endif /* APP_FOC_SVPWM_H_ */
