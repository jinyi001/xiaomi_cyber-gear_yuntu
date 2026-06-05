/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * FOC math tests — no hardware required.
 * Verifies SVPWM and inverse-Park using known analytical results.
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/toolchain.h>
#include "arm_math.h"
#include "../../src/foc/foc_loop.h"
#include "../../src/foc/svpwm.h"

#define VBUS         24.0f
#define VQ           12.0f     /* Vq = Vbus/2, well within linear range */
#define INV_VBUS     (1.0f / VBUS)
#define FOC_POLE_PAIRS 4U      /* test fixture: 4-pole-pair motor */
#define FOC_BENCH_SAMPLES 256U
#define FOC_CURRENT_LOOP_BUDGET_US 50U  /* 20 kHz carrier / current-loop period */
#define EPS     1e-4f          /* float tolerance */

static volatile uint16_t g_foc_bench_sink;

static inline bool near(float a, float b)
{
	float d = a - b;

	return d > -EPS && d < EPS;
}

ZTEST_SUITE(foc_math, NULL, NULL, NULL, NULL, NULL);

/* ── SVPWM ────────────────────────────────────────────────────────────── */

ZTEST(foc_math, test_svpwm_zero_input)
{
	float da, db, dc;

	svpwm(0.0f, 0.0f, INV_VBUS, &da, &db, &dc);

	zassert_true(near(da, 0.5f), "da=%f expect 0.5", (double)da);
	zassert_true(near(db, 0.5f), "db=%f expect 0.5", (double)db);
	zassert_true(near(dc, 0.5f), "dc=%f expect 0.5", (double)dc);
}

/*
 * θ=0°: inv_park(Vd=0, Vq) → Vα=0, Vβ=Vq
 * svpwm(0, Vq, inv_vbus):
 *   Va=0, Vb=0.866·Vq, Vc=-0.866·Vq, offset=0
 *   da=0.5, db=0.866·Vq/Vbus+0.5, dc=-0.866·Vq/Vbus+0.5
 */
ZTEST(foc_math, test_svpwm_angle_0deg)
{
	float sin_v, cos_v, va, vb, da, db, dc;

	arm_sin_cos_f32(0.0f, &sin_v, &cos_v);
	arm_inv_park_f32(0.0f, VQ, &va, &vb, sin_v, cos_v);
	svpwm(va, vb, INV_VBUS, &da, &db, &dc);

	float expected_da = 0.5f;
	float expected_db = 0.8660254f * VQ * INV_VBUS + 0.5f;
	float expected_dc = -0.8660254f * VQ * INV_VBUS + 0.5f;

	zassert_true(near(da, expected_da), "da=%f expect %f", (double)da, (double)expected_da);
	zassert_true(near(db, expected_db), "db=%f expect %f", (double)db, (double)expected_db);
	zassert_true(near(dc, expected_dc), "dc=%f expect %f", (double)dc, (double)expected_dc);

	/* All duties in [0,1] */
	zassert_true(da >= 0.0f && da <= 1.0f, "da out of range");
	zassert_true(db >= 0.0f && db <= 1.0f, "db out of range");
	zassert_true(dc >= 0.0f && dc <= 1.0f, "dc out of range");
}

/*
 * Rotating θ by 120° cyclically permutes the three duty values.
 * At 0°:   (da, db, dc) = (A, B, C)
 * At 120°: (da, db, dc) = (C, A, B)
 * At 240°: (da, db, dc) = (B, C, A)
 */
ZTEST(foc_math, test_svpwm_120deg_cyclic_symmetry)
{
	float duty[3][3]; /* [angle_idx][phase] */
	const float angles_deg[] = {0.0f, 120.0f, 240.0f};

	for (int i = 0; i < 3; i++) {
		float s, c, va, vb;

		arm_sin_cos_f32(angles_deg[i], &s, &c);
		arm_inv_park_f32(0.0f, VQ, &va, &vb, s, c);
		svpwm(va, vb, INV_VBUS, &duty[i][0], &duty[i][1], &duty[i][2]);
	}

	/* duty[1] should be a cyclic left-rotation of duty[0] */
	zassert_true(near(duty[1][0], duty[0][2]), "120° rotation A→C");
	zassert_true(near(duty[1][1], duty[0][0]), "120° rotation B→A");
	zassert_true(near(duty[1][2], duty[0][1]), "120° rotation C→B");

	/* duty[2] should be another rotation */
	zassert_true(near(duty[2][0], duty[0][1]), "240° rotation A→B");
	zassert_true(near(duty[2][1], duty[0][2]), "240° rotation B→C");
	zassert_true(near(duty[2][2], duty[0][0]), "240° rotation C→A");
}

/* All duties must remain in [0, 1] across the full electrical cycle. */
ZTEST(foc_math, test_svpwm_duty_clamped_full_circle)
{
	for (int deg = 0; deg < 360; deg += 5) {
		float s, c, va, vb, da, db, dc;

		arm_sin_cos_f32((float)deg, &s, &c);
		arm_inv_park_f32(0.0f, VQ, &va, &vb, s, c);
		svpwm(va, vb, INV_VBUS, &da, &db, &dc);

		zassert_true(da >= 0.0f && da <= 1.0f, "da OOB at %d°", deg);
		zassert_true(db >= 0.0f && db <= 1.0f, "db OOB at %d°", deg);
		zassert_true(dc >= 0.0f && dc <= 1.0f, "dc OOB at %d°", deg);
	}
}

/* Over-modulation: clamp must prevent exceeding [0, 1]. */
ZTEST(foc_math, test_svpwm_overmodulation_clamped)
{
	float da, db, dc;

	/* Vq = Vbus (way above linear) */
	float va, vb;

	arm_inv_park_f32(0.0f, VBUS, &va, &vb, 0.0f, 1.0f); /* θ=0° */
	svpwm(va, vb, INV_VBUS, &da, &db, &dc);

	zassert_true(da >= 0.0f && da <= 1.0f, "da=%f clamped", (double)da);
	zassert_true(db >= 0.0f && db <= 1.0f, "db=%f clamped", (double)db);
	zassert_true(dc >= 0.0f && dc <= 1.0f, "dc=%f clamped", (double)dc);
}

/* ── FOC loop duty calculation ─────────────────────────────────────────── */

/*
 * Test helper — previously a public FOC API, now inlined into foc_loop.c.
 * Replicates: elec_angle → inv-Park(Vd=0,Vq) → SVPWM → Q15 duties.
 */
static void __noinline foc_compute_duty_q15(float mech_deg, float vq, float inv_vbus,
				  uint16_t *da, uint16_t *db, uint16_t *dc)
{
	float elec_deg = mech_deg * (float)FOC_POLE_PAIRS;

	while (elec_deg >= 360.0f) {
		elec_deg -= 360.0f;
	}

	float sin_e, cos_e;

	arm_sin_cos_f32(elec_deg, &sin_e, &cos_e);

	float Valpha, Vbeta;

	arm_inv_park_f32(0.0f, vq, &Valpha, &Vbeta, sin_e, cos_e);

	float da_f, db_f, dc_f;

	svpwm(Valpha, Vbeta, inv_vbus, &da_f, &db_f, &dc_f);

	*da = (uint16_t)(da_f * (float)FOC_DUTY_MAX);
	*db = (uint16_t)(db_f * (float)FOC_DUTY_MAX);
	*dc = (uint16_t)(dc_f * (float)FOC_DUTY_MAX);
}

static void __noinline foc_current_loop_math_q15(float ia, float ib,
						  float sin_e, float cos_e,
						  float vq, float inv_vbus,
						  float *id, float *iq,
						  uint16_t *da, uint16_t *db, uint16_t *dc)
{
	float Ialpha, Ibeta;

	arm_clarke_f32(ia, ib, &Ialpha, &Ibeta);
	arm_park_f32(Ialpha, Ibeta, id, iq, sin_e, cos_e);

	float Valpha, Vbeta;

	arm_inv_park_f32(0.0f, vq, &Valpha, &Vbeta, sin_e, cos_e);

	float da_f, db_f, dc_f;

	svpwm(Valpha, Vbeta, inv_vbus, &da_f, &db_f, &dc_f);

	*da = (uint16_t)(da_f * (float)FOC_DUTY_MAX);
	*db = (uint16_t)(db_f * (float)FOC_DUTY_MAX);
	*dc = (uint16_t)(dc_f * (float)FOC_DUTY_MAX);
}

ZTEST(foc_math, test_foc_compute_zero_vq_mid_duty)
{
	uint16_t da, db, dc;

	foc_compute_duty_q15(123.0f, 0.0f, INV_VBUS, &da, &db, &dc);

	zassert_equal(da, FOC_DUTY_MID, "da=%u expect mid", da);
	zassert_equal(db, FOC_DUTY_MID, "db=%u expect mid", db);
	zassert_equal(dc, FOC_DUTY_MID, "dc=%u expect mid", dc);
}

ZTEST(foc_math, test_foc_compute_nominal_duty_in_range)
{
	uint16_t da, db, dc;

	foc_compute_duty_q15(0.0f, VQ, INV_VBUS, &da, &db, &dc);

	zassert_true(da <= FOC_DUTY_MAX, "da out of range: %u", da);
	zassert_true(db <= FOC_DUTY_MAX, "db out of range: %u", db);
	zassert_true(dc <= FOC_DUTY_MAX, "dc out of range: %u", dc);
	zassert_true(da != db || db != dc, "nominal Vq should not produce equal duties");
}

ZTEST(foc_math, test_foc_compute_electrical_angle_wrap)
{
	uint16_t da0, db0, dc0;
	uint16_t da1, db1, dc1;

	foc_compute_duty_q15(0.0f, VQ, INV_VBUS, &da0, &db0, &dc0);
	foc_compute_duty_q15(360.0f / FOC_POLE_PAIRS, VQ, INV_VBUS,
			       &da1, &db1, &dc1);

	zassert_equal(da0, da1, "da changed across one electrical turn");
	zassert_equal(db0, db1, "db changed across one electrical turn");
	zassert_equal(dc0, dc1, "dc changed across one electrical turn");
}

ZTEST(foc_math, test_foc_voltage_duty_timing_budget)
{
	uint16_t da, db, dc;
	uint32_t min_cycles = UINT32_MAX;
	uint32_t max_cycles = 0U;
	uint64_t total_cycles = 0U;

	/* Warm FPU/CMSIS paths once before sampling. */
	foc_compute_duty_q15(0.0f, VQ, INV_VBUS, &da, &db, &dc);

	for (uint32_t i = 0U; i < FOC_BENCH_SAMPLES; i++) {
		float mech_deg = (float)((i * 17U) % 360U);
		uint32_t t0 = k_cycle_get_32();

		foc_compute_duty_q15(mech_deg, VQ, INV_VBUS, &da, &db, &dc);

		uint32_t elapsed_cycles = k_cycle_get_32() - t0;

		if (elapsed_cycles < min_cycles) {
			min_cycles = elapsed_cycles;
		}
		if (elapsed_cycles > max_cycles) {
			max_cycles = elapsed_cycles;
		}
		total_cycles += elapsed_cycles;
		g_foc_bench_sink ^= da ^ db ^ dc;
	}

	uint32_t avg_cycles = (uint32_t)(total_cycles / FOC_BENCH_SAMPLES);
	uint32_t avg_ns = (uint32_t)(k_cyc_to_ns_near64(total_cycles) / FOC_BENCH_SAMPLES);
	uint32_t min_ns = k_cyc_to_ns_near32(min_cycles);
	uint32_t max_ns = k_cyc_to_ns_near32(max_cycles);

	uint32_t max_us = (uint32_t)k_cyc_to_us_near32(max_cycles);
	const char *status = max_us < FOC_CURRENT_LOOP_BUDGET_US ? "OK" : "OVER_BUDGET";

	TC_PRINT("foc_math: voltage_duty %u samples avg=%u cycles/%u ns min=%u cycles/%u ns max=%u cycles/%u ns/%u us (20kHz budget=%u us %s)\n",
		 FOC_BENCH_SAMPLES, avg_cycles, avg_ns, min_cycles, min_ns,
		 max_cycles, max_ns, max_us, FOC_CURRENT_LOOP_BUDGET_US, status);
}

ZTEST(foc_math, test_foc_current_loop_timing_budget)
{
	uint16_t da, db, dc;
	float id, iq;
	uint32_t min_cycles = UINT32_MAX;
	uint32_t max_cycles = 0U;
	uint64_t total_cycles = 0U;

	/* Measure the future current-loop math hot path using cached sin/cos. */
	foc_current_loop_math_q15(1.0f, -0.5f, 0.0f, 1.0f, VQ, INV_VBUS,
					&id, &iq, &da, &db, &dc);

	for (uint32_t i = 0U; i < FOC_BENCH_SAMPLES; i++) {
		float sin_e, cos_e;
		float ia = 1.0f + (float)(i % 7U) * 0.125f;
		float ib = -0.5f + (float)(i % 5U) * 0.125f;

		arm_sin_cos_f32((float)((i * 17U) % 360U), &sin_e, &cos_e);

		uint32_t t0 = k_cycle_get_32();

		foc_current_loop_math_q15(ia, ib, sin_e, cos_e, VQ, INV_VBUS,
					  &id, &iq, &da, &db, &dc);

		uint32_t elapsed_cycles = k_cycle_get_32() - t0;

		if (elapsed_cycles < min_cycles) {
			min_cycles = elapsed_cycles;
		}
		if (elapsed_cycles > max_cycles) {
			max_cycles = elapsed_cycles;
		}
		total_cycles += elapsed_cycles;
		g_foc_bench_sink ^= da ^ db ^ dc ^ (uint16_t)(id * 128.0f) ^ (uint16_t)(iq * 128.0f);
	}

	uint32_t avg_cycles = (uint32_t)(total_cycles / FOC_BENCH_SAMPLES);
	uint32_t avg_ns = (uint32_t)(k_cyc_to_ns_near64(total_cycles) / FOC_BENCH_SAMPLES);
	uint32_t min_ns = k_cyc_to_ns_near32(min_cycles);
	uint32_t max_ns = k_cyc_to_ns_near32(max_cycles);
	uint32_t max_us = (uint32_t)k_cyc_to_us_near32(max_cycles);
	const char *status = max_us < FOC_CURRENT_LOOP_BUDGET_US ? "OK" : "OVER_BUDGET";

	TC_PRINT("foc_math: current_loop_math %u samples avg=%u cycles/%u ns min=%u cycles/%u ns max=%u cycles/%u ns/%u us (20kHz budget=%u us %s)\n",
		 FOC_BENCH_SAMPLES, avg_cycles, avg_ns, min_cycles, min_ns,
		 max_cycles, max_ns, max_us, FOC_CURRENT_LOOP_BUDGET_US, status);
}

ZTEST(foc_math, test_foc_compute_overmodulation_clamped)
{
	uint16_t da, db, dc;

	foc_compute_duty_q15(0.0f, VBUS, INV_VBUS, &da, &db, &dc);

	zassert_true(da <= FOC_DUTY_MAX, "da out of range: %u", da);
	zassert_true(db <= FOC_DUTY_MAX, "db out of range: %u", db);
	zassert_true(dc <= FOC_DUTY_MAX, "dc out of range: %u", dc);
}

/* ── Inverse Park (consistency check) ────────────────────────────────── */

ZTEST(foc_math, test_inv_park_at_0deg)
{
	float va, vb, s, c;

	arm_sin_cos_f32(0.0f, &s, &c);   /* sin=0, cos=1 */
	arm_inv_park_f32(0.0f, VQ, &va, &vb, s, c);

	zassert_true(near(va, 0.0f), "Valpha=%f expect 0", (double)va);
	zassert_true(near(vb, VQ),   "Vbeta=%f expect %f", (double)vb, (double)VQ);
}

ZTEST(foc_math, test_inv_park_at_90deg)
{
	float va, vb, s, c;

	arm_sin_cos_f32(90.0f, &s, &c);  /* sin=1, cos=0 */
	arm_inv_park_f32(0.0f, VQ, &va, &vb, s, c);

	zassert_true(near(va, -VQ),  "Valpha=%f expect %f", (double)va, (double)(-VQ));
	zassert_true(near(vb, 0.0f), "Vbeta=%f expect 0", (double)vb);
}

/* magnitude |Vα + jVβ| = Vq at all angles */
ZTEST(foc_math, test_inv_park_magnitude_constant)
{
	for (int deg = 0; deg < 360; deg += 10) {
		float s, c, va, vb;

		arm_sin_cos_f32((float)deg, &s, &c);
		arm_inv_park_f32(0.0f, VQ, &va, &vb, s, c);
		float mag = sqrtf(va * va + vb * vb);

		zassert_true(near(mag, VQ), "|V|=%f expect %f at %d°",
			     (double)mag, (double)VQ, deg);
	}
}
