/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Open-loop rotation pipeline tests — two suites in one file.
 *
 * Suite foc_openloop  — pure math, no hardware.
 *   Sweeps a simulated electrical angle through 0→360° and verifies the
 *   combined inv_park + SVPWM pipeline produces a balanced, continuous
 *   rotating field with correct direction behaviour.
 *
 * Suite foc_openloop_hw  — hardware smoke tests (PWM + encoder, no gate driver).
 *   Verifies foc_init / foc_start / foc_stop integrate correctly on the board.
 *   The last test additionally guards on the gate driver and verifies encoder
 *   movement; it is SKIPPED automatically when the gate driver is absent.
 *
 * AI integration design:
 *   The hardware rotation test emits structured RTT telemetry:
 *     foc_openloop_hw: t=%ums angle=%.1f
 *   ytm-test / ytm-debug can parse these lines to verify rotation direction,
 *   angular rate, and stall detection without hardcoded thresholds.
 *   Future: AI could issue GDB commands mid-test to ramp Vq or reverse direction.
 *
 * Run:
 *   ai/run_tests.sh --suite foc_openloop    --timeout 60 --jlink-script ai/jlink_hw_reset.jlink
 *   ai/run_tests.sh --suite foc_openloop_hw --timeout 60 --jlink-script ai/jlink_hw_reset.jlink
 */

#include <math.h>

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm/pwm_ytm32_etmr.h>

#include "arm_math.h"
#include "foc/angle_cache.h"
#include "../../src/foc/foc_loop.h"
#include "../../src/foc/svpwm.h"

/* ── Constants ─────────────────────────────────────────────────────────── */

#define VBUS            24.0f
#define INV_VBUS        (1.0f / VBUS)
#define VQ_NOM           8.0f   /* well within linear modulation range */
#define VQ_HW            2.0f   /* low Vq for hardware tests (safe open-loop) */
#define POLE_PAIRS_TEST  4U
#define EPS             1e-4f
#define DUTY_STEP_MAX   0.02f   /* max allowed duty change per 1° step */

#define PWM_NODE  DT_ALIAS(motor_pwm)
#define ENC_NODE  DT_ALIAS(encoder0)
#define GD_NODE   DT_ALIAS(gate_driver0)

/* ── Shared helper ─────────────────────────────────────────────────────── */

/*
 * Compute float duties from a mechanical angle and signed Vq.
 * pole_pairs is explicit so the periodicity test can vary it.
 */
static void compute_duties(float mech_deg, uint8_t pole_pairs, float vq,
			    float *da, float *db, float *dc)
{
	float elec_deg = mech_deg * (float)pole_pairs;

	while (elec_deg >= 360.0f) {
		elec_deg -= 360.0f;
	}
	while (elec_deg < 0.0f) {
		elec_deg += 360.0f;
	}

	float s, c;

	arm_sin_cos_f32(elec_deg, &s, &c);

	float va, vb;

	arm_inv_park_f32(0.0f, vq, &va, &vb, s, c);
	svpwm(va, vb, INV_VBUS, da, db, dc);
}

static inline float fmaxf3(float a, float b, float c)
{
	float m = a > b ? a : b;
	return m > c ? m : c;
}

static inline float fminf3(float a, float b, float c)
{
	float m = a < b ? a : b;
	return m < c ? m : c;
}

static inline bool near(float a, float b)
{
	float d = a - b;
	return d > -EPS && d < EPS;
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Suite 1: foc_openloop  — pure math, no hardware
 * ═══════════════════════════════════════════════════════════════════════════ */

ZTEST_SUITE(foc_openloop, NULL, NULL, NULL, NULL, NULL);

/*
 * SVPWM min-max invariant: max_duty + min_duty = 1.0 at every electrical angle.
 *
 * Derivation: offset = -0.5*(vmax+vmin) → max_duty + min_duty
 *   = (vmax + vmin + 2*offset)/Vbus + 1.0 = 0 + 1.0 = 1.0  (exact in analysis).
 *
 * This invariant is independent of Vq magnitude, pole_pairs, or sector — a bug
 * in the min-max injection (wrong sign, wrong axis) breaks it immediately.
 */
ZTEST(foc_openloop, test_svpwm_minmax_sum_invariant)
{
	for (int deg = 0; deg < 360; deg++) {
		float da, db, dc;

		compute_duties((float)deg, POLE_PAIRS_TEST, VQ_NOM, &da, &db, &dc);

		float hi = fmaxf3(da, db, dc);
		float lo = fminf3(da, db, dc);

		zassert_true(near(hi + lo, 1.0f),
			     "max+min=%f at mech %d° (expect 1.0)",
			     (double)(hi + lo), deg);
	}
}

/*
 * All three duties stay in [0, 1] even near the overmodulation boundary.
 * Tested at 1.5×VQ_NOM to probe the SVPWM clamp path.
 */
ZTEST(foc_openloop, test_all_duties_bounded_near_overmod)
{
	float vq_high = VQ_NOM * 1.5f;

	for (int deg = 0; deg < 360; deg++) {
		float da, db, dc;

		compute_duties((float)deg, POLE_PAIRS_TEST, vq_high, &da, &db, &dc);

		zassert_true(da >= 0.0f && da <= 1.0f,
			     "da=%f out of [0,1] at %d°", (double)da, deg);
		zassert_true(db >= 0.0f && db <= 1.0f,
			     "db=%f out of [0,1] at %d°", (double)db, deg);
		zassert_true(dc >= 0.0f && dc <= 1.0f,
			     "dc=%f out of [0,1] at %d°", (double)dc, deg);
	}
}

/*
 * Reversing Vq reverses the rotation direction.
 *
 * At θ_elec = 90° (sin=1, cos=0):
 *   +Vq → Vα = -Vq, Va < Vb = Vc  →  phase A has MINIMUM duty
 *   -Vq → Vα = +Vq, Va > Vb = Vc  →  phase A has MAXIMUM duty
 *
 * This tests the sign convention through the full inv_park → SVPWM chain.
 */
ZTEST(foc_openloop, test_direction_reversal_at_elec_90deg)
{
	/* θ_mech that produces θ_elec = 90° */
	float mech = 90.0f / (float)POLE_PAIRS_TEST;
	float da_p, db_p, dc_p;
	float da_n, db_n, dc_n;

	compute_duties(mech, POLE_PAIRS_TEST,  VQ_NOM, &da_p, &db_p, &dc_p);
	compute_duties(mech, POLE_PAIRS_TEST, -VQ_NOM, &da_n, &db_n, &dc_n);

	/* +Vq: phase A is minimum */
	zassert_true(da_p < db_p && da_p < dc_p,
		     "+Vq at θ_elec=90°: A should be min — da=%f db=%f dc=%f",
		     (double)da_p, (double)db_p, (double)dc_p);

	/* −Vq: phase A is maximum */
	zassert_true(da_n > db_n && da_n > dc_n,
		     "-Vq at θ_elec=90°: A should be max — da=%f db=%f dc=%f",
		     (double)da_n, (double)db_n, (double)dc_n);

	/* Max duty amplitude is the same for both directions */
	float hi_p = fmaxf3(da_p, db_p, dc_p);
	float hi_n = fmaxf3(da_n, db_n, dc_n);

	zassert_true(near(hi_p, hi_n),
		     "max duty differs between +/-Vq: %f vs %f",
		     (double)hi_p, (double)hi_n);
}

/*
 * No sudden duty jumps at the six sector boundaries per electrical revolution.
 *
 * SVPWM is C0-continuous everywhere; the min-max offset switches smoothly.
 * With 1° mech steps and pole_pairs=4 the max duty derivative is
 *   VQ_NOM/VBUS × π/180 ≈ 0.006 per step.
 * DUTY_STEP_MAX = 0.02 gives 3× headroom against rounding effects.
 */
ZTEST(foc_openloop, test_no_discontinuities_at_sector_edges)
{
	float prev_a, prev_b, prev_c;

	compute_duties(0.0f, POLE_PAIRS_TEST, VQ_NOM, &prev_a, &prev_b, &prev_c);

	for (int deg = 1; deg <= 360; deg++) {
		float da, db, dc;

		compute_duties((float)deg, POLE_PAIRS_TEST, VQ_NOM, &da, &db, &dc);

		float diff_a = fabsf(da - prev_a);
		float diff_b = fabsf(db - prev_b);
		float diff_c = fabsf(dc - prev_c);

		zassert_true(diff_a <= DUTY_STEP_MAX,
			     "phase A jump at %d°: delta=%f (max %f)",
			     deg, (double)diff_a, (double)DUTY_STEP_MAX);
		zassert_true(diff_b <= DUTY_STEP_MAX,
			     "phase B jump at %d°: delta=%f (max %f)",
			     deg, (double)diff_b, (double)DUTY_STEP_MAX);
		zassert_true(diff_c <= DUTY_STEP_MAX,
			     "phase C jump at %d°: delta=%f (max %f)",
			     deg, (double)diff_c, (double)DUTY_STEP_MAX);

		prev_a = da;
		prev_b = db;
		prev_c = dc;
	}
}

/*
 * Each phase leads the rotating field for an equal arc of ~120°.
 *
 * Counts how many of the 360 mech steps (= 4 full electrical revolutions)
 * each phase holds the maximum duty.  With 3 balanced phases each should
 * dominate ≈ 120 steps; allow ±40 for sector-boundary ties.
 */
ZTEST(foc_openloop, test_each_phase_leads_equal_arc)
{
	uint32_t cnt[3] = {0U, 0U, 0U};

	for (int deg = 0; deg < 360; deg++) {
		float da, db, dc;

		compute_duties((float)deg, POLE_PAIRS_TEST, VQ_NOM, &da, &db, &dc);

		float hi = fmaxf3(da, db, dc);

		if (da >= hi - EPS) {
			cnt[0]++;
		}
		if (db >= hi - EPS) {
			cnt[1]++;
		}
		if (dc >= hi - EPS) {
			cnt[2]++;
		}
	}

	zassert_true(cnt[0] >= 80U && cnt[0] <= 160U,
		     "phase A leads %u/360 steps (expect ~120)", cnt[0]);
	zassert_true(cnt[1] >= 80U && cnt[1] <= 160U,
		     "phase B leads %u/360 steps (expect ~120)", cnt[1]);
	zassert_true(cnt[2] >= 80U && cnt[2] <= 160U,
		     "phase C leads %u/360 steps (expect ~120)", cnt[2]);

	TC_PRINT("foc_openloop: phase lead counts A=%u B=%u C=%u (total=%u)\n",
		 cnt[0], cnt[1], cnt[2], cnt[0] + cnt[1] + cnt[2]);
}

/* ═══════════════════════════════════════════════════════════════════════════
 * Suite 2: foc_openloop_hw  — hardware smoke tests (PWM + encoder)
 *
 * No gate driver needed for tests 1 and 2.
 * Test 3 guards on gate_driver readiness and is SKIPPED when absent.
 * ═══════════════════════════════════════════════════════════════════════════ */

static const struct foc_motor_params k_test_motor = {
	.pole_pairs = POLE_PAIRS_TEST,
	.Rs         = 0.5f,
	.Ld         = 200e-6f,
	.Lq         = 200e-6f,
	.flux       = 0.01f,
	.i_rated    = 5.0f,
	.adc_scale  = 1.0f,
	.adc_zero   = 2048.0f,
};

static void *openloop_hw_setup(void)
{
	const struct device *pwm = DEVICE_DT_GET(PWM_NODE);
	const struct device *enc = DEVICE_DT_GET(ENC_NODE);

	zassume_true(device_is_ready(pwm), "motor-pwm not ready");
	zassume_true(device_is_ready(enc), "encoder not ready");

	foc_init(pwm, enc, NULL, VBUS, &k_test_motor, NULL, NULL);
	return NULL;
}

static void openloop_hw_after(void *fixture)
{
	ARG_UNUSED(fixture);
	foc_stop();
}

ZTEST_SUITE(foc_openloop_hw, NULL, openloop_hw_setup, NULL, openloop_hw_after, NULL);

/*
 * After foc_init the angle cache is primed with a real hardware read.
 * Verify the value is in the valid mechanical angle range.
 */
ZTEST(foc_openloop_hw, test_angle_cache_valid_after_init)
{
	float deg = angle_cache_get_mech_deg();

	zassert_true(deg >= 0.0f && deg < 360.0f,
		     "angle after foc_init = %f (expect [0, 360))", (double)deg);
	TC_PRINT("foc_openloop_hw: initial angle = %.1f deg\n", (double)deg);
}

/*
 * foc_start / foc_stop cycle: no crash, angle cache keeps updating.
 *
 * After start the OVF ISR runs at ~20 kHz, calling angle_cache_trigger_read_isr
 * each cycle.  After 100 ms the async SPI reads have completed many times;
 * the cached angle must still be valid.  foc_stop() returns duties to 50%.
 */
ZTEST(foc_openloop_hw, test_start_stop_no_crash)
{
	foc_start(VQ_HW);

	k_msleep(100);

	float deg_mid = angle_cache_get_mech_deg();

	zassert_true(deg_mid >= 0.0f && deg_mid < 360.0f,
		     "angle during foc_start = %f (expect [0, 360))", (double)deg_mid);

	foc_stop();

	k_msleep(20);

	float deg_after = angle_cache_get_mech_deg();

	zassert_true(deg_after >= 0.0f && deg_after < 360.0f,
		     "angle after foc_stop = %f (expect [0, 360))", (double)deg_after);

	TC_PRINT("foc_openloop_hw: angle during=%f after_stop=%f\n",
		 (double)deg_mid, (double)deg_after);
}

/*
 * Motor rotation with gate driver present (SKIPPED if gate driver absent).
 *
 * Starts FOC at VQ_HW, samples encoder angle every 50 ms for 1 s, then stops.
 * Emits structured telemetry for AI analysis:
 *   foc_openloop_hw: t=%ums angle=%.1f
 *
 * Pass criterion: total angular change > MIN_ROTATION_DEG.
 * Wrapping (0→360 crossing) is handled by summing accumulated signed deltas.
 *
 * Hardware required:
 *   - 6EDL7141 soldered and PVDD bus (nominally 24 V) present
 *   - Motor mechanically connected to shaft
 */
#define SAMPLE_INTERVAL_MS  50U
#define SAMPLE_COUNT        20U   /* 50 ms × 20 = 1 s total */
#define MIN_ROTATION_DEG    30.0f

ZTEST(foc_openloop_hw, test_encoder_rotation_with_gate_driver)
{
	/* Skip if gate driver is absent (not soldered or no PVCC) */
	const struct device *gd = DEVICE_DT_GET(GD_NODE);

	zassume_true(device_is_ready(gd),
		     "gate driver not ready — no chip or no PVDD; skipping rotation test");

	float angle_start = angle_cache_get_mech_deg();
	float accumulated  = 0.0f;
	float prev_angle   = angle_start;

	foc_start(VQ_HW);

	for (uint32_t i = 0U; i < SAMPLE_COUNT; i++) {
		k_msleep(SAMPLE_INTERVAL_MS);

		float angle = angle_cache_get_mech_deg();

		/* Unwrap: handle 0↔360 crossing */
		float delta = angle - prev_angle;

		if (delta > 180.0f) {
			delta -= 360.0f;
		} else if (delta < -180.0f) {
			delta += 360.0f;
		}

		accumulated += delta;
		prev_angle   = angle;

		/* Structured telemetry for AI parsing */
		TC_PRINT("foc_openloop_hw: t=%ums angle=%.1f\n",
			 (i + 1U) * SAMPLE_INTERVAL_MS, (double)angle);
	}

	foc_stop();

	TC_PRINT("foc_openloop_hw: accumulated rotation=%.1f deg (threshold=%.0f)\n",
		 (double)accumulated, (double)MIN_ROTATION_DEG);

	zassert_true(fabsf(accumulated) >= MIN_ROTATION_DEG,
		     "motor did not rotate: |accumulated|=%.1f < %.0f deg",
		     (double)fabsf(accumulated), (double)MIN_ROTATION_DEG);
}
