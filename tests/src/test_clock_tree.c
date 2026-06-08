/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Clock-tree configuration self-check.
 *
 * Motivation: the YTM32 boot path applies a clock-tree configuration but, until
 * now, nothing verified that the hardware actually reached the intended state.
 * A misconfiguration (e.g. the PLL never starting and the core silently running
 * off the raw crystal) was invisible until measured by hand.  This suite makes
 * the whole tree observable and asserts that the live hardware matches the DTS
 * intent and the YTM32B1MD1 limits taken from the vendor host tool (clock.ts).
 *
 * It is config-driven: every expectation is derived from the /cgu DTS node, so
 * the suite tracks whatever the board declares (FXOSC, PLL, or FIRC).
 *
 * Hardware required: none beyond a booted MCU — it only reads clock state.
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/dt-bindings/clock/ytmicro,ytm32-soc-clock.h>

/* Vendor SDK register definitions (SCU / EFM) + bitfield masks. */
#include "device_registers.h"

/* Vendor HAL frequency query — declared locally to avoid the internal header. */
extern int CLOCK_SYS_GetFreq(uint32_t clockName, uint32_t *frequency);

/* Updated by the vendor clock driver to the live core frequency. */
extern uint32_t SystemCoreClock;

/* ── DTS intent (the /cgu node) ──────────────────────────────────────────── */

#define CGU            DT_NODELABEL(cgu)

#define CGU_SRC        DT_PROP(CGU, system_clock_source)
#define CGU_FIRC       DT_PROP_OR(CGU, firc_frequency, YTM32_FIRC_HZ)
#define CGU_FXOSC      DT_PROP_OR(CGU, fxosc_frequency, 0)
#define CGU_CORE_CLOCK DT_PROP(CGU, core_clock)
#define CGU_CORE_DIV   DT_PROP(CGU, core_divider)
#define CGU_FAST_DIV   DT_PROP_OR(CGU, fast_bus_divider, 1)
#define CGU_SLOW_DIV   DT_PROP_OR(CGU, slow_bus_divider, DT_PROP_OR(CGU, bus_divider, 1))
#define CGU_PLL_REFSRC DT_PROP_OR(CGU, pll_reference_clock, YTM32_PLL_REF_FXOSC)
#define CGU_PLL_REFDIV DT_PROP_OR(CGU, pll_reference_divider, 1)
#define CGU_PLL_FBDIV  DT_PROP_OR(CGU, pll_feedback_divider, 1)

#define SRC_IS_PLL   (CGU_SRC == YTM32_SYSTEM_CLOCK_SRC_PLL)
#define SRC_IS_FXOSC (CGU_SRC == YTM32_SYSTEM_CLOCK_SRC_FXOSC)
#define PLL_REF_IS_FXOSC (CGU_PLL_REFSRC == YTM32_PLL_REF_FXOSC)

/* FXOSC is physically used as a clock when it is the system source, or the
 * PLL reference.
 */
#define FXOSC_IN_USE (SRC_IS_FXOSC || (SRC_IS_PLL && PLL_REF_IS_FXOSC))

/* Expected derived frequencies (Hz), all from the DTS — see clock_YTM32B1Mx.c. */
#define EXP_PLL_REF_HZ ((CGU_PLL_REFSRC == YTM32_PLL_REF_FIRC) ? CGU_FIRC : CGU_FXOSC)
#define EXP_PLL_FINPUT (EXP_PLL_REF_HZ / CGU_PLL_REFDIV)
#define EXP_PLL_OUT    ((EXP_PLL_FINPUT * CGU_PLL_FBDIV) / 2U)

#if SRC_IS_PLL
#define EXP_SRC_HZ  EXP_PLL_OUT
#define EXP_CLKST   1U /* scu_system_clock_src_t: PLL */
#elif SRC_IS_FXOSC
#define EXP_SRC_HZ  CGU_FXOSC
#define EXP_CLKST   2U /* scu_system_clock_src_t: FXOSC */
#else
#define EXP_SRC_HZ  CGU_FIRC
#define EXP_CLKST   0U /* scu_system_clock_src_t: FIRC */
#endif

#define EXP_CORE (EXP_SRC_HZ / CGU_CORE_DIV)
#define EXP_FAST (EXP_CORE / CGU_FAST_DIV)
#define EXP_SLOW (EXP_FAST / CGU_SLOW_DIV)

/* YTM32B1MD1 ceilings (clock.ts). */
#define MD1_CORE_MAX_HZ   120000000U
#define MD1_FAST_MAX_HZ   120000000U
#define MD1_SLOW_MAX_HZ    40000000U
#define MD1_PLL_OUT_MIN_HZ 100000000U
#define MD1_PLL_OUT_MAX_HZ 200000000U
#define MD1_PLL_FIN_MIN_HZ   8000000U
#define MD1_PLL_FIN_MAX_HZ  48000000U

/* ── register helpers (ground truth) ─────────────────────────────────────── */

static inline bool hw_firc_valid(void)  { return (SCU->STS & SCU_STS_FIRC_VALID_MASK) != 0U; }
static inline bool hw_fxosc_valid(void) { return (SCU->STS & SCU_STS_FXOSC_VALID_MASK) != 0U; }
static inline bool hw_pll_lock(void)    { return (SCU->STS & SCU_STS_PLL_LOCK_MASK) != 0U; }
static inline uint32_t hw_clkst(void)
{
	return (SCU->STS & SCU_STS_CLKST_MASK) >> SCU_STS_CLKST_SHIFT;
}
static inline bool hw_pll_enabled(void) { return (SCU->PLL_CTRL & SCU_PLL_CTRL_PLL_EN_MASK) != 0U; }
static inline uint32_t hw_pll_fbdiv(void)
{
	return ((SCU->PLL_CTRL & SCU_PLL_CTRL_FBDIV_MASK) >> SCU_PLL_CTRL_FBDIV_SHIFT) + 1U;
}
static inline uint32_t hw_pll_refdiv(void)
{
	return ((SCU->PLL_CTRL & SCU_PLL_CTRL_REFDIV_MASK) >> SCU_PLL_CTRL_REFDIV_SHIFT) + 1U;
}
static inline uint32_t hw_pll_refsel(void)
{
	return (SCU->PLL_CTRL & SCU_PLL_CTRL_REFCLKSRCSEL_MASK) >> SCU_PLL_CTRL_REFCLKSRCSEL_SHIFT;
}
static inline uint32_t hw_efm_rws(void)
{
	return (EFM->CTRL & EFM_CTRL_RWS_MASK) >> EFM_CTRL_RWS_SHIFT;
}
static inline uint32_t hw_efm_prescaler(void)
{
	return (EFM->CTRL & EFM_CTRL_PRESCALER_MASK) >> EFM_CTRL_PRESCALER_SHIFT;
}

static uint32_t hal_freq(uint32_t clock_name)
{
	uint32_t f = 0U;

	(void)CLOCK_SYS_GetFreq(clock_name, &f);
	return f;
}

/* Minimum flash read-wait-states required at a given core frequency (clock.ts). */
static uint32_t required_rws(uint32_t core_hz)
{
	if (core_hz <= 40000000U) {
		return 1U;
	}
	if (core_hz <= 80000000U) {
		return 2U;
	}
	if (core_hz <= 120000000U) {
		return 3U;
	}
	return 4U;
}

/* ── full tree dump (printed once at suite setup) ────────────────────────── */

static void *clock_tree_setup(void)
{
	printk("\n==== YTM32 clock-tree dump ====\n");
	printk("DTS intent : src=%u core=%u Hz (=src/%u) fast/%u slow/%u\n",
	       (unsigned)CGU_SRC, (unsigned)CGU_CORE_CLOCK, (unsigned)CGU_CORE_DIV,
	       (unsigned)CGU_FAST_DIV, (unsigned)CGU_SLOW_DIV);
#if SRC_IS_PLL
	printk("DTS PLL    : ref=%s refdiv=%u fbdiv=%u -> finput=%u Hz out=%u Hz\n",
	       PLL_REF_IS_FXOSC ? "FXOSC" : "FIRC",
	       (unsigned)CGU_PLL_REFDIV, (unsigned)CGU_PLL_FBDIV,
	       (unsigned)EXP_PLL_FINPUT, (unsigned)EXP_PLL_OUT);
#endif
	printk("HW status  : FIRC_valid=%d FXOSC_valid=%d PLL_lock=%d PLL_en=%d CLKST=%u\n",
	       hw_firc_valid(), hw_fxosc_valid(), hw_pll_lock(), hw_pll_enabled(),
	       (unsigned)hw_clkst());
	printk("HW PLL_CTRL: refsel=%u refdiv=%u fbdiv=%u\n",
	       (unsigned)hw_pll_refsel(), (unsigned)hw_pll_refdiv(), (unsigned)hw_pll_fbdiv());
	printk("HAL freq   : core=%u fast=%u slow=%u (FXOSC=%u FIRC=%u PLL=%u)\n",
	       hal_freq(YTM32_CLOCK_CORE), hal_freq(YTM32_CLOCK_FAST_BUS),
	       hal_freq(YTM32_CLOCK_SLOW_BUS), hal_freq(YTM32_CLOCK_IPC_FXOSC),
	       hal_freq(YTM32_CLOCK_IPC_FIRC), hal_freq(YTM32_CLOCK_IPC_PLL));
	printk("EFM        : RWS=%u (need>=%u) prescaler=%u\n",
	       (unsigned)hw_efm_rws(), (unsigned)required_rws(hal_freq(YTM32_CLOCK_CORE)),
	       (unsigned)hw_efm_prescaler());
	printk("SystemCoreClock=%u Hz\n", (unsigned)SystemCoreClock);
	printk("===============================\n");
	return NULL;
}

ZTEST_SUITE(clock_tree, NULL, clock_tree_setup, NULL, NULL, NULL);

/* ── tests ───────────────────────────────────────────────────────────────── */

/* The DTS core-clock value must equal what the dividers actually produce.
 * A BUILD_ASSERT enforces this at compile time; this mirrors it at runtime so
 * the failure (if the asserts are ever relaxed) shows up in the test report.
 */
ZTEST(clock_tree, test_dts_core_clock_identity)
{
	zassert_equal(CGU_CORE_CLOCK, EXP_CORE,
		      "DTS core-clock %u != derived %u (src/core-divider)",
		      (unsigned)CGU_CORE_CLOCK, (unsigned)EXP_CORE);
}

ZTEST(clock_tree, test_oscillators_ready)
{
	zassert_true(hw_firc_valid(), "FIRC not valid (SCU.STS)");

	if (FXOSC_IN_USE) {
		zassert_true(hw_fxosc_valid(),
			     "FXOSC not valid although it is the %s",
			     SRC_IS_FXOSC ? "system source" : "PLL reference");
	} else {
		ztest_test_skip();
	}
}

ZTEST(clock_tree, test_pll_locked)
{
	if (!SRC_IS_PLL) {
		ztest_test_skip();
		return;
	}

	zassert_true(hw_pll_enabled(), "PLL not enabled (SCU.PLL_CTRL.PLL_EN)");
	zassert_true(hw_pll_lock(), "PLL not locked (SCU.STS.PLL_LOCK) — PLL never started");

	zassert_equal(hw_pll_refsel(), CGU_PLL_REFSRC,
		      "PLL refsel HW=%u DTS=%u", (unsigned)hw_pll_refsel(),
		      (unsigned)CGU_PLL_REFSRC);
	zassert_equal(hw_pll_refdiv(), CGU_PLL_REFDIV,
		      "PLL refdiv HW=%u DTS=%u", (unsigned)hw_pll_refdiv(),
		      (unsigned)CGU_PLL_REFDIV);
	zassert_equal(hw_pll_fbdiv(), CGU_PLL_FBDIV,
		      "PLL fbdiv HW=%u DTS=%u", (unsigned)hw_pll_fbdiv(),
		      (unsigned)CGU_PLL_FBDIV);

	uint32_t pll_hz = hal_freq(YTM32_CLOCK_IPC_PLL);

	zassert_equal(pll_hz, EXP_PLL_OUT, "PLL out HW=%u expected=%u",
		      (unsigned)pll_hz, (unsigned)EXP_PLL_OUT);
}

ZTEST(clock_tree, test_system_clock_source)
{
	zassert_equal(hw_clkst(), EXP_CLKST,
		      "system clock source CLKST HW=%u expected=%u (running off the wrong source)",
		      (unsigned)hw_clkst(), (unsigned)EXP_CLKST);
}

ZTEST(clock_tree, test_core_bus_frequencies)
{
	/* HAL view */
	zassert_equal(hal_freq(YTM32_CLOCK_CORE), EXP_CORE,
		      "core HAL=%u expected=%u", hal_freq(YTM32_CLOCK_CORE), (unsigned)EXP_CORE);
	zassert_equal(hal_freq(YTM32_CLOCK_FAST_BUS), EXP_FAST,
		      "fast HAL=%u expected=%u", hal_freq(YTM32_CLOCK_FAST_BUS), (unsigned)EXP_FAST);
	zassert_equal(hal_freq(YTM32_CLOCK_SLOW_BUS), EXP_SLOW,
		      "slow HAL=%u expected=%u", hal_freq(YTM32_CLOCK_SLOW_BUS), (unsigned)EXP_SLOW);

	/* Zephyr clock_control driver view */
	const struct device *cgu = DEVICE_DT_GET(CGU);
	uint32_t rate = 0U;

	zassert_true(device_is_ready(cgu), "cgu device not ready");

	zassert_ok(clock_control_get_rate(cgu, (clock_control_subsys_t)YTM32_CLOCK_CORE, &rate),
		   "get_rate(core) failed");
	zassert_equal(rate, EXP_CORE, "core driver=%u expected=%u", rate, (unsigned)EXP_CORE);

	zassert_ok(clock_control_get_rate(cgu, (clock_control_subsys_t)YTM32_CLOCK_FAST_BUS, &rate),
		   "get_rate(fast) failed");
	zassert_equal(rate, EXP_FAST, "fast driver=%u expected=%u", rate, (unsigned)EXP_FAST);

	zassert_ok(clock_control_get_rate(cgu, (clock_control_subsys_t)YTM32_CLOCK_SLOW_BUS, &rate),
		   "get_rate(slow) failed");
	zassert_equal(rate, EXP_SLOW, "slow driver=%u expected=%u", rate, (unsigned)EXP_SLOW);

	/* Global consumed by SysTick / vendor drivers */
	zassert_equal(SystemCoreClock, EXP_CORE,
		      "SystemCoreClock=%u expected=%u", (unsigned)SystemCoreClock, (unsigned)EXP_CORE);
}

ZTEST(clock_tree, test_frequency_limits)
{
	uint32_t core = hal_freq(YTM32_CLOCK_CORE);
	uint32_t fast = hal_freq(YTM32_CLOCK_FAST_BUS);
	uint32_t slow = hal_freq(YTM32_CLOCK_SLOW_BUS);

	zassert_true(core <= MD1_CORE_MAX_HZ, "core %u exceeds %u", core, MD1_CORE_MAX_HZ);
	zassert_true(fast <= MD1_FAST_MAX_HZ, "fast bus %u exceeds %u", fast, MD1_FAST_MAX_HZ);
	zassert_true(slow <= MD1_SLOW_MAX_HZ, "slow bus %u exceeds %u", slow, MD1_SLOW_MAX_HZ);

	if (SRC_IS_PLL) {
		uint32_t finput = EXP_PLL_FINPUT;
		uint32_t out = hal_freq(YTM32_CLOCK_IPC_PLL);

		zassert_true(finput >= MD1_PLL_FIN_MIN_HZ && finput <= MD1_PLL_FIN_MAX_HZ,
			     "PLL finput %u outside %u-%u", finput,
			     MD1_PLL_FIN_MIN_HZ, MD1_PLL_FIN_MAX_HZ);
		zassert_true(out >= MD1_PLL_OUT_MIN_HZ && out <= MD1_PLL_OUT_MAX_HZ,
			     "PLL out %u outside %u-%u", out,
			     MD1_PLL_OUT_MIN_HZ, MD1_PLL_OUT_MAX_HZ);
	}
}

ZTEST(clock_tree, test_flash_wait_states)
{
	uint32_t core = hal_freq(YTM32_CLOCK_CORE);
	uint32_t rws = hw_efm_rws();
	uint32_t need = required_rws(core);
	uint32_t presc = hw_efm_prescaler();
	uint32_t exp_presc = core / 2000000U;

	zassert_true(rws >= need,
		     "EFM RWS=%u below required %u for core=%u Hz (flash access too fast -> fault risk)",
		     rws, need, core);

	/* Vendor CLOCK_DRV_Init programs PRESCALER = core/2MHz. Allow ±1 for rounding. */
	zassert_true((presc + 1U >= exp_presc) && (presc <= exp_presc + 1U),
		     "EFM prescaler=%u expected~=%u (core/2MHz)", presc, exp_presc);
}

ZTEST(clock_tree, test_cmu_monitors)
{
	if (!IS_ENABLED(CONFIG_CLOCK_CONTROL_YTM32_CMU)) {
		ztest_test_skip(); /* CMU disabled on this board (unstable FXOSC) */
		return;
	}

	/* When the CMU is enabled the boot must not have tripped a clock-fault
	 * reset; reaching this point already proves the monitored clocks stayed
	 * inside their windows. Assert the integrated CMU control is non-zero
	 * (at least one channel armed).
	 */
	zassert_not_equal(SCU->CMU_CTRL, 0U, "CMU enabled in Kconfig but no channel armed");
}
