/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * 6EDL7141 gate driver tests.
 *
 * Hardware required:
 *   - SPI3 wiring intact (SCK: PTA12, MOSI: PTA10, MISO: PTA11)
 *   - 6EDL7141 chip soldered (CS: PTE1)
 *   - PVCC supply (nominally 12 V) for the gate driver
 *   - EN pin (PTA3) asserted by the driver during init
 *
 * NOTE: Tests that read fault registers require PVCC to be present.
 *       Without PVCC the chip may assert CP_FLT (charge-pump fault)
 *       which is expected and not a driver failure.
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gate_driver/6edl7141.h>
#include <zephyr/drivers/gate_driver/6edl7141_regs.h>

#define GD_NODE DT_ALIAS(gate_driver0)

/* Fault flags that would indicate catastrophic board problems */
#define CRITICAL_FAULTS (EDL7141_CB_FAULT_OTS | EDL7141_CB_FAULT_DVDD_OV)

static volatile uint16_t g_fault_flags;

static void fault_cb(const struct device *dev, uint16_t flags, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	g_fault_flags |= flags;
}

static void *gd_setup(void)
{
	const struct device *dev = DEVICE_DT_GET(GD_NODE);

	zassume_true(device_is_ready(dev),
		     "6EDL7141 not ready — check SPI3 wiring, chip population, "
		     "and PVCC supply");
	return NULL;
}

ZTEST_SUITE(gate_driver, NULL, gd_setup, NULL, NULL, NULL);

/*
 * Reading the DEVICE_ID register tests SPI communication end-to-end.
 * A return of 0x0000 or 0xFFFF indicates no chip response.
 */
ZTEST(gate_driver, test_device_id_readable)
{
	const struct device *dev = DEVICE_DT_GET(GD_NODE);
	uint16_t id = 0;

	zassume_true(device_is_ready(dev), "6EDL7141 not ready");

	int ret = edl7141_read_reg(dev, EDL7141_REG_DEVICE_ID, &id);

	zassert_equal(ret, 0, "SPI read failed: %d", ret);
	zassert_true(id != 0x0000U && id != 0xFFFFU,
		     "DEVICE_ID=0x%04x — SPI bus fault or chip absent", id);

	printk("6EDL7141 DEVICE_ID = 0x%04x\n", id);
}

/*
 * STATUS_FLAGS register should be readable.
 * After init with PVCC present, no OTS or DVDD_OV bits should be set.
 */
ZTEST(gate_driver, test_no_critical_fault_after_init)
{
	const struct device *dev = DEVICE_DT_GET(GD_NODE);
	uint16_t status = 0;

	zassume_true(device_is_ready(dev), "6EDL7141 not ready");

	int ret = edl7141_fault_get(dev, &status);

	zassert_equal(ret, 0,
		      "FAULT_ST read failed: %d — isolate SPI transaction/register path", ret);
	zassert_true(status != 0xFFFFU,
		     "FAULT_ST=0xffff — open bus/no chip response on 6EDL7141 SPI path");

	g_fault_flags = 0;
	edl7141_fault_cb_register(dev, fault_cb, NULL);

	/* Drive one update cycle to trigger fault-flag polling */
	edl7141_update(dev);
	k_msleep(2);

	edl7141_fault_cb_register(dev, NULL, NULL);

	zassert_equal(g_fault_flags & CRITICAL_FAULTS, 0U,
		     "Critical fault bits set: 0x%04x "
		     "(OTS=%d DVDD_OV=%d) — check supply and temperature",
		     g_fault_flags,
		     !!(g_fault_flags & EDL7141_CB_FAULT_OTS),
		     !!(g_fault_flags & EDL7141_CB_FAULT_DVDD_OV));

	ARG_UNUSED(status);
}

/*
 * Fault GPIO must be readable.
 * This test passes without PVCC — it only checks the GPIO input path.
 */
ZTEST(gate_driver, test_fault_gpio_readable)
{
	const struct device *dev = DEVICE_DT_GET(GD_NODE);

	zassume_true(device_is_ready(dev), "6EDL7141 not ready");

	/* edl7141_update() reads nFAULT and FAULT_ST internally. */
	edl7141_update(dev);
	uint16_t fault_st = 0;
	int ret = edl7141_fault_get(dev, &fault_st);

	zassert_equal(ret, 0,
		      "FAULT_ST read after fault-GPIO polling failed: %d — isolate "
		      "nFAULT GPIO/SPI status path", ret);
	zassert_true(fault_st != 0xFFFFU,
		     "FAULT_ST=0xffff after update — SPI bus open/no 6EDL7141 response");
}
