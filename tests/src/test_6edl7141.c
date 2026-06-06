/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * 6EDL7141 gate driver tests.
 *
 * Hardware required:
 *   - SPI3 wiring intact (SCK: PTA12, MOSI: PTA10, MISO: PTA11)
 *   - 6EDL7141 chip soldered (CS: PTE1)
 *   - PVDD bus supply (nominally 24 V) for the gate driver
 *   - EN pin (PTA3) asserted by the driver during init
 *
 * NOTE: Tests that read fault registers require PVCC to be present.
 *       Without PVCC the chip may assert CP_FLT (charge-pump fault)
 *       which is expected and not a driver failure.
 */

#include <errno.h>

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gate_driver/6edl7141.h>
#include <zephyr/drivers/gate_driver/6edl7141_regs.h>
#include <zephyr/sys/util.h>


#define GD_NODE DT_ALIAS(gate_driver0)
#define ADC_NODE DT_NODELABEL(adc0)

/*
 * Netlist_Schematic3_2026-06-03:
 *   PVDD -> R3 56k -> PVDD_SENSE -> R6 8.2k -> GND
 *   PVDD_SENSE -> U5.34; MD1 64-pin package pin 34 = PTB0 / ADC0_SE4.
 */
#define PVDD_SENSE_ADC_CH        4U
#define PVDD_SENSE_R_TOP_OHM     56000U
#define PVDD_SENSE_R_BOTTOM_OHM  8200U
#define PVDD_SENSE_ADC_REF_MV    3300U
#define PVDD_SENSE_ADC_RES       12U
#define EDL7141_PVDD_OFFSET_MV    5520U
#define EDL7141_PVDD_LSB_MV       581U
#define PVDD_BUS_MIN_MV           20000U
#define PVDD_BUS_MAX_MV           25500U
#define ADC_MAX_CODE(res)        ((1U << (res)) - 1U)

/* Fault flags that would indicate catastrophic board problems */
#define CRITICAL_FAULTS (EDL7141_CB_FAULT_OTS | EDL7141_CB_FAULT_DVDD_OV)

static volatile uint16_t g_fault_flags;

static uint32_t edl7141_pvdd_code_to_mv(uint8_t pvdd_val)
{
	return EDL7141_PVDD_OFFSET_MV + EDL7141_PVDD_LSB_MV * pvdd_val;
}

static int edl7141_pvdd_read(const struct device *dev, uint16_t *supply_st,
				     uint8_t *pvdd_val, uint32_t *pvdd_mv)
{
	int ret = edl7141_read_reg(dev, EDL7141_REG_SUPPLY_ST, supply_st);

	if (ret < 0) {
		return ret;
	}

	*pvdd_val = FIELD_GET(EDL7141_SUPPLY_ST_PVDD_Msk, *supply_st);
	*pvdd_mv = edl7141_pvdd_code_to_mv(*pvdd_val);
	return 0;
}

static uint32_t pvdd_sense_code_to_mv(uint16_t code)
{
	return (uint32_t)(((uint64_t)code * PVDD_SENSE_ADC_REF_MV *
		(PVDD_SENSE_R_TOP_OHM + PVDD_SENSE_R_BOTTOM_OHM)) /
		(PVDD_SENSE_R_BOTTOM_OHM * ADC_MAX_CODE(PVDD_SENSE_ADC_RES)));
}

static int adc_raw_read_channel(uint8_t channel, uint32_t acquisition_time,
				uint16_t *code)
{
	const struct device *adc = DEVICE_DT_GET(ADC_NODE);
	const struct adc_channel_cfg cfg = {
		.gain             = ADC_GAIN_1,
		.reference        = ADC_REF_VDD_1,
		.acquisition_time = acquisition_time,
		.channel_id       = channel,
		.differential     = 0,
	};
	struct adc_sequence seq = {
		.channels    = BIT(channel),
		.buffer      = code,
		.buffer_size = sizeof(*code),
		.resolution  = PVDD_SENSE_ADC_RES,
	};
	int ret;

	if (!device_is_ready(adc)) {
		return -ENODEV;
	}

	ret = adc_channel_setup(adc, &cfg);
	if (ret < 0) {
		return ret;
	}

	return adc_read(adc, &seq);
}

static int pvdd_sense_read(uint16_t *code, uint32_t *mv)
{
	int ret = adc_raw_read_channel(PVDD_SENSE_ADC_CH, ADC_ACQ_TIME_DEFAULT,
				       code);

	if (ret < 0) {
		return ret;
	}

	*mv = pvdd_sense_code_to_mv(*code);
	return 0;
}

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
 * Verify that the gate-driver bus supply is actually present before relying on
 * fault-register expectations.  The PVDD_SENSE divider is board-level analog
 * wiring, independent of 6EDL7141 SPI register reads.
 */
ZTEST(gate_driver, test_bus_voltage_present)
{
	const struct device *dev = DEVICE_DT_GET(GD_NODE);
	uint16_t supply_st = 0U;
	uint8_t pvdd_val = 0U;
	uint32_t edl_pvdd_mv = 0U;
	uint16_t code = 0xFFFF;
	uint32_t sense_mv = 0U;
	int ret;

	zassume_true(device_is_ready(dev), "6EDL7141 not ready");

	ret = edl7141_pvdd_read(dev, &supply_st, &pvdd_val, &edl_pvdd_mv);
	zassert_equal(ret, 0, "SUPPLY_ST read failed: %d", ret);
	printk("6EDL SUPPLY_ST=0x%04x PVDD_VAL=%u bus=%u mV\n",
	       supply_st, pvdd_val, edl_pvdd_mv);

	ret = pvdd_sense_read(&code, &sense_mv);
	zassert_equal(ret, 0, "PVDD_SENSE ADC read failed: %d", ret);
	zassert_true(code <= ADC_MAX_CODE(PVDD_SENSE_ADC_RES),
		     "PVDD_SENSE raw code %u out of %u-bit range",
		     code, PVDD_SENSE_ADC_RES);
	printk("MCU PVDD_SENSE: raw=%u, bus=%u mV\n", code, sense_mv);

	/*
	 * 6EDL internal PVDD readback may return 0 when the chip is in a
	 * reset/undetermined state (USER_ID=0x0).  Report but don't assert.
	 */
	if (pvdd_val == 0U) {
		printk("6EDL PVDD_VAL=0 — chip may be in reset; skipping "
		       "6EDL bus-voltage assertion\n");
	} else {
		zassert_true(edl_pvdd_mv >= PVDD_BUS_MIN_MV &&
				     edl_pvdd_mv <= PVDD_BUS_MAX_MV,
			     "6EDL PVDD %u mV outside expected %u..%u mV range "
			     "(SUPPLY_ST.PVDD_VAL=%u, formula 0.581*val+5.52 V)",
			     edl_pvdd_mv, PVDD_BUS_MIN_MV, PVDD_BUS_MAX_MV, pvdd_val);
	}
	zassert_true(sense_mv >= PVDD_BUS_MIN_MV && sense_mv <= PVDD_BUS_MAX_MV,
		     "MCU PVDD_SENSE %u mV outside expected %u..%u mV range "
		     "(netlist: U5.34/PTB0/ADC0_SE4, R3=56k/R6=8.2k)",
		     sense_mv, PVDD_BUS_MIN_MV, PVDD_BUS_MAX_MV);
}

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
