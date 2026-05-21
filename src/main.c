#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gate_driver/6edl7141.h>
#include <zephyr/drivers/gate_driver/6edl7141_regs.h>

#define EDL7141_NODE DT_ALIAS(gate_driver0)
static const struct device *const gd = DEVICE_DT_GET(EDL7141_NODE);

/* Configuration matching Xiaomi CyberGear hardware:
 * - 12V PVCC, 6-PWM mode, active freewheeling
 * - 150/200 mA gate drive, 120ns deadtime
 * - Current sense on shunt, phase B only, gain 12V
 */
static const struct edl7141_cfg gd_cfg = {
	.supply_cfg = (EDL7141_PVCC_12V        << EDL7141_SUPPLY_CFG_PVCC_SETPT_Pos) |
		      (EDL7141_VREF_DVDD_1_4   << EDL7141_SUPPLY_CFG_CS_REF_CFG_Pos) |
		      (EDL7141_OCP_THR_450     << EDL7141_SUPPLY_CFG_DVDD_OCP_CFG_Pos) |
		      (EDL7141_DVDD_VSENSE     << EDL7141_SUPPLY_CFG_DVDD_SETPT_Pos) |
		      (EDL7141_BK_FREQ_500K    << EDL7141_SUPPLY_CFG_BK_FREQ_Pos),

	.pwm_cfg    = (EDL7141_PWM_MODE_6      << EDL7141_PWM_CFG_PWM_MODE_Pos) |
		      (EDL7141_FREEW_ACTIVE   << EDL7141_PWM_CFG_FREEW_CFG_Pos) |
		      (EDL7141_BRAKE_LOW      << EDL7141_PWM_CFG_BRAKE_CFG_Pos),

	.sensor_cfg = (EDL7141_HALL_DEGLITCH_640ns << EDL7141_SENSOR_CFG_HALL_DEGLITCH_Pos) |
		      (EDL7141_OTS_EN          << EDL7141_SENSOR_CFG_OTS_DIS_Pos),

	.wd_cfg     = (EDL7141_WD_DIS          << EDL7141_WD_CFG_WD_EN_Pos),
	.wd_cfg2    = 0,

	.idrive_cfg = (EDL7141_IDRIVE_150mA    << EDL7141_IDRIVE_CFG_IHS_SRC_Pos) |
		      (EDL7141_IDRIVE_200mA   << EDL7141_IDRIVE_CFG_IHS_SINK_Pos) |
		      (EDL7141_IDRIVE_150mA   << EDL7141_IDRIVE_CFG_ILS_SRC_Pos) |
		      (EDL7141_IDRIVE_200mA   << EDL7141_IDRIVE_CFG_ILS_SINK_Pos),

	.idrive_pre_cfg = (EDL7141_PRE_300mA   << EDL7141_IDRIVE_PRE_CFG_I_PRE_SRC_Pos) |
			  (EDL7141_PRE_500mA   << EDL7141_IDRIVE_PRE_CFG_I_PRE_SINK_Pos) |
			  (1U                  << EDL7141_IDRIVE_PRE_CFG_I_PRE_EN_Pos),

	.tdrive_src_cfg  = (EDL7141_TDRIVE_NS(100) << EDL7141_TDRIVE_SRC_TDRIVE1_Pos) |
			   (EDL7141_TDRIVE_NS(550) << EDL7141_TDRIVE_SRC_TDRIVE2_Pos),

	.tdrive_sink_cfg = (EDL7141_TDRIVE_NS(500) << EDL7141_TDRIVE_SINK_TDRIVE3_Pos) |
			   (EDL7141_TDRIVE_NS(200) << EDL7141_TDRIVE_SINK_TDRIVE4_Pos),

	.dt_cfg     = (EDL7141_DT_NS(120)      << EDL7141_DT_CFG_DT_RISE_Pos) |
		      (EDL7141_DT_NS(120)      << EDL7141_DT_CFG_DT_FALL_Pos),

	.cp_cfg     = (EDL7141_CP_CLK_781K     << EDL7141_CP_CFG_CP_CLK_CFG_Pos),

	.csamp_cfg  = (EDL7141_CS_GAIN_12V     << EDL7141_CSAMP_CFG_CS_GAIN_Pos) |
		      (EDL7141_CS_GAIN_PROG_DIG << EDL7141_CSAMP_CFG_CS_GAIN_ANA_Pos) |
		      (0x2U                    << EDL7141_CSAMP_CFG_CS_EN_Pos) | /* phase B */
		      (EDL7141_CS_DEGLITCH_8us << EDL7141_CSAMP_CFG_CS_OCP_DEGLITCH_Pos),

	.csamp_cfg2 = (EDL7141_CS_MODE_SHUNT_RES << EDL7141_CSAMP_CFG2_CS_MODE_Pos) |
		      (EDL7141_CS_AUTOZERO_INT   << EDL7141_CSAMP_CFG2_CS_AZ_CFG_Pos),

	.adc_cfg    = 0,
};

static void on_fault(const struct device *dev, uint16_t flags, void *user_data)
{
	ARG_UNUSED(user_data);

	if (flags & EDL7141_CB_FAULT_CHIP_RESET) {
		printf("6EDL7141 unexpected chip reset!\n");
		return;
	}
	printf("6EDL7141 fault: 0x%04x%s%s%s%s%s%s\n", flags,
	       (flags & EDL7141_CB_FAULT_OTS)      ? " OTS"      : "",
	       (flags & EDL7141_CB_FAULT_OTW)      ? " OTW"      : "",
	       (flags & EDL7141_CB_FAULT_CP)        ? " CP"        : "",
	       (flags & EDL7141_CB_FAULT_DVDD_UV)  ? " DVDD_UV"  : "",
	       (flags & EDL7141_CB_FAULT_DVDD_OV)  ? " DVDD_OV"  : "",
	       (flags & EDL7141_CB_FAULT_WD)        ? " WD"        : "");
}

int main(void)
{
	int ret;

	if (!device_is_ready(gd)) {
		printf("6EDL7141 device not ready\n");
		return 0;
	}

	edl7141_fault_cb_register(gd, on_fault, NULL);

	ret = edl7141_init(gd, &gd_cfg);
	if (ret < 0) {
		printf("6EDL7141 init failed: %d\n", ret);
		return 0;
	}

	printf("6EDL7141 init OK, DEVICE_ID=0x%04x\n",
	       edl7141_shadow_read(gd, EDL7141_REG_DEVICE_ID));

	while (1) {
		edl7141_update(gd);
		k_msleep(1);
	}

	return 0;
}
