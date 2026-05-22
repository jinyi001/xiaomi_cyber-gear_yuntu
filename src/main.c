#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gate_driver/6edl7141.h>
#include <zephyr/drivers/gate_driver/6edl7141_regs.h>

#include "foc/foc_loop.h"

#define EDL7141_NODE DT_ALIAS(gate_driver0)
#define ENCODER_NODE DT_ALIAS(encoder0)
#define PWM_NODE     DT_ALIAS(motor_pwm)

static const struct device *const gd  = DEVICE_DT_GET(EDL7141_NODE);
static const struct device *const enc = DEVICE_DT_GET(ENCODER_NODE);
static const struct device *const pwm = DEVICE_DT_GET(PWM_NODE);

/* DC-link voltage in volts — adjust to your supply */
#define VBUS_V   24.0f
/* Initial Vq — keep below Vbus / sqrt(3) ≈ 13.9 V */
#define VQ_START  3.0f

static void on_fault(const struct device *dev, uint16_t flags, void *user_data)
{
	ARG_UNUSED(dev);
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

	foc_stop();
}

int main(void)
{
	if (!device_is_ready(gd) || !device_is_ready(enc) || !device_is_ready(pwm)) {
		printf("Device not ready\n");
		return -ENODEV;
	}

	uint16_t dev_id = 0;

	edl7141_fault_cb_register(gd, on_fault, NULL);
	edl7141_read_reg(gd, EDL7141_REG_DEVICE_ID, &dev_id);
	printf("6EDL7141 ready, DEVICE_ID=0x%04x\n", dev_id);

	foc_init(pwm, enc, VBUS_V);
	foc_start(VQ_START);
	printf("FOC started: Vq=%.1fV, Vbus=%.1fV\n", (double)VQ_START, (double)VBUS_V);

	while (1) {
		edl7141_update(gd);
		k_msleep(1);
	}

	return 0;
}
