#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gate_driver/6edl7141.h>
#include <zephyr/drivers/gate_driver/6edl7141_regs.h>

#define EDL7141_NODE DT_ALIAS(gate_driver0)
static const struct device *const gd = DEVICE_DT_GET(EDL7141_NODE);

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
	uint16_t dev_id = 0;

	if (!device_is_ready(gd)) {
		printf("6EDL7141 device not ready\n");
		return 0;
	}

	edl7141_fault_cb_register(gd, on_fault, NULL);
	edl7141_read_reg(gd, EDL7141_REG_DEVICE_ID, &dev_id);
	printf("6EDL7141 ready, DEVICE_ID=0x%04x\n", dev_id);

	while (1) {
		edl7141_update(gd);
		k_msleep(1);
	}

	return 0;
}
