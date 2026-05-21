#include <stdint.h>
#include <stdio.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

#define EDL7141_NODE DT_ALIAS(gate_driver0)
#define EDL7141_REG_CP_CFG 0x1c
#define EDL7141_CP_CLK_CFG_MASK 0x0003

/* Application Layer (应用程序层)
 * 从设备树 (Device Tree) 中获取名为 gate_driver0 的 SPI 节点配置。
 * 在这里配置了 SPI 传输的字长为 8 位，高位在前 (MSB)，以及主机模式。
 */
static const struct spi_dt_spec edl7141_spi = SPI_DT_SPEC_GET(
	EDL7141_NODE, SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER, 0);
static const struct gpio_dt_spec edl7141_en = GPIO_DT_SPEC_GET(EDL7141_NODE, en_gpios);

static int edl7141_read_reg(uint8_t addr, uint16_t *value)
{
	/* 构建 Zephyr 标准的 SPI 发送和接收缓冲区。
	 * tx_buf 存放发送指令，rx_buf 用于存放从硬件读回的数据。
	 */
	uint8_t tx_buf[3] = { addr & 0x7f, 0xff, 0xff };
	uint8_t rx_buf[3] = { 0 };
	const struct spi_buf tx_spi_buf = {
		.buf = tx_buf,
		.len = sizeof(tx_buf),
	};
	const struct spi_buf rx_spi_buf = {
		.buf = rx_buf,
		.len = sizeof(rx_buf),
	};
	const struct spi_buf_set tx = {
		.buffers = &tx_spi_buf,
		.count = 1,
	};
	const struct spi_buf_set rx = {
		.buffers = &rx_spi_buf,
		.count = 1,
	};
	int ret;

	/* 调用 Zephyr SPI 子系统 API (Zephyr SPI API Layer) 的抽象接口。
	 * spi_transceive_dt 会根据设备树的配置，将请求向下路由到特定的硬件驱动实现 (spi_ytm32.c)。
	 */
	ret = spi_transceive_dt(&edl7141_spi, &tx, &rx);
	if (ret < 0) {
		return ret;
	}

	*value = ((uint16_t)rx_buf[1] << 8) | rx_buf[2];
	return 0;
}

static int edl7141_write_reg(uint8_t addr, uint16_t value)
{
	uint8_t tx_buf[3] = { 0x80 | (addr & 0x7f), value >> 8, value };
	const struct spi_buf tx_spi_buf = {
		.buf = tx_buf,
		.len = sizeof(tx_buf),
	};
	const struct spi_buf_set tx = {
		.buffers = &tx_spi_buf,
		.count = 1,
	};

	/* 同样调用 Zephyr SPI 子系统 API，仅写入而不关心读取结果 */
	return spi_write_dt(&edl7141_spi, &tx);
}

int main(void)
{
	uint16_t original;
	uint16_t updated;
	uint16_t readback;
	int ret;

	/* printf("Hello World! %s\n", CONFIG_BOARD_TARGET); */

	if (!gpio_is_ready_dt(&edl7141_en)) {
		printf("6EDL7141 EN_DRV GPIO is not ready\n");
		return 0;
	}

	ret = gpio_pin_configure_dt(&edl7141_en, GPIO_OUTPUT_ACTIVE);
	if (ret < 0) {
		printf("6EDL7141 EN_DRV configure failed: %d\n", ret);
		return 0;
	}

	k_msleep(5);

	if (!spi_is_ready_dt(&edl7141_spi)) {
		printf("6EDL7141 SPI device is not ready: bus=%d cs_gpio=%d\n",
		       device_is_ready(edl7141_spi.bus),
		       spi_cs_is_gpio(&edl7141_spi.config) ?
		       gpio_is_ready_dt(&edl7141_spi.config.cs.gpio) : -1);
		return 0;
	}

	ret = edl7141_read_reg(EDL7141_REG_CP_CFG, &original);
	if (ret < 0) {
		printf("6EDL7141 CP_CFG read failed: %d\n", ret);
		return 0;
	}

	updated = (original & ~EDL7141_CP_CLK_CFG_MASK) |
		(((original & EDL7141_CP_CLK_CFG_MASK) + 1U) & EDL7141_CP_CLK_CFG_MASK);

	ret = edl7141_write_reg(EDL7141_REG_CP_CFG, updated);
	if (ret < 0) {
		printf("6EDL7141 CP_CFG write failed: %d\n", ret);
		return 0;
	}

	ret = edl7141_read_reg(EDL7141_REG_CP_CFG, &readback);
	if (ret < 0) {
		printf("6EDL7141 CP_CFG readback failed: %d\n", ret);
		return 0;
	}

	printf("6EDL7141 CP_CFG original=0x%04x written=0x%04x readback=0x%04x\n",
	       original, updated, readback);

	ret = edl7141_write_reg(EDL7141_REG_CP_CFG, original);
	if (ret < 0) {
		printf("6EDL7141 CP_CFG restore failed: %d\n", ret);
		return 0;
	}

	ret = edl7141_read_reg(EDL7141_REG_CP_CFG, &readback);
	if (ret < 0) {
		printf("6EDL7141 CP_CFG restore readback failed: %d\n", ret);
		return 0;
	}

	printf("6EDL7141 CP_CFG restored=0x%04x readback=0x%04x %s\n",
	       original, readback, readback == original ? "OK" : "MISMATCH");

	return 0;
}
