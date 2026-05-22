/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * CAN software-loopback tests.
 *
 * Hardware required:
 *   - CAN0 peripheral only (no transceiver, no CAN bus).
 *   - Software loopback mode keeps the data entirely internal to the
 *     FlexCAN peripheral; the TX/RX pins are not used.
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/can.h>

#define CAN_NODE DT_NODELABEL(can0)

#define TEST_ID    0x123U
#define TEST_DLC   4U
static const uint8_t TEST_DATA[TEST_DLC] = {0xDE, 0xAD, 0xBE, 0xEF};

static K_SEM_DEFINE(g_rx_sem, 0, 1);
static struct can_frame g_rx_frame;

static void rx_cb(const struct device *dev, struct can_frame *frame, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	g_rx_frame = *frame;
	k_sem_give(&g_rx_sem);
}

static void *can_lb_setup(void)
{
	const struct device *dev = DEVICE_DT_GET(CAN_NODE);

	zassume_true(device_is_ready(dev), "can0 not ready");

	int ret = can_set_mode(dev, CAN_MODE_LOOPBACK);

	zassume_equal(ret, 0, "can_set_mode(LOOPBACK) failed: %d", ret);

	ret = can_start(dev);
	zassume_equal(ret, 0, "can_start failed: %d", ret);

	return (void *)dev;
}

static void can_lb_teardown(void *fixture)
{
	const struct device *dev = fixture;

	if (dev) {
		can_stop(dev);
	}
}

ZTEST_SUITE(can_loopback, NULL, can_lb_setup, NULL, NULL, can_lb_teardown);

ZTEST(can_loopback, test_send_receive_classic)
{
	const struct device *dev = DEVICE_DT_GET(CAN_NODE);

	zassume_true(device_is_ready(dev), "can0 not ready");

	const struct can_filter filter = {
		.id   = TEST_ID,
		.mask = CAN_STD_ID_MASK,
	};

	int filter_id = can_add_rx_filter(dev, rx_cb, NULL, &filter);

	zassert_true(filter_id >= 0, "can_add_rx_filter failed: %d", filter_id);

	k_sem_reset(&g_rx_sem);

	struct can_frame tx = {
		.id  = TEST_ID,
		.dlc = TEST_DLC,
	};
	memcpy(tx.data, TEST_DATA, TEST_DLC);

	int ret = can_send(dev, &tx, K_MSEC(100), NULL, NULL);

	zassert_equal(ret, 0, "can_send failed: %d", ret);

	ret = k_sem_take(&g_rx_sem, K_MSEC(100));
	can_remove_rx_filter(dev, filter_id);

	zassert_equal(ret, 0, "timeout waiting for loopback frame");
	zassert_equal(g_rx_frame.id,  TEST_ID,  "id mismatch: 0x%x", g_rx_frame.id);
	zassert_equal(g_rx_frame.dlc, TEST_DLC, "dlc mismatch: %d",  g_rx_frame.dlc);
	zassert_mem_equal(g_rx_frame.data, TEST_DATA, TEST_DLC,
			  "data mismatch");
}

/* Verify error counters start at zero after mode switch. */
ZTEST(can_loopback, test_error_counters_clear)
{
	const struct device *dev = DEVICE_DT_GET(CAN_NODE);

	zassume_true(device_is_ready(dev), "can0 not ready");

	struct can_bus_err_cnt ec = {0};
	int ret = can_get_state(dev, NULL, &ec);

	zassert_equal(ret, 0, "can_get_state failed: %d", ret);
	zassert_equal(ec.tx_err_cnt, 0U, "TX error counter not zero: %u", ec.tx_err_cnt);
	zassert_equal(ec.rx_err_cnt, 0U, "RX error counter not zero: %u", ec.rx_err_cnt);
}
