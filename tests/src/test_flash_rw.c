/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zephyr flash API round-trip tests for the YTM32 EFM flash.
 *
 * STATUS: TDD spec — depends on the Phase 2 flash driver.
 *   To build/run this suite the following must exist:
 *     - drivers/flash/flash_ytm32.c implementing flash_driver_api
 *     - a "ytmicro,ytm32-flash-controller" node that PARENTS the
 *       soc-nv-flash (chosen zephyr,flash) and carries erase-block-size
 *     - CONFIG_FLASH=y (+ CONFIG_FLASH_PAGE_LAYOUT=y)
 *   Until then this file is intentionally excluded from the "all" build
 *   and only linked under ZTEST_SUITE_FILTER=flash_rw.
 *
 * Hardware: writes/erases the LAST 1 KB sector of internal flash. The
 * firmware image is far smaller than 512 KB, so the top sector is free;
 * the BUILD_ASSERT below guards against the test area overlapping a small
 * image. NOTE: every program/erase transiently disables the whole MPU
 * inside the vendor driver's __disable_irq() window (see flash_ytm32.c).
 */

#include <zephyr/ztest.h>
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>

/* chosen zephyr,flash is the soc-nv-flash node; the device that implements
 * flash_driver_api is its parent flash-controller (added in Phase 2 DT). */
#define FLASH_NODE   DT_CHOSEN(zephyr_flash)
#define FLASH_DEV    DEVICE_DT_GET(DT_PARENT(FLASH_NODE))

#define FLASH_SIZE   DT_REG_SIZE(FLASH_NODE)                 /* 0x80000 = 512 KB */
#define SECTOR_SIZE  DT_PROP(FLASH_NODE, erase_block_size)   /* 0x400  = 1 KB    */
#define WRITE_UNIT   8U                                       /* FEATURE_EFM_WRITE_UNIT_SIZE */

/* Test on the last sector, well clear of the firmware image. */
#define TEST_OFFSET  (FLASH_SIZE - SECTOR_SIZE)

BUILD_ASSERT(TEST_OFFSET >= (256 * 1024),
	     "flash test area too close to image start");
BUILD_ASSERT((SECTOR_SIZE % WRITE_UNIT) == 0U,
	     "sector size must be a multiple of the write unit");

/* ── suite setup ──────────────────────────────────────────────────────── */

static void *flash_rw_setup(void)
{
	zassume_true(device_is_ready(FLASH_DEV), "flash controller not ready");
	return NULL;
}

ZTEST_SUITE(flash_rw, NULL, flash_rw_setup, NULL, NULL, NULL);

/* ── tests ────────────────────────────────────────────────────────────── */

/* Driver contract: write unit = 8 B, erase value = 0xFF, sector = 1 KB. */
ZTEST(flash_rw, test_geometry)
{
	const struct flash_parameters *p = flash_get_parameters(FLASH_DEV);

	zassert_not_null(p, "flash_get_parameters returned NULL");
	zassert_equal(p->write_block_size, WRITE_UNIT,
		      "write_block_size=%u, expected %u",
		      (unsigned)p->write_block_size, WRITE_UNIT);
	zassert_equal(p->erase_value, 0xFF, "erase_value=0x%02x, expected 0xff",
		      p->erase_value);
	zassert_equal((uint32_t)SECTOR_SIZE, 1024U, "sector size != 1 KB");
}

/* erase → confirm 0xFF → write pattern → read back → compare → cleanup. */
ZTEST(flash_rw, test_erase_write_read)
{
	static const uint8_t pattern[32] __aligned(4) = {
		0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
		0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF,
		0x0F, 0x1E, 0x2D, 0x3C, 0x4B, 0x5A, 0x69, 0x78,
		0x87, 0x96, 0xA5, 0xB4, 0xC3, 0xD2, 0xE1, 0xF0,
	};
	uint8_t rb[sizeof(pattern)] __aligned(4);

	zassert_ok(flash_erase(FLASH_DEV, TEST_OFFSET, SECTOR_SIZE),
		   "erase failed");

	/* Erased flash must read back as the erase value. */
	zassert_ok(flash_read(FLASH_DEV, TEST_OFFSET, rb, sizeof(rb)),
		   "read after erase failed");
	for (size_t i = 0; i < sizeof(rb); i++) {
		zassert_equal(rb[i], 0xFF, "byte %zu not erased: 0x%02x", i, rb[i]);
	}

	zassert_ok(flash_write(FLASH_DEV, TEST_OFFSET, pattern, sizeof(pattern)),
		   "write failed");
	zassert_ok(flash_read(FLASH_DEV, TEST_OFFSET, rb, sizeof(rb)),
		   "read-back failed");
	zassert_mem_equal(rb, pattern, sizeof(pattern), "read-back mismatch");

	/* Leave the sector erased so re-runs start clean. */
	(void)flash_erase(FLASH_DEV, TEST_OFFSET, SECTOR_SIZE);
}

/* Misaligned offset/length must be rejected (write unit is 8 B). */
ZTEST(flash_rw, test_unaligned_rejected)
{
	uint8_t buf[WRITE_UNIT] __aligned(4) = {0};

	zassert_not_equal(flash_write(FLASH_DEV, TEST_OFFSET, buf, WRITE_UNIT / 2),
			  0, "sub-unit length write should be rejected");
	zassert_not_equal(flash_write(FLASH_DEV, TEST_OFFSET + 1, buf, WRITE_UNIT),
			  0, "unaligned-offset write should be rejected");
}
