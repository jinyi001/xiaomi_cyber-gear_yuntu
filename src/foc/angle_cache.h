/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * AS5047P angle cache: a background thread reads the encoder over SPI and
 * stores the result so the FOC ISR can fetch it without blocking.
 */

#ifndef APP_FOC_ANGLE_CACHE_H_
#define APP_FOC_ANGLE_CACHE_H_

#include <zephyr/device.h>

/**
 * @brief Start the background angle-reader thread.
 *
 * @param enc  AS5047P sensor device (must be ready before calling)
 */
void angle_cache_start(const struct device *enc);

/**
 * @brief Read the latest mechanical angle in degrees [0, 360).
 *
 * Safe to call from ISR context — the return value is a copy of an
 * atomically-written 32-bit word.
 */
float angle_cache_get_mech_deg(void);

#endif /* APP_FOC_ANGLE_CACHE_H_ */
