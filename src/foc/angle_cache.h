/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 *
 * AS5047P angle cache: ISR-driven pipelined reads replace the old background
 * thread, cutting angle staleness from ~500 µs to one FOC period (~50 µs).
 *
 * Usage in the FOC OVF ISR:
 *   1. angle_cache_get_sincos()        — read pre-computed sin/cos from previous cycle
 *   2. ... FOC computation + shadow-reg update ...
 *   3. angle_cache_trigger_read_isr()  — kick off read for the next cycle
 */

#ifndef APP_FOC_ANGLE_CACHE_H_
#define APP_FOC_ANGLE_CACHE_H_

#include <zephyr/device.h>

/**
 * @brief Initialise the angle cache and prime it with a blocking read.
 *
 * Must be called once from thread context before FOC starts.  Stores a valid
 * angle AND pre-computes sin/cos of the electrical angle so both getters are
 * immediately usable from the first FOC ISR.
 *
 * @param enc        AS5047P sensor device (must be ready)
 * @param pole_pairs Electrical-to-mechanical ratio (e.g. 4 for an 8-pole motor)
 */
void angle_cache_init(const struct device *enc, uint8_t pole_pairs);

/**
 * @brief Trigger a non-blocking angle read (ISR-safe).
 *
 * Starts the AS5047P 2-frame SPI sequence via DMA.  The result will be
 * available ~5 µs later and is retrieved by the next angle_cache_get_mech_deg()
 * call (one FOC period later, pipeline delay = 1 period = 50 µs).
 *
 * Call once per FOC period, typically at the end of the OVF ISR after shadow
 * registers have been updated.  No-op if no encoder device was registered.
 */
void angle_cache_trigger_read_isr(void);

/**
 * @brief Read the latest mechanical angle in degrees [0, 360).
 *
 * Returns the angle stored by the last completed async read.  Safe to call
 * from ISR context — the underlying value is an atomically-written word.
 */
float angle_cache_get_mech_deg(void);

/**
 * @brief Get pre-computed sin and cos of the electrical angle (ISR-safe).
 *
 * Values are computed in the SPI DMA completion ISR (lower priority than the
 * FOC OVF ISR), so arm_sin_cos_f32 never runs in the FOC hot path.
 * The pair is written atomically under irq_lock; reads are always consistent.
 */
void angle_cache_get_sincos(float *sin_e, float *cos_e);

#endif /* APP_FOC_ANGLE_CACHE_H_ */
