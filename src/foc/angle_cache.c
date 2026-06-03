/*
 * Copyright (c) 2026 YI JIN <jinyi_2001@foxmail.com>
 * SPDX-License-Identifier: Apache-2.0
 */

#include "angle_cache.h"

#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor/ams_as5047p.h>
#include <zephyr/irq.h>

#include "arm_math.h"  /* arm_sin_cos_f32 */

static const struct device *g_enc;
static uint8_t g_pole_pairs;

/*
 * Pre-computed sin/cos of the electrical angle, updated in the SPI DMA
 * completion ISR (lower priority than the FOC OVF ISR).
 *
 * Write is protected with irq_lock() so the FOC ISR (higher priority) can
 * never observe a partially-updated pair.  The reader (FOC ISR) needs no
 * lock: irq_lock in the writer guarantees either the full old or full new
 * values are visible.
 */
static volatile float g_sin_e;
static volatile float g_cos_e;

/*
 * compute_and_store() - 将机械角度转换为电角度并缓存 sin/cos 值
 *
 * @mech_deg: 机械角度，单位度，范围 [0, 360)
 *
 * 将机械角 × 极对数得到电角度，归一化至 [0, 360) 后调用
 * arm_sin_cos_f32() 计算 sin/cos，并在 irq_lock 保护下原子写入
 * g_sin_e / g_cos_e。
 *
 * 在 SPI DMA 完成 ISR（on_angle_ready）和初始化（angle_cache_init）
 * 中被调用，不应在其他地方直接使用。
 */
static void compute_and_store(float mech_deg)
{
	float elec_deg = mech_deg * (float)g_pole_pairs;

	/* Repeated subtraction: runs at most (pole_pairs − 1) times, avoids
	 * the 14-cycle FDIV that fmodf or the manual cast-divide would use. */
	while (elec_deg >= 360.0f) {
		elec_deg -= 360.0f;
	}

	float s, c;

	arm_sin_cos_f32(elec_deg, &s, &c);

	/* Brief IRQ-lock: two float stores, ~50 ns at 80 MHz. */
	unsigned int key = irq_lock();
	g_sin_e = s;
	g_cos_e = c;
	irq_unlock(key);
}

/*
 * on_angle_ready() - SPI DMA 完成回调，驱动层每次读角完成后触发
 *
 * @mech_deg:  驱动解析出的最新机械角度，单位度
 * @user_data: 注册时传入的用户指针（本模块固定传 NULL，忽略）
 *
 * 由 AS5047P 驱动的 DMA 完成 ISR 调用（优先级低于 FOC OVF ISR）。
 * 直接转发给 compute_and_store()，不做额外处理。
 * 此函数仅供内部回调使用，不对外暴露。
 */
static void on_angle_ready(float mech_deg, void *user_data)
{
	ARG_UNUSED(user_data);
	compute_and_store(mech_deg);
}

/*
 * angle_cache_init() - 初始化角度缓存模块
 *
 * @enc:        AS5047P 编码器设备指针，由 DEVICE_DT_GET 获取
 * @pole_pairs: 电机极对数（1–32），用于机械角→电角度换算
 *
 * 必须在 FOC 启动前调用一次。完成以下工作：
 *   1. 保存 enc 和 pole_pairs 到模块全局变量；
 *   2. 注册 on_angle_ready 回调，后续每次 SPI DMA 完成自动更新缓存；
 *   3. 执行一次阻塞式 sensor_sample_fetch，确保首次 get 前缓存已有效。
 *
 * 调用示例：
 *   angle_cache_init(DEVICE_DT_GET(DT_ALIAS(encoder0)), 4);
 */
void angle_cache_init(const struct device *enc, uint8_t pole_pairs)
{
	g_enc = enc;
	g_pole_pairs = pole_pairs;

	as5047p_set_angle_ready_cb(enc, on_angle_ready, NULL);

	/*
	 * Blocking read: primes async_angle_raw in the driver so the first
	 * angle_cache_get_mech_deg() / angle_cache_get_sincos() return valid
	 * data before any async reads have completed.
	 */
	sensor_sample_fetch(enc);
	compute_and_store(as5047p_mech_deg_isr(enc));
}

/*
 * angle_cache_trigger_read_isr() - 在 ISR 中发起异步 SPI 读角请求
 *
 * 无参数，无返回值。
 *
 * 在 eTMR OVF ISR（FOC 主循环入口）的最开始调用，触发 AS5047P 的
 * DMA 异步读取。读取完成后驱动回调 on_angle_ready，更新 sin/cos 缓存。
 *
 * 若上一帧读取仍在进行（-EBUSY），静默忽略，沿用上一帧缓存值。
 * 未初始化（g_enc == NULL）时为空操作，不崩溃。
 *
 * 调用位置：FOC OVF ISR 最顶部，每个控制周期调用一次。
 */
void angle_cache_trigger_read_isr(void)
{
	if (g_enc != NULL) {
		/*
		 * Ignore -EBUSY: if the previous read is still in-flight (should
		 * not happen at 20 kHz with a ~5 µs SPI sequence) the stale value
		 * is used for one more cycle, which is acceptable.
		 */
		(void)as5047p_read_angle_async(g_enc);
	}
}

/*
 * angle_cache_get_mech_deg() - 读取最新机械角度（可在 ISR 中调用）
 *
 * 返回值：机械角度，单位度，范围 [0, 360)；未初始化时返回 0.0f。
 *
 * 直接调用 as5047p_mech_deg_isr()，读取驱动内部的原子缓存，无需额外锁。
 * 主要用于调试或需要原始机械角度的场合；FOC 控制环路应优先使用
 * angle_cache_get_sincos() 以避免重复的三角运算。
 */
float angle_cache_get_mech_deg(void)
{
	if (g_enc == NULL) {
		return 0.0f;
	}

	return as5047p_mech_deg_isr(g_enc);
}

/*
 * angle_cache_get_sincos() - 读取预计算的电角度 sin/cos（ISR 安全）
 *
 * @sin_e: [out] 电角度的 sin 值，写入调用方提供的 float 变量
 * @cos_e: [out] 电角度的 cos 值，写入调用方提供的 float 变量
 *
 * 从 volatile 全局变量直接读取，无锁。写端（compute_and_store）使用
 * irq_lock 保证两个变量的原子更新，高优先级的 FOC ISR 读到的永远是
 * 同一帧的完整 sin/cos 对。
 *
 * 在 FOC OVF ISR 中每周期调用一次，用于 Clarke/Park 变换：
 *   float s, c;
 *   angle_cache_get_sincos(&s, &c);
 */
void angle_cache_get_sincos(float *sin_e, float *cos_e)
{
	*sin_e = g_sin_e;
	*cos_e = g_cos_e;
}
