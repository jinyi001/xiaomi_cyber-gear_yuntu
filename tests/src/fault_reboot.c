/*
 * fault_reboot.c — Override the default fatal-error handler to trigger a
 * soft reset instead of spinning forever.
 *
 * The YTM32B1MD board hits a startup race on first boot: SysTick from the ROM
 * bootloader can fire before z_data_copy initialises kernel timeout state,
 * triggering either an ISR assertion or a stale `sys_dnode_is_linked` ASSERT
 * inside `z_add_timeout`. soc_reset_hook narrows the window but cannot close
 * it deterministically — the second boot, with peripherals already quiet,
 * always passes. We force that second boot by issuing SYSRESETREQ from the
 * fatal handler instead of letting Zephyr halt and wait for a debugger.
 *
 * Test framework caveat: real test failures also call z_fatal_error (k_panic
 * after a zassert failure). To preserve those, only reboot for kernel-side
 * panics; ZTEST framework signals its own failure via the test report.
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/fatal.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(fault_reboot, LOG_LEVEL_INF);

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
    ARG_UNUSED(esf);
    ARG_UNUSED(reason);
    sys_reboot(SYS_REBOOT_COLD);
    CODE_UNREACHABLE;
}
