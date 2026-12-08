#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "Watchdog.h"
#include <ch.h>

static const uint32_t RTI0_BASE = 0x04880000;
// RTICLK, as TI-SCI reports it for device 131 clock 0 and as measured on
// this board with the RTI counter block (PR 788).
static const uint32_t RTI0_CLOCK_HZ = 25000000;

static const uint32_t RTI_DWDCTRL = 0x90;
static const uint32_t RTI_DWDPRLD = 0x94;
static const uint32_t RTI_WDSTATUS = 0x98;
static const uint32_t RTI_WDKEY = 0x9C;
static const uint32_t RTI_WWDRXNCTRL = 0xA4;
static const uint32_t RTI_WWDSIZECTRL = 0xA8;

static const uint32_t RTI_DWDCTRL_ENABLE = 0xA98559DA;
static const uint32_t RTI_WDKEY_FIRST = 0xE51A;
static const uint32_t RTI_WDKEY_SECOND = 0xA35C;
static const uint32_t RTI_WWDSIZE_100_PERCENT = 0x5;
static const uint32_t RTI_WWDRXN_NMI = 0xA;
static const uint32_t RTI_DWD_PRESCALE = 8192;
static const uint32_t RTI_DWDPRLD_MAX = 0xFFF;

static bool armed;

static volatile uint32_t &rti(uint32_t offset)
{
    return *(volatile uint32_t *)(RTI0_BASE + offset);
}

bool ChibiOS_K3::watchdog_start(uint32_t timeout_ms)
{
    // (DWDPRLD + 1) units of 2^13 ticks, rounded down so that the watchdog
    // never waits longer than asked.
    const uint64_t units = ((uint64_t)timeout_ms * RTI0_CLOCK_HZ) /
                           (1000ULL * RTI_DWD_PRESCALE);
    if (units == 0 || units > RTI_DWDPRLD_MAX + 1) {
        return false;
    }
    const uint32_t prld = (uint32_t)units - 1;

    if (watchdog_running()) {
        // Resumed from the previous firmware: its timeout is fixed.
        armed = true;
        watchdog_pat();
        return rti(RTI_DWDPRLD) == prld;
    }

    rti(RTI_DWDPRLD) = prld;
    // Servicing is accepted anywhere in the period.
    rti(RTI_WWDSIZECTRL) = RTI_WWDSIZE_100_PERCENT;
    rti(RTI_WWDRXNCTRL) = RTI_WWDRXN_NMI;
    // The enable key comes last: with the service keys written first the
    // hardware refuses it (WDSTATUS 0x28).
    rti(RTI_DWDCTRL) = RTI_DWDCTRL_ENABLE;
    if (rti(RTI_DWDCTRL) != RTI_DWDCTRL_ENABLE) {
        return false;
    }
    armed = true;
    return true;
}

bool ChibiOS_K3::watchdog_resume()
{
    if (!watchdog_running()) {
        return false;
    }
    armed = true;
    watchdog_pat();
    return true;
}

bool ChibiOS_K3::watchdog_running()
{
    return rti(RTI_DWDCTRL) == RTI_DWDCTRL_ENABLE;
}

void ChibiOS_K3::watchdog_pat()
{
    if (!armed) {
        return;
    }
    // The main thread and the timer thread both service it; two sequences
    // interleaving would be a key violation.
    chSysLock();
    rti(RTI_WDKEY) = RTI_WDKEY_FIRST;
    rti(RTI_WDKEY) = RTI_WDKEY_SECOND;
    chSysUnlock();
}

uint32_t ChibiOS_K3::watchdog_status()
{
    return rti(RTI_WDSTATUS);
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3
