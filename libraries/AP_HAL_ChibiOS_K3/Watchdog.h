#pragma once

#include <stdint.h>

/*
  The digital windowed watchdog (DWWD) of MCU_RTI0, the R5F's own watchdog.
  Its device-tree status is "reserved": no Linux driver binds it.

  Written to the register sequence of the RTIv1 driver in chibios-upstream
  PR 788 ("TI AM67: add the RTIv1 WDG driver"), not to the RTIv1 driver in
  modules/ChibiOS-R5F: that one writes the service keys before the enable
  key, which the hardware refuses. Move to WDGD1 once the fork carries the
  PR's driver.

  What an expiry does on this board, as measured on a T3 Gemstone O1:
  nothing is reset. The RESET reaction drives nothing at all. The NMI
  reaction, used here as Linux rti_wdt uses it, latches MCU ESM pin 85
  (mcu_rti0), but the boot firmware leaves the MCU ESM disabled, so that
  goes no further either: the firmware keeps running with its main loop
  stopped and Linux carries on. What is left is the record: WDSTATUS reads
  expired (bit 1), from Linux too, until the next reset. A Linux reboot
  resets MCU_RTI0, so a running watchdog is never carried into the next boot.

  - Once enabled, the watchdog cannot be disabled or given a new timeout;
    only a reset stops it.
  - The timeout is at most 1342 ms (12-bit preload of 2^13 RTICLK ticks,
    RTICLK 25 MHz).
  - A wrong service key sequence is a violation that triggers the reaction
    as an expiry does, so watchdog_pat() writes the two keys with the
    kernel locked.
*/

namespace ChibiOS_K3
{
// Longest timeout the preload can express, rounded down.
static const uint32_t WATCHDOG_MAX_TIMEOUT_MS = 1342;

// Arms the watchdog with the NMI reaction. False if the timeout cannot be
// expressed or the hardware refused the enable, and it is then not running;
// also false if it was resumed with another timeout, which it keeps.
bool watchdog_start(uint32_t timeout_ms);
// A firmware started without a reset in between, as remoteproc can, finds
// the watchdog of the previous one still running. If so, services it from
// now on and returns true. Call it as early in boot as possible.
bool watchdog_resume();
bool watchdog_running();
// Services the watchdog if it was started or resumed, otherwise does
// nothing: service keys written before the enable make the enable fail.
void watchdog_pat();
// Raw WDSTATUS: bit 1 expired, 2 key sequence, 3 time window, 4 end time,
// 5 start time violation.
uint32_t watchdog_status();
}
