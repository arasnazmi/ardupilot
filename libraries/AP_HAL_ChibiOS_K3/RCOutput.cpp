#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "RCOutput.h"
#include <ch.h>                // chThdSleepMilliseconds, chSysLockFromISR
#include "k3_xhal.h"           // eHRPWM0/1 (XHAL PWMD1/PWMD2) through the C shim
#include "hwdef/boot/trace.h"  // RemoteProc trace buffer (independent of UART)

using namespace ChibiOS_K3;

// Peripheral indices, the p of k3_epwm_*(). Each eHRPWM backs two channels
// off one shared time base.
enum { P_EPWM0 = 0, P_EPWM1 = 1 };

struct chan_desc {
    uint8_t periph;
    uint8_t output;            // 0 = output A (CMPA), 1 = output B (CMPB)
};
static const chan_desc CHAN[] = {
    { P_EPWM0, 0 },   // ch0 EHRPWM0_A -> pin 29
    { P_EPWM0, 1 },   // ch1 EHRPWM0_B -> pin 8
    { P_EPWM1, 0 },   // ch2 EHRPWM1_A -> pin 31
    { P_EPWM1, 1 },   // ch3 EHRPWM1_B -> pin 33
};

/*
  Time-base clock: 250 MHz / (HSPCLKDIV 10 x CLKDIV 8) = 3.125 MHz, 0.32 us per
  tick. The prescaler reaches it exactly, so the driver does no rescaling, and
  it is the rate the legacy eHRPWM driver ran: TBPRD 62500 at 50 Hz, CMP 3125
  for 1000 us. The 16-bit period holds down to 48 Hz at this rate.
*/
static constexpr uint32_t PWM_TICK_HZ = 3125000U;

static uint32_t us_to_ticks(uint16_t us)
{
    return (uint32_t)us * (PWM_TICK_HZ / 1000U) / 1000U;
}

static uint32_t period_ticks(uint16_t freq_hz)
{
    return PWM_TICK_HZ / freq_hz;
}

void RCOutput::init()
{
    // NUM_CH/NUM_PERIPH are private, so these tables cannot be sized from them
    // directly at file scope. Check the agreement here instead, where the
    // members are visible: a table that disagrees with the counts indexes off
    // the end of the other one, silently, on a live output path.
    static_assert(sizeof(CHAN) / sizeof(CHAN[0]) == NUM_CH,
                  "CHAN table does not match NUM_CH");
    static_assert(NUM_PERIPH == 2, "k3_epwm_*() serves eHRPWM0 and eHRPWM1");
    trace_printf("rcout: init (4 channels, eHRPWM only)\n");
}

/*
  Root-cause fix, 2026-07-30: the only frequency ever hardware-verified on
  this board is 50 Hz (the traditional RC PWM rate every scope check, the
  bench passthrough's cmp<->us math, and standard analog ESCs all assume).
  ArduCopter's own AP_Motors/RC_SPEED init calls set_freq() during
  callbacks->setup() with an ESC-oriented rate (observed on hardware as
  400 Hz) -- a rate this port has never proven correct. Previously this
  was "fixed" after the fact from bench_passthrough.cpp's first tick, which
  left a real window (the whole of setup(), several seconds) where the
  physical pins carried the wrong frequency before anything corrected it.
  That is not acceptable on pins that may have a live ESC.

  Fix moved here instead: refuse any request that is not the
  hardware-verified rate. Nothing above this driver is trusted with
  frequency until a rate other than 50 Hz has actually been scope-verified
  on this hardware -- at that point, raise RCOUTPUT_VERIFIED_FREQ_HZ (and
  update this comment), do not just delete the check.
*/
constexpr uint16_t RCOUTPUT_VERIFIED_FREQ_HZ = 50;

void RCOutput::set_freq(uint32_t chmask, uint16_t freq_hz)
{
    if (freq_hz == 0) {
        return;
    }
    if (freq_hz != RCOUTPUT_VERIFIED_FREQ_HZ) {
        trace_printf("rcout: set_freq(%u) refused, only %u Hz is hardware-verified on this board\n",
                     (uint32_t)freq_hz, (uint32_t)RCOUTPUT_VERIFIED_FREQ_HZ);
        freq_hz = RCOUTPUT_VERIFIED_FREQ_HZ;
    }
    /*
      Idempotence guard, 2026-07-30. Re-running the legacy ehrpwm_start() on a
      peripheral already at this frequency was destructive, not free: it wrote
      TBCTR = 0,
      and resetting the counter part-way through a period stretches or
      truncates that one period while the pulse width stays put, so the
      measured duty jumps for a cycle. A reset landing just after the CMPA
      match roughly doubles the period -> ~5-7% measured where 10% was
      commanded.

      Observed on hardware via the eCAP path (since removed), whose active
      compare went 125000 -> 0 across bench_passthrough's own set_freq(0x3F,
      50) call, a no-op by intent. Note the frequency clamp above runs first,
      so even a *refused* request (AP_Motors asks for 400 then 490 during
      setup) reached this loop and glitched every pin. Nothing above this
      driver should be able to disturb a running output by asking for the
      frequency it already has.
    */
    if (freq_hz == _freq_hz) {
        return;
    }

    _freq_hz = freq_hz;
    // Genuine frequency change: re-program the period of any already-started
    // peripheral referenced by the mask. pwmChangePeriod() writes TBPRD only,
    // the counter and the compare registers are left alone, so the commanded
    // pulse widths carry over. The snapshot follows, or reassert_outputs()
    // would take the new period for an external write.
    for (uint8_t p = 0; p < NUM_PERIPH; p++) {
        bool referenced = false;
        for (uint8_t ch = 0; ch < NUM_CH; ch++) {
            if (((chmask & (1U << ch)) != 0) && (CHAN[ch].periph == p)) {
                referenced = true;
            }
        }
        if (referenced && _p_started[p]) {
            k3_epwm_set_period(p, period_ticks(_freq_hz));
            k3_epwm_snapshot(p);
        }
    }
}

uint16_t RCOutput::get_freq(uint8_t chan)
{
    return (chan < NUM_CH) ? _freq_hz : 0;
}

bool RCOutput::wait_for_timebase(uint8_t p, uint16_t max_tries)
{
    // Counter must advance, else its clock gate never started. max_tries=16
    // (~5 s, the boot-time safe-init path) vs. max_tries=1 (~5ms, the cheap
    // periodic retry_pending() path) -- see ensure_peripheral().
    //
    // Read straight from the register: the driver is not started yet, and
    // starting it is exactly what must not happen on a gated module.
    for (uint16_t tries = 0; tries < max_tries; tries++) {
        uint32_t a = k3_epwm_counter(p);
        chThdSleepMilliseconds(5);
        uint32_t b = k3_epwm_counter(p);
        if (a != b) {
            trace_printf("rcout: periph %u timebase running\n", (uint32_t)p);
            return true;
        }
        if ((tries + 1) < max_tries) {
            chThdSleepMilliseconds(300);
        }
    }
    return false;
}

bool RCOutput::ensure_peripheral(uint8_t p)
{
    if (_p_started[p]) {
        return true;
    }
    // First-ever attempt for this peripheral gets the full bounded wait
    // (boot-time safe-init, nothing else to do yet); a peripheral that
    // already failed once gets a cheap single-shot recheck instead of a
    // permanent latch -- the Linux PWM clock it depends on is commonly
    // enabled well after boot (ArduPilot iBus Port Handoff, section 6),
    // and the ChibiOS demo this was ported from recovers the same way via
    // its own pt_init() retry rather than requiring a reboot.
    const uint16_t max_tries = _p_failed[p] ? 1 : 16;
    if (!wait_for_timebase(p, max_tries)) {
        if (!_p_failed[p]) {
            trace_printf("rcout: periph %u CLOCK TIMEOUT (counter never advanced)\n",
                         (uint32_t)p);
        }
        _p_failed[p] = true;
        return false;
    }
    /*
      Starting programs the time base and both outputs, active high with a
      zero compare: the pins sit low until enable_ch() writes a width. Unlike
      the legacy ehrpwm_start(), the counter is not reset.
    */
    if (!k3_epwm_start(p, PWM_TICK_HZ, period_ticks(_freq_hz))) {
        trace_printf("rcout: periph %u driver start FAILED\n", (uint32_t)p);
        _p_failed[p] = true;
        return false;
    }
    _p_failed[p] = false;
    k3_epwm_snapshot(p);
    _p_started[p] = true;
    trace_printf("rcout: periph %u started (freq=%u)\n",
                 (uint32_t)p, (uint32_t)_freq_hz);
    return true;
}

void RCOutput::retry_pending()
{
    for (uint8_t chan = 0; chan < NUM_CH; chan++) {
        if (!_ch_enabled[chan]) {
            enable_ch(chan);
        }
    }
}

void RCOutput::reassert_outputs()
{
    for (uint8_t p = 0; p < NUM_PERIPH; p++) {
        if (!_p_started[p]) {
            continue;
        }
        bool restore = k3_epwm_changed(p);
        // An output we drive must not be held low by a software force either.
        for (uint8_t chan = 0; chan < NUM_CH; chan++) {
            if ((CHAN[chan].periph == p) && _ch_enabled[chan] &&
                k3_epwm_forced_low(p, CHAN[chan].output)) {
                restore = true;
            }
        }
        if (!restore) {
            continue;
        }
        /*
          Someone else wrote this peripheral after we started it. Re-apply the
          configuration (live reconfiguration: time base and both outputs,
          compares back to zero, counter untouched), then the commanded widths
          and the disabled outputs. All of it lands in the shadow registers
          within microseconds, ahead of the next CTR=ZERO load.
        */
        k3_epwm_reapply(p);
        for (uint8_t chan = 0; chan < NUM_CH; chan++) {
            if (CHAN[chan].periph != p) {
                continue;
            }
            if (_ch_enabled[chan]) {
                hw_set(chan, _pulse_us[chan]);
            } else {
                k3_epwm_disable(p, CHAN[chan].output);
            }
        }
        k3_epwm_snapshot(p);
        _reasserts++;
        if (_reasserts <= 8) {
            trace_printf("rcout: periph %u written externally, configuration restored (%u)\n",
                         (uint32_t)p, (uint32_t)_reasserts);
        }
    }
}

void RCOutput::hw_set(uint8_t chan, uint16_t us)
{
    const chan_desc &c = CHAN[chan];
    k3_epwm_enable(c.periph, c.output, us_to_ticks(us));
}

void RCOutput::enable_ch(uint8_t chan)
{
    if (chan >= NUM_CH) {
        return;                              // ignore out-of-range safely
    }
    if (_ch_enabled[chan]) {
        return;                              // already enabled -- callers
        // (Plane's own servo output,
        // this port's retry_pending())
        // call this every cycle, and
        // re-running the body below
        // unconditionally, trace print
        // included, filled the 16 KiB
        // trace buffer within seconds.
    }
    const chan_desc &c = CHAN[chan];
    if (!ensure_peripheral(c.periph)) {
        // Bounded: retry_pending() calls this repeatedly for a channel
        // whose peripheral clock genuinely never comes up, which would
        // otherwise spam this line forever.
        static uint8_t fail_trace_count;
        if (fail_trace_count < NUM_CH) {
            fail_trace_count++;
            trace_printf("rcout: ch%u NOT enabled (periph %u clock failed)\n",
                         (uint32_t)chan, (uint32_t)c.periph);
        }
        return;                              // do not enable if clock failed
    }
    _ch_enabled[chan] = true;

    uint16_t us = _pulse_us[chan];
    if (us < PWM_MIN_US) {
        us = PWM_MIN_US;
    }
    if (us > PWM_MAX_US) {
        us = PWM_MAX_US;
    }
    _pulse_us[chan] = us;
    hw_set(chan, us);
    trace_printf("rcout: ch%u enabled -> %u us\n", (uint32_t)chan, (uint32_t)us);
}

void RCOutput::disable_ch(uint8_t chan)
{
    if (chan >= NUM_CH) {
        return;
    }
    _ch_enabled[chan] = false;
    const chan_desc &c = CHAN[chan];
    if (_p_started[c.periph]) {
        k3_epwm_disable(c.periph, c.output);
    }
}

void RCOutput::set_exclusive_mask(uint32_t mask)
{
    _exclusive_mask = mask;
    trace_printf("rcout: exclusive mask=0x%x (write() from other modules now dropped)\n",
                 (uint32_t)mask);
}

void RCOutput::write(uint8_t chan, uint16_t period_us)
{
    if (chan >= NUM_CH) {
        return;
    }
    // Q-34: an exclusively-owned channel drops foreign writes outright --
    // including the _pulse_us[] cache, so read() keeps reporting the owner's
    // real commanded value rather than what the loser asked for. See the
    // set_exclusive_mask() comment in RCOutput.h for why ordering cannot
    // substitute for this.
    if ((_exclusive_mask & (1U << chan)) != 0) {
        _foreign_blocked++;
        return;
    }
    hw_write(chan, period_us);
}

void RCOutput::write_exclusive(uint8_t chan, uint16_t period_us)
{
    if (chan >= NUM_CH) {
        return;
    }
    hw_write(chan, period_us);
}

void RCOutput::park_all_disarmed()
{
    /* Only channels that were actually brought up. Writing a peripheral whose
       clock never started is what ensure_peripheral()/_p_failed[] exist to
       refuse, and this runs from an ISR on the way to a core reset -- the
       worst possible place to stall on a dead peripheral.

       ISR context: the I-class driver call under the ISR lock, not hw_write(),
       whose trace and thread-class k3_epwm_enable() are not allowed here. */
    chSysLockFromISR();
    for (uint8_t ch = 0; ch < NUM_CH; ch++) {
        if (_ch_enabled[ch]) {
            _pulse_us[ch] = PWM_MIN_US;
            k3_epwm_enable_i(CHAN[ch].periph, CHAN[ch].output,
                             us_to_ticks(PWM_MIN_US));
        }
    }
    chSysUnlockFromISR();
}

void RCOutput::hw_write(uint8_t chan, uint16_t period_us)
{
    if (period_us < PWM_MIN_US) {
        period_us = PWM_MIN_US;
    }
    if (period_us > PWM_MAX_US) {
        period_us = PWM_MAX_US;
    }
    _pulse_us[chan] = period_us;

    if (!_ch_enabled[chan]) {
        return;
    }
    hw_set(chan, period_us);

    // Diagnostics only, bounded. Once the vehicle main loop is running,
    // SRV_Channels writes every channel every iteration, so an unbounded
    // trace here floods the 16 KiB RemoteProc trace buffer within a few
    // loops and hides everything logged after it (trace.c stops accepting
    // once full). PWM behaviour above is unchanged.
    static uint8_t write_trace_count;
    if (write_trace_count >= 16) {          // ~4 loops x 4 channels
        return;
    }
    write_trace_count++;

    const chan_desc &c = CHAN[chan];
    // cmp_shadow, not the active compare: CMPCTL keeps CMPA/CMPB in shadow
    // mode (load at CTR=ZERO) and a read of the CMPA/CMPB address returns the
    // shadow. Classic eHRPWM exposes no separate active-compare address, so
    // this readback can only ever confirm our own last write -- it cannot
    // prove what the pin is doing. Do not treat it as pin proof.
    trace_printf("rcout: ch%u=%u us EPWM cmp_shadow=%u tbprd=%u\n",
                 (uint32_t)chan, (uint32_t)period_us,
                 (uint32_t)k3_epwm_compare_reg(c.periph, c.output),
                 (uint32_t)k3_epwm_period_reg(c.periph));
}

uint16_t RCOutput::read(uint8_t chan)
{
    return (chan < NUM_CH) ? _pulse_us[chan] : 0;
}

void RCOutput::read(uint16_t *period_us, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        period_us[i] = (i < NUM_CH) ? _pulse_us[i] : 0;
    }
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3
