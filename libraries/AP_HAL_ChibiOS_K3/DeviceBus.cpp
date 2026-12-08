#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "DeviceBus.h"
#include "hwdef/boot/trace.h"

using namespace ChibiOS_K3;

extern const AP_HAL::HAL& hal;

/*
  Bus-thread tick. CH_CFG_ST_FREQUENCY is 1000 with CH_CFG_ST_TIMEDELTA 0
  (periodic systick), so 1ms is the finest sleep this kernel can express and
  therefore the ceiling on callback rate as well as the jitter floor. A 1 kHz
  gyro callback lands at 1 kHz +/-1ms of phase noise, which the INS backends
  tolerate (they timestamp from their own FIFO), but it is the reason this
  cannot go faster without moving to tickless mode.
*/
static const uint32_t BUS_TICK_US = 1000;
static const uint32_t BUS_THREAD_STACK = 2048;

bool DeviceBus::start_thread()
{
    if (_thread_started) {
        return true;
    }
    if (!hal.scheduler->thread_create(
            FUNCTOR_BIND_MEMBER(&DeviceBus::thread_loop, void),
            _name, BUS_THREAD_STACK,
            _thread_base, _thread_priority)) {
        trace_printf("%s: thread create FAILED, periodic callbacks dead\n", _name);
        return false;
    }
    _thread_started = true;
    trace_printf("%s: thread started (tick=%uus prio=+%u)\n",
                 _name, BUS_TICK_US, (uint32_t)_thread_priority);
    return true;
}

void DeviceBus::thread_loop()
{
    while (true) {
        const uint32_t now_us = AP_HAL::micros();

        for (uint8_t i = 0; i < _num_cb; i++) {
            Callback &c = _cb[i];
            if (!c.active) {
                continue;
            }
            // Signed compare so this stays correct across micros() wrapping.
            if ((int32_t)(now_us - c.next_usec) < 0) {
                continue;
            }
            /*
              Schedule from now rather than next_usec += period: if a callback
              overruns its period, accumulating the deficit would make it run back-to-back
              forever and monopolise the bus lock.
            */
            c.next_usec = now_us + c.period_usec;
            {
                WITH_SEMAPHORE(semaphore);
                c.cb();
            }
        }

        hal.scheduler->delay_microseconds(BUS_TICK_US);
    }
}

AP_HAL::Device::PeriodicHandle DeviceBus::register_periodic_callback(
    uint32_t period_usec, AP_HAL::Device::PeriodicCb cb)
{
    if (_num_cb >= MAX_CALLBACKS) {
        trace_printf("%s: periodic callback table full (%u), request ignored\n",
                     _name, (uint32_t)MAX_CALLBACKS);
        return nullptr;
    }
    if (!start_thread()) {
        return nullptr;
    }

    Callback &c = _cb[_num_cb];
    c.cb = cb;
    c.period_usec = period_usec;
    c.next_usec = AP_HAL::micros() + period_usec;
    c.active = true;
    _num_cb++;

    if (period_usec < BUS_TICK_US) {
        trace_printf("%s: callback asked for %uus, bus tick is %uus -- rate "
                     "capped by CH_CFG_ST_FREQUENCY\n",
                     _name, period_usec, BUS_TICK_US);
    }
    return (AP_HAL::Device::PeriodicHandle)&c;
}

bool DeviceBus::adjust_periodic_callback(AP_HAL::Device::PeriodicHandle h,
                                         uint32_t period_usec)
{
    for (uint8_t i = 0; i < _num_cb; i++) {
        if ((AP_HAL::Device::PeriodicHandle)&_cb[i] == h) {
            _cb[i].period_usec = period_usec;
            return true;
        }
    }
    return false;
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3
