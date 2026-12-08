#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include "AP_HAL_ChibiOS_K3_Namespace.h"
#include "Semaphores.h"

/*
  What the SPI and I2C buses of this backend share: the semaphore every device
  on the bus takes, and the thread that runs the devices' periodic callbacks
  with it held. One thread per bus, as in AP_HAL_ChibiOS, so that a slow bus
  does not hold up the callbacks of another.
*/
class ChibiOS_K3::DeviceBus
{
public:
    // thread_priority is an offset from NORMALPRIO, see Scheduler::thread_create().
    DeviceBus(const char *name, AP_HAL::Scheduler::priority_base thread_base,
              int8_t thread_priority) :
        _name(name),
        _thread_base(thread_base),
        _thread_priority(thread_priority)
    {}

    ChibiOS_K3::Semaphore semaphore;

    AP_HAL::Device::PeriodicHandle register_periodic_callback(
        uint32_t period_usec, AP_HAL::Device::PeriodicCb cb);
    bool adjust_periodic_callback(AP_HAL::Device::PeriodicHandle h,
                                  uint32_t period_usec);

private:
    void thread_loop();
    bool start_thread();

    struct Callback {
        AP_HAL::Device::PeriodicCb cb;
        uint32_t period_usec;
        uint32_t next_usec;
        bool     active;
    };

    /*
      Four per bus is enough for every device this board can populate and
      keeps the table a fixed cost. Registration happens during driver
      start-up, never in steady state.
    */
    static const uint8_t MAX_CALLBACKS = 4;

    const char *_name;
    const AP_HAL::Scheduler::priority_base _thread_base;
    const int8_t _thread_priority;
    Callback _cb[MAX_CALLBACKS] = {};
    uint8_t  _num_cb = 0;
    bool     _thread_started = false;
};
