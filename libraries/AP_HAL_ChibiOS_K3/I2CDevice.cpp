#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "I2CDevice.h"
#include <AP_Math/AP_Math.h>
#include "k3_xhal.h"
#include "hwdef/boot/trace.h"

using namespace ChibiOS_K3;

extern const AP_HAL::HAL& hal;

// The header bus, numbered as Linux numbers it (i2c-1).
static const uint8_t I2C_BUS_NUMBER = 1;

/*
  Below the main thread (NORMALPRIO+10), as stock AP_HAL_ChibiOS runs its I2C
  threads: what hangs off this bus (an external compass, a battery ADC) is
  sampled at 10-100 Hz and can wait for a main loop iteration, while a
  transfer of a few bytes at 400 kHz still takes longer than the IMU's whole
  FIFO poll on the SPI bus. The thread sleeps for the duration of a transfer,
  the controller is interrupt driven.
*/
static const int8_t BUS_THREAD_PRIORITY = 6;

// How often a controller that would not start is tried again.
static const uint32_t START_RETRY_MS = 1000;

static const uint32_t MAX_CLOCK_HZ = 400000;

static I2CBus i2c_bus;

/*===========================================================================*/
/* I2CBus                                                                    */
/*===========================================================================*/

I2CBus::I2CBus() :
    DeviceBus("i2c_bus", AP_HAL::Scheduler::PRIORITY_I2C, BUS_THREAD_PRIORITY)
{
}

void I2CBus::request_clock(uint32_t clock_hz)
{
    if (clock_hz > 0 && clock_hz < _clock_hz) {
        _clock_hz = clock_hz;
    }
}

bool I2CBus::start()
{
    if (_applied_clock_hz == _clock_hz && k3_i2c0_is_started()) {
        return true;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (_start_failed && now_ms - _last_start_ms < START_RETRY_MS) {
        return false;
    }
    _last_start_ms = now_ms;

    if (!k3_i2c0_start(_clock_hz)) {
        if (!_start_failed) {
            /* init_error is the driver's I2C_INIT_*: 1 the controller did not
               come out of reset (Linux still has it, or its clock is off),
               4 a slave holds the bus, 3 the clock is unreachable. */
            trace_printf("i2c_bus: start at %u Hz FAILED (init_error=%u), "
                         "retrying every %u ms\n",
                         _clock_hz, k3_i2c0_init_error(), START_RETRY_MS);
        }
        _start_failed = true;
        return false;
    }
    if (_start_failed || _applied_clock_hz != _clock_hz) {
        trace_printf("i2c_bus: started at %u Hz\n", _clock_hz);
    }
    _start_failed = false;
    _applied_clock_hz = _clock_hz;
    return true;
}

bool I2CBus::transfer(uint8_t address, const uint8_t *send, uint32_t send_len,
                      uint8_t *recv, uint32_t recv_len, uint32_t timeout_ms)
{
    if (!start()) {
        return false;
    }

    switch (k3_i2c0_transfer(address, send, send_len, recv, recv_len, timeout_ms)) {
    case K3_I2C_OK:
        return true;
    case K3_I2C_NACK:
        // Normal while probing for devices that are not there.
        return false;
    case K3_I2C_TIMEOUT:
        if (!_timeout_reported) {
            trace_printf("i2c_bus: transfer to 0x%x timed out after %u ms "
                         "(reported once)\n", (uint32_t)address, timeout_ms);
            _timeout_reported = true;
        }
        return false;
    case K3_I2C_FAILED:
    default:
        if (!_failure_reported) {
            trace_printf("i2c_bus: transfer to 0x%x failed: bus error, lost "
                         "arbitration or bus busy (reported once)\n",
                         (uint32_t)address);
            _failure_reported = true;
        }
        return false;
    }
}

/*===========================================================================*/
/* I2CDevice                                                                 */
/*===========================================================================*/

I2CDevice::I2CDevice(I2CBus &bus, uint8_t busnum, uint8_t address,
                     uint32_t bus_clock, uint32_t timeout_ms) :
    _bus(bus),
    _address(address),
    _timeout_ms(timeout_ms)
{
    set_device_bus(busnum);
    set_device_address(address);
    _bus.request_clock(MIN(bus_clock, MAX_CLOCK_HZ));
}

bool I2CDevice::transfer_with_retries(const uint8_t *send, uint32_t send_len,
                                      uint8_t *recv, uint32_t recv_len)
{
    // Twice the time the bytes take on the wire, at least _timeout_ms, as in
    // AP_HAL_ChibiOS.
    const uint32_t wire_ms = 1 + 2 * (((8 * 1000000UL / _bus.clock_hz()) *
                                       (send_len + recv_len)) / 1000);
    const uint32_t timeout_ms = MAX(wire_ms, _timeout_ms);

    for (uint8_t i = 0; i <= _retries; i++) {
        if (_bus.transfer(_address, send, send_len, recv, recv_len, timeout_ms)) {
            return true;
        }
    }
    return false;
}

bool I2CDevice::transfer(const uint8_t *send, uint32_t send_len,
                         uint8_t *recv, uint32_t recv_len)
{
    if (send == nullptr) {
        send_len = 0;
    }
    if (recv == nullptr) {
        recv_len = 0;
    }
    if (send_len == 0 && recv_len == 0) {
        return false;
    }

    if (_split_transfers && send_len > 0 && recv_len > 0) {
        /*
          A STOP between the write and the read instead of a repeated START,
          for devices that cannot take a repeated START (see
          AP_HAL::I2CDevice::set_split_transfers()).
        */
        return transfer_with_retries(send, send_len, nullptr, 0) &&
               transfer_with_retries(nullptr, 0, recv, recv_len);
    }
    return transfer_with_retries(send, send_len, recv, recv_len);
}

bool I2CDevice::read_registers_multiple(uint8_t first_reg, uint8_t *recv,
                                        uint32_t recv_len, uint8_t times)
{
    // Not supported, as in AP_HAL_ChibiOS.
    return false;
}

AP_HAL::Semaphore *I2CDevice::get_semaphore()
{
    return &_bus.semaphore;
}

AP_HAL::Device::PeriodicHandle I2CDevice::register_periodic_callback(
    uint32_t period_usec, AP_HAL::Device::PeriodicCb cb)
{
    return _bus.register_periodic_callback(period_usec, cb);
}

bool I2CDevice::adjust_periodic_callback(AP_HAL::Device::PeriodicHandle h,
        uint32_t period_usec)
{
    return _bus.adjust_periodic_callback(h, period_usec);
}

/*===========================================================================*/
/* I2CDeviceManager                                                          */
/*===========================================================================*/

AP_HAL::I2CDevice *I2CDeviceManager::get_device_ptr(uint8_t bus, uint8_t address,
        uint32_t bus_clock,
        bool use_smbus,
        uint32_t timeout_ms)
{
    if (bus != I2C_BUS_NUMBER) {
        return nullptr;
    }
    return NEW_NOTHROW I2CDevice(i2c_bus, bus, address, bus_clock, timeout_ms);
}

uint32_t I2CDeviceManager::get_bus_mask() const
{
    return 1U << I2C_BUS_NUMBER;
}

uint32_t I2CDeviceManager::get_bus_mask_external() const
{
    return 1U << I2C_BUS_NUMBER;
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3
