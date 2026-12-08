#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/I2CDevice.h>
#include "AP_HAL_ChibiOS_K3_Namespace.h"
#include "DeviceBus.h"

/*
  AP_HAL I2C layer for the AM67/J722S K3 backend, over MCU_I2C0 (I2CD1).

  The only I2C bus the R5F can reach on this board is MCU_I2C0, on 40-pin
  header pins 3 (SDA) and 5 (SCL). Nothing is fitted on it; it is where an
  external compass (usually inside the GPS module) or an ADS1115 for battery
  monitoring is wired. It is numbered bus 1, the number Linux gives it
  (i2c-1), so the bus numbers in the documentation of the Linux port and in
  AP_ADC_ADS1115 apply unchanged.

  Like MCU_MCSPI0, the controller is Linux's until it lets go:

      echo 4900000.i2c | sudo tee /sys/bus/platform/drivers/omap_i2c/unbind

  r5f-spi-release.service does that before it releases the SPI bus, so by the
  time wait_for_imu_bus() returns the I2C bus is free as well. The controller
  is started on the first transfer, not at boot.
*/

class ChibiOS_K3::I2CBus : public ChibiOS_K3::DeviceBus
{
public:
    I2CBus();

    // The bus runs at the lowest clock any device on it has asked for,
    // as in AP_HAL_ChibiOS. Applied on the next transfer.
    void request_clock(uint32_t clock_hz);
    uint32_t clock_hz() const { return _clock_hz; }

    // Caller must hold `semaphore`.
    bool transfer(uint8_t address, const uint8_t *send, uint32_t send_len,
                  uint8_t *recv, uint32_t recv_len, uint32_t timeout_ms);

private:
    bool start();

    uint32_t _clock_hz = 400000;
    uint32_t _applied_clock_hz;     // 0 until the controller is started
    uint32_t _last_start_ms;
    bool _start_failed;
    bool _timeout_reported;
    bool _failure_reported;
};

class ChibiOS_K3::I2CDevice : public AP_HAL::I2CDevice
{
public:
    I2CDevice(ChibiOS_K3::I2CBus &bus, uint8_t busnum, uint8_t address,
              uint32_t bus_clock, uint32_t timeout_ms);

    void set_address(uint8_t address) override { _address = address; }
    void set_retries(uint8_t retries) override { _retries = retries; }
    void set_split_transfers(bool set) override { _split_transfers = set; }

    // One clock for the whole bus, see I2CBus::request_clock().
    bool set_speed(AP_HAL::Device::Speed speed) override { return true; }

    bool transfer(const uint8_t *send, uint32_t send_len,
                  uint8_t *recv, uint32_t recv_len) override;
    bool read_registers_multiple(uint8_t first_reg, uint8_t *recv,
                                 uint32_t recv_len, uint8_t times) override;
    AP_HAL::Semaphore *get_semaphore() override;
    AP_HAL::Device::PeriodicHandle register_periodic_callback(
        uint32_t period_usec, AP_HAL::Device::PeriodicCb cb) override;
    bool adjust_periodic_callback(AP_HAL::Device::PeriodicHandle h,
                                  uint32_t period_usec) override;

private:
    bool transfer_with_retries(const uint8_t *send, uint32_t send_len,
                               uint8_t *recv, uint32_t recv_len);

    ChibiOS_K3::I2CBus &_bus;
    uint8_t _address;
    uint8_t _retries = 2;
    bool _split_transfers;
    uint32_t _timeout_ms;
};

class ChibiOS_K3::I2CDeviceManager : public AP_HAL::I2CDeviceManager
{
public:
    // Bus 1 only, see I2CDevice.h. use_smbus is ignored: the controller has
    // no SMBus mode, and the SMBus battery drivers compute PEC themselves.
    AP_HAL::I2CDevice *get_device_ptr(uint8_t bus, uint8_t address,
                                      uint32_t bus_clock = 400000,
                                      bool use_smbus = false,
                                      uint32_t timeout_ms = 4) override;

    // The header bus is the only one and it is external: compass probing
    // scans it, and nothing on the board itself is wired to it.
    uint32_t get_bus_mask() const override;
    uint32_t get_bus_mask_external() const override;
    uint32_t get_bus_mask_internal() const override { return 0; }
};
