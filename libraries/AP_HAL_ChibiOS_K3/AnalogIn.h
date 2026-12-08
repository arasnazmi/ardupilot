#pragma once

#include <AP_HAL/AP_HAL.h>
#include "AP_HAL_ChibiOS_K3_Namespace.h"

class AP_ADC_ADS1115;

/*
  Analog inputs from an ADS1115 on the header I2C bus, as on the Linux port
  of this board (AP_HAL_Linux's AnalogIn_ADS1115): the R5F has no ADC pin of
  its own on the header.

  Pins are the ADS1115 channels AP_ADC_ADS1115 cycles through, at address
  0x48 on bus 1:
      0  AIN1 - AIN3     2  AIN0 - GND     4  AIN2 - GND
      1  AIN2 - AIN3     3  AIN1 - GND     5  AIN3 - GND
  in volts, range +/-4.096 V, each pin refreshed every 0.6 s. For a battery,
  BATT_MONITOR=4 with BATT_VOLT_PIN/BATT_CURR_PIN set to the channels the
  divider and the current sensor are wired to.

  The ADS1115 is looked for once, before vehicle setup(); without one every
  pin reads 0 and valid_analog_pin() is false.
*/

class ChibiOS_K3::AnalogSource : public AP_HAL::AnalogSource
{
public:
    AnalogSource(ChibiOS_K3::AnalogIn &in, uint8_t pin) : _in(in), _pin(pin) {}

    float read_average() override { return read_latest(); }
    float read_latest() override;
    bool set_pin(uint8_t pin) override;
    float voltage_average() override { return read_latest(); }
    float voltage_latest() override { return read_latest(); }
    float voltage_average_ratiometric() override { return read_latest(); }

private:
    ChibiOS_K3::AnalogIn &_in;
    uint8_t _pin;
};

class ChibiOS_K3::AnalogIn : public AP_HAL::AnalogIn
{
public:
    void init() override;
    AP_HAL::AnalogSource *channel(int16_t pin) override;
    bool valid_analog_pin(uint16_t pin) const override;

    // No measurement of the 5 V rail (HAL_HAVE_BOARD_VOLTAGE is 0).
    float board_voltage(void) override { return 5.0f; }

    // Latest reading of an ADS1115 channel in volts, 0 if there is none.
    float voltage(uint8_t pin) const;

private:
    AP_ADC_ADS1115 *_adc;
};
