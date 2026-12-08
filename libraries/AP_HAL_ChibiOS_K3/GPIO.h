#pragma once

#include <AP_HAL/AP_HAL.h>
#include "AP_HAL_ChibiOS_K3_Namespace.h"

/*
  The board's two user LEDs and the buzzer line, numbered as in the Linux
  hwdef for this board (AP_HAL_Linux/hwdef/t3-gem-o1):

      pin  0  green user LED   MAIN GPIO1 line 52   (gpio 678 on Linux)
      pin  1  red user LED     MAIN GPIO1 line 53   (gpio 679), active low
      pin 26  header GPIO26    MAIN GPIO0 line 36   (gpio 575), pin 37

  Values are logical: 1 lights an LED whatever its polarity, so both LEDs
  share HAL_GPIO_LED_ON.

  These controllers are Linux's: it owns the direction and pad of every line
  on them and uses many of them. The firmware therefore only writes the
  SET_DATA/CLR_DATA registers, which change the bits they are given and
  nothing else, and never the direction register, which would be a
  read-modify-write racing Linux. The lines have to be outputs already: the
  LEDs are, from the device tree (leds-gpio, no trigger), and
  r5f-spi-release.service exports GPIO26 as an output. Linux must leave
  /sys/class/leds/GREEN and RED alone while the firmware runs.
*/

class ChibiOS_K3::GPIO : public AP_HAL::GPIO
{
public:
    void init() override {}
    // Only output is possible; reports once if Linux has not made the line one.
    void pinMode(uint8_t pin, uint8_t output) override;
    uint8_t read(uint8_t pin) override;
    void write(uint8_t pin, uint8_t value) override;
    void toggle(uint8_t pin) override;
    bool valid_pin(uint8_t pin) const override;
    AP_HAL::DigitalSource *channel(uint16_t n) override;
    bool usb_connected(void) override { return false; }
};

class ChibiOS_K3::DigitalSource : public AP_HAL::DigitalSource
{
public:
    DigitalSource(ChibiOS_K3::GPIO &gpio, uint8_t pin) : _gpio(gpio), _pin(pin) {}

    void mode(uint8_t output) override { _gpio.pinMode(_pin, output); }
    uint8_t read() override { return _gpio.read(_pin); }
    void write(uint8_t value) override { _gpio.write(_pin, value); }
    void toggle() override { _gpio.toggle(_pin); }

private:
    ChibiOS_K3::GPIO &_gpio;
    uint8_t _pin;
};
