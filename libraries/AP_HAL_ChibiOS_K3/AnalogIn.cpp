#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "AnalogIn.h"
#include <AP_ADC/AP_ADC_ADS1115.h>
#include "hwdef/boot/trace.h"

using namespace ChibiOS_K3;

extern const AP_HAL::HAL& hal;

// Where AP_ADC_ADS1115 looks for it (ADDR pin to GND, bus 1).
static const uint8_t ADS1115_BUS = 1;
static const uint8_t ADS1115_ADDRESS = 0x48;
static const uint8_t ADS1115_REG_CONFIG = 0x01;
static const uint8_t ADS1115_CHANNELS = 6;

float AnalogSource::read_latest()
{
    return _in.voltage(_pin);
}

bool AnalogSource::set_pin(uint8_t pin)
{
    _pin = pin;
    return true;
}

void AnalogIn::init()
{
    /*
      AP_ADC_ADS1115 does not check that the chip is there: it would poll an
      empty address ten times a second for good. One read of the config
      register decides instead.
    */
    AP_HAL::I2CDevice *dev = hal.i2c_mgr->get_device_ptr(ADS1115_BUS, ADS1115_ADDRESS);
    if (dev == nullptr) {
        return;
    }
    bool found;
    {
        WITH_SEMAPHORE(dev->get_semaphore());
        uint8_t config[2];
        found = dev->read_registers(ADS1115_REG_CONFIG, config, sizeof(config));
    }
    delete dev;

    if (!found) {
        trace_printf("AnalogIn: no ADS1115 at 0x%x on I2C bus %u, analog "
                     "inputs read 0\n", (uint32_t)ADS1115_ADDRESS,
                     (uint32_t)ADS1115_BUS);
        return;
    }

    AP_ADC_ADS1115 *adc = NEW_NOTHROW AP_ADC_ADS1115();
    if (adc == nullptr || !adc->init()) {
        trace_printf("AnalogIn: ADS1115 found, driver start FAILED\n");
        delete adc;
        return;
    }
    _adc = adc;
    trace_printf("AnalogIn: ADS1115 at 0x%x on I2C bus %u, pins 0-%u\n",
                 (uint32_t)ADS1115_ADDRESS, (uint32_t)ADS1115_BUS,
                 (uint32_t)(ADS1115_CHANNELS - 1));
}

AP_HAL::AnalogSource *AnalogIn::channel(int16_t pin)
{
    return NEW_NOTHROW AnalogSource(*this, (uint8_t)pin);
}

bool AnalogIn::valid_analog_pin(uint16_t pin) const
{
    return _adc != nullptr && pin < ADS1115_CHANNELS;
}

float AnalogIn::voltage(uint8_t pin) const
{
    if (!valid_analog_pin(pin)) {
        return 0.0f;
    }
    // Written by the I2C bus thread one float at a time, read here without a
    // lock, as on Linux: a reading is never torn, at worst one cycle old.
    adc_report_s reports[ADS1115_CHANNELS];
    _adc->read(reports, ADS1115_CHANNELS);
    return reports[pin].data * 0.001f;
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3
