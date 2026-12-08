#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "GPIO.h"
#include "hwdef/boot/trace.h"

using namespace ChibiOS_K3;

extern const AP_HAL::HAL& hal;

/*
  TI DaVinci GPIO controller, as MAIN GPIO0/1 implement it: 32 lines per
  register set, one set every 0x28 bytes from 0x10. Direction 0 is output.
*/
static const uint32_t MAIN_GPIO0_BASE = 0x00600000;
static const uint32_t MAIN_GPIO1_BASE = 0x00601000;
static const uint32_t GPIO_DIR = 0x00;
static const uint32_t GPIO_OUT_DATA = 0x04;
static const uint32_t GPIO_SET_DATA = 0x08;
static const uint32_t GPIO_CLR_DATA = 0x0C;

struct PinDesc {
    uint8_t pin;
    uint32_t controller;
    uint8_t line;
    bool active_low;
    const char *name;
};

static const PinDesc pins[] = {
    {  0, MAIN_GPIO1_BASE, 52, false, "green LED" },
    {  1, MAIN_GPIO1_BASE, 53, true,  "red LED" },
    { 26, MAIN_GPIO0_BASE, 36, false, "GPIO26" },
};

static const PinDesc *find_pin(uint8_t pin)
{
    for (const PinDesc &p : pins) {
        if (p.pin == pin) {
            return &p;
        }
    }
    return nullptr;
}

static volatile uint32_t &reg(const PinDesc &p, uint32_t offset)
{
    const uint32_t set = p.controller + 0x10 + (p.line / 32U) * 0x28;
    return *(volatile uint32_t *)(set + offset);
}

static uint32_t mask(const PinDesc &p)
{
    return 1U << (p.line % 32U);
}

void GPIO::pinMode(uint8_t pin, uint8_t output)
{
    const PinDesc *p = find_pin(pin);
    if (p == nullptr) {
        return;
    }
    if (output != HAL_GPIO_OUTPUT) {
        trace_printf("gpio: pin %u (%s) is output only, input mode ignored\n",
                     (uint32_t)pin, p->name);
        return;
    }
    if ((reg(*p, GPIO_DIR) & mask(*p)) != 0) {
        trace_printf("gpio: pin %u (%s) is not an output, writes will not "
                     "reach it: is r5f-spi-release.service running?\n",
                     (uint32_t)pin, p->name);
    }
}

uint8_t GPIO::read(uint8_t pin)
{
    const PinDesc *p = find_pin(pin);
    if (p == nullptr) {
        return 0;
    }
    // What is being driven: the input buffer of these pads may be off.
    const bool high = (reg(*p, GPIO_OUT_DATA) & mask(*p)) != 0;
    return high != p->active_low;
}

void GPIO::write(uint8_t pin, uint8_t value)
{
    const PinDesc *p = find_pin(pin);
    if (p == nullptr) {
        return;
    }
    const bool high = (value != 0) != p->active_low;
    reg(*p, high ? GPIO_SET_DATA : GPIO_CLR_DATA) = mask(*p);
}

void GPIO::toggle(uint8_t pin)
{
    write(pin, !read(pin));
}

bool GPIO::valid_pin(uint8_t pin) const
{
    return find_pin(pin) != nullptr;
}

AP_HAL::DigitalSource *GPIO::channel(uint16_t n)
{
    if (n > UINT8_MAX || !valid_pin(n)) {
        return nullptr;
    }
    return NEW_NOTHROW DigitalSource(*this, n);
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3
