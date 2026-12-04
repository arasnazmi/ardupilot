#pragma once

#include <AP_HAL/AP_HAL.h>
#include "AP_HAL_ChibiOS_K3_Namespace.h"

/*
  UARTDriver for the AM67/K3 board: a buffered XHAL SIO (interrupt-fed input
  and output queues in front of the UART FIFO), through the k3_uart interface
  of k3_xhal.h. The port is held opaquely so no ChibiOS header is needed here.

  Writes are non-blocking: callers check txspace() and cope with a short write.
*/
class ChibiOS_K3::UARTDriver : public AP_HAL::UARTDriver
{
public:
    explicit UARTDriver(void *uart);

    bool is_initialized() override;
    bool tx_pending() override;
    uint32_t txspace() override;

protected:
    void _begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace) override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buffer, uint16_t count) override;
    void _end() override;
    void _flush() override;
    uint32_t _available() override;
    bool _discard_input() override;

private:
    void *_uart;        // k3_uart_t
    bool _buffers;      // queues allocated, by the first begin()
    bool _initialized;
    // TX diagnostics: bounded, first-few-calls-only (see .cpp). Not a
    // behavior change -- purely for tracing the TX path over trace0.
    uint8_t _begin_count;
    uint8_t _write_trace_count;
};
