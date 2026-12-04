#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "UARTDriver.h"
#include "k3_xhal.h"
#include "hwdef/boot/trace.h"

using namespace ChibiOS_K3;

// Queue sizes when begin() is not given any.
static constexpr uint16_t DEFAULT_RX_SPACE = 512;
static constexpr uint16_t DEFAULT_TX_SPACE = 512;

UARTDriver::UARTDriver(void *uart) :
    _uart(uart),
    _buffers(false),
    _initialized(false),
    _begin_count(0),
    _write_trace_count(0)
{
}

void UARTDriver::_begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace)
{
    // The queues are sized once, by the first begin(); k3_uart_start() binds
    // them on its first call and only changes the baud rate after that.
    // Allocated rather than static so an unused instance costs no RAM.
    uint8_t *rx_buf = nullptr;
    uint8_t *tx_buf = nullptr;
    uint16_t rx_size = 0;
    uint16_t tx_size = 0;
    if (!_buffers) {
        rx_size = (rxSpace != 0) ? rxSpace : DEFAULT_RX_SPACE;
        tx_size = (txSpace != 0) ? txSpace : DEFAULT_TX_SPACE;
        rx_buf = NEW_NOTHROW uint8_t[rx_size];
        tx_buf = NEW_NOTHROW uint8_t[tx_size];
        if ((rx_buf == nullptr) || (tx_buf == nullptr)) {
            delete[] rx_buf;
            delete[] tx_buf;
            trace_printf("AP-K3: UART begin: out of memory\n");
            return;
        }
        _buffers = true;
    }

    _initialized = k3_uart_start((k3_uart_t *)_uart, baud,
                                 rx_buf, rx_size, tx_buf, tx_size);
    if (_begin_count < 255) {
        _begin_count++;
    }
    // Traced every time (not just the first few) since AP_SerialManager/
    // GCS_MAVLINK call begin() up to 4 times during boot (console init,
    // per-port init, and GCS_MAVLINK::init()'s SiK-wake sequence begins it
    // twice more) and repeat calls are cheap/rare enough not to be
    // "high-frequency loop" spam.
    trace_printf("AP-K3: UART begin #%u baud=%u %s\n",
                 (uint32_t)_begin_count, baud, _initialized ? "ok" : "FAILED");
}

size_t UARTDriver::_write(const uint8_t *buffer, size_t size)
{
    if (!_initialized) {
        return 0;
    }

    const bool do_trace = (_write_trace_count < 8);
    uint32_t space_before = 0;
    if (do_trace) {
        space_before = txspace();
    }

    // Non-blocking write, per the AP_HAL contract: callers (GCS_MAVLink in
    // particular) check txspace() first and cope with a short write. A
    // blocking write once deadlocked the entire vehicle main loop the first
    // time a burst outgrew the TX queue.
    const size_t accepted = k3_uart_write((k3_uart_t *)_uart, buffer, size);

    if (do_trace) {
        _write_trace_count++;
        trace_printf("AP-K3: UART write #%u req=%u txspace_before=%u accepted=%u\n",
                     (uint32_t)_write_trace_count, (uint32_t)size,
                     space_before, (uint32_t)accepted);
    }

    return accepted;
}

ssize_t UARTDriver::_read(uint8_t *buffer, uint16_t count)
{
    return (ssize_t)k3_uart_read((k3_uart_t *)_uart, buffer, count);
}

void UARTDriver::_end()
{
    k3_uart_stop((k3_uart_t *)_uart);
    _initialized = false;
}

void UARTDriver::_flush()
{
    // Interrupt-driven: the TX queue drains on its own.
}

uint32_t UARTDriver::_available()
{
    return (uint32_t)k3_uart_rx_available((k3_uart_t *)_uart);
}

bool UARTDriver::_discard_input()
{
    if (!_initialized) {
        return false;
    }
    k3_uart_rx_discard((k3_uart_t *)_uart);
    return true;
}

bool UARTDriver::is_initialized()
{
    return _initialized;
}

bool UARTDriver::tx_pending()
{
    return k3_uart_tx_pending((k3_uart_t *)_uart) > 0;
}

uint32_t UARTDriver::txspace()
{
    return (uint32_t)k3_uart_tx_space((k3_uart_t *)_uart);
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3
