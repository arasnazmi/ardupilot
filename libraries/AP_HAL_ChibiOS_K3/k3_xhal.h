#pragma once

/*
  C interface to the ChibiOS XHAL drivers this backend uses.

  XHAL's headers are C only: the generated xxxObjectInit() inlines return an
  implicit void * conversion, which C++ rejects, so hal.h cannot be included
  from a .cpp file. Everything that needs XHAL goes through here instead; the
  implementation, k3_xhal.c, is the one translation unit of this backend that
  includes hal.h. RT's ch.h is C++ clean and is used directly.

  Nothing here takes a lock on behalf of the caller unless it says so.
*/

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* halInit(), before chSysInit(). */
void k3_hal_init(void);

/*
  MCU_MCSPI0 (SPID1). One controller; chip select n is McSPI channel n.

  k3_spi0_start() starts the driver, or reconfigures it if it is already
  running. The first start also muxes the pads of the two onboard devices
  (CS1 barometer, CS3 IMU) and drives the IMU enable line, which the XHAL SPI
  driver leaves to the board. mode is the SPI mode number 0..3. Returns false
  if the controller did not come out of reset, typically because Linux still
  has omap2_mcspi bound to 4b00000.spi, or if the driver refused the
  configuration. Callers serialise through the bus semaphore.
*/
bool k3_spi0_start(uint8_t cs_channel, uint8_t mode, uint32_t speed_hz);
void k3_spi0_stop(void);
bool k3_spi0_is_started(void);
void k3_spi0_select(void);
void k3_spi0_unselect(void);
/* One polled frame. Returns false if CHSTAT never reported ready, in which
   case *in is 0, the same value a slave can legitimately answer. */
bool k3_spi0_exchange(uint8_t out, uint8_t *in);
/* McSPI register read, for diagnostics. channel only matters for the
   per-channel registers (CHCONF, CHSTAT, CHCTRL). */
typedef enum {
    K3_SPI_HL_SYSCONFIG,
    K3_SPI_SYSCONFIG,
    K3_SPI_IRQSTATUS,
    K3_SPI_MODULCTRL,
    K3_SPI_CHCONF,
    K3_SPI_CHSTAT,
    K3_SPI_CHCTRL,
} k3_spi_reg_t;
uint32_t k3_spi0_reg(k3_spi_reg_t reg, unsigned channel);

/*
  MCU_I2C0 (I2CD1), 40-pin header pins 3 (SDA) and 5 (SCL), interrupt driven.

  k3_i2c0_start() starts the driver at frequency_hz, or reprograms the SCL
  timing if it is already running. The first start also muxes the two pads,
  with the internal pull-ups on. Returns false if the controller did not come
  out of reset (Linux still has omap_i2c bound to 4900000.i2c, or the module
  clock is off), if a slave holds the bus, or if the rate is unreachable;
  k3_i2c0_init_error() then gives the reason, one of the driver's I2C_INIT_*.

  k3_i2c0_transfer() writes send_len bytes, then reads recv_len bytes after a
  repeated START, one STOP at the end; either length may be zero, not both.
  A transfer that times out leaves the controller locked: it is restarted
  before the next one. Callers serialise through the bus semaphore.
*/
typedef enum {
    K3_I2C_OK,
    K3_I2C_NACK,        /* no device at the address, or it refused a byte */
    K3_I2C_TIMEOUT,
    K3_I2C_FAILED,      /* bus error, lost arbitration, controller down */
} k3_i2c_result_t;

bool k3_i2c0_start(uint32_t frequency_hz);
bool k3_i2c0_is_started(void);
uint32_t k3_i2c0_init_error(void);
k3_i2c_result_t k3_i2c0_transfer(uint8_t addr,
                                 const uint8_t *send, size_t send_len,
                                 uint8_t *recv, size_t recv_len,
                                 uint32_t timeout_ms);

/*
  MAIN_UART1 (SIOD1) behind XHAL's buffered SIO: interrupt-fed input and
  output queues in front of the UART FIFO, what the legacy SerialDriver was.
  The buffers are the caller's and must outlive the port. 8N1.
*/
typedef struct k3_uart k3_uart_t;

k3_uart_t *k3_uart1(void);
/* First call binds the buffers; later calls only change the baud rate. */
bool k3_uart_start(k3_uart_t *u, uint32_t baud,
                   uint8_t *rx_buf, size_t rx_size,
                   uint8_t *tx_buf, size_t tx_size);
void k3_uart_stop(k3_uart_t *u);
/* Non-blocking: as many bytes as are queued, or as fit. */
size_t k3_uart_read(k3_uart_t *u, uint8_t *buf, size_t n);
size_t k3_uart_write(k3_uart_t *u, const uint8_t *buf, size_t n);
size_t k3_uart_rx_available(k3_uart_t *u);
size_t k3_uart_tx_space(k3_uart_t *u);
size_t k3_uart_tx_pending(k3_uart_t *u);
void k3_uart_rx_discard(k3_uart_t *u);

/*
  eHRPWM0/1 (PWMD1/PWMD2), p = 0 or 1, output 0 = A (CMPA), 1 = B (CMPB).

  k3_epwm_start() programs the time base at tick_hz with a period of
  period_ticks, and both outputs active high with a zero compare, so the pins
  sit low until enabled. The counter is not reset. k3_epwm_reapply() programs
  the same configuration again on a started peripheral (compares back to zero),
  with the period last set by k3_epwm_set_period().

  The _i variant is I-class: call it with the system locked, it is the one
  usable from an ISR (chSysLockFromISR()).
*/
bool k3_epwm_start(unsigned p, uint32_t tick_hz, uint32_t period_ticks);
void k3_epwm_reapply(unsigned p);
void k3_epwm_set_period(unsigned p, uint32_t period_ticks);
void k3_epwm_enable(unsigned p, unsigned output, uint32_t width_ticks);
void k3_epwm_enable_i(unsigned p, unsigned output, uint32_t width_ticks);
void k3_epwm_disable(unsigned p, unsigned output);

/* Register reads, valid before the driver is started (the clock probe). */
uint16_t k3_epwm_counter(unsigned p);
uint16_t k3_epwm_period_reg(unsigned p);
uint16_t k3_epwm_compare_reg(unsigned p, unsigned output);

/*
  The registers the driver programs once, at start, and that Linux's sysfs PWM
  setup writes too: k3_epwm_snapshot() records them, k3_epwm_changed() tells
  whether they differ now. k3_epwm_forced_low() reports a continuous software
  force holding an output low.
*/
void k3_epwm_snapshot(unsigned p);
bool k3_epwm_changed(unsigned p);
bool k3_epwm_forced_low(unsigned p, unsigned output);

#ifdef __cplusplus
}
#endif
