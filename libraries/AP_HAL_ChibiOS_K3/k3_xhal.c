#include <AP_HAL/AP_HAL_Boards.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3

#include "k3_xhal.h"

#include <ch.h>
#include <hal.h>

void k3_hal_init(void)
{
    halInit();
}

/*===========================================================================*/
/* SPI                                                                       */
/*===========================================================================*/

/* The driver keeps a pointer to its configuration. */
static SPIConfig spi0_cfg;

bool k3_spi0_start(uint8_t cs_channel, uint8_t mode, uint32_t speed_hz)
{
    spi0_cfg.mode       = SPI_MODE_FSIZE_8;
    spi0_cfg.speed      = speed_hz;
    spi0_cfg.clock_mode = mode;
    spi0_cfg.cs_channel = cs_channel;

    if (drvGetStateX(&SPID1) == HAL_DRV_STATE_READY) {
        return drvSetCfgX(&SPID1, &spi0_cfg) == HAL_RET_SUCCESS;
    }

    /*
      Pads first: the XHAL driver does not touch them. board_spi0_pinmux()
      muxes CLK/D0/D1 plus the one chip select it is given, CS3 at the cost of
      MCU_MCAN0_TX, which this board does not bring out.

      Then the board-level enable for the onboard IMU (MCU_GPIO0_12, active
      low). Not part of the driver either: it touches MCU_GPIO0, a peripheral
      the SPI driver does not own. Both are idempotent, so a start retried
      while Linux still owns the controller repeats them harmlessly.
    */
    (void)board_spi0_pinmux(1U);
    (void)board_spi0_pinmux(3U);
    board_imu_enable();

    return (drvStart(&SPID1, &spi0_cfg) == HAL_RET_SUCCESS) && SPID1.ready;
}

void k3_spi0_stop(void)
{
    drvStop(&SPID1);
}

bool k3_spi0_is_started(void)
{
    return drvGetStateX(&SPID1) == HAL_DRV_STATE_READY;
}

void k3_spi0_select(void)
{
    spiSelectX(&SPID1);
}

void k3_spi0_unselect(void)
{
    spiUnselectX(&SPID1);
}

bool k3_spi0_exchange(uint8_t out, uint8_t *in)
{
    *in = (uint8_t)spi_lld_polled_exchange(&SPID1, out);
    return !SPID1.xfer_timeout;
}

uint32_t k3_spi0_reg(k3_spi_reg_t reg, unsigned channel)
{
    const uint32_t ch = MCSPI_CH_OFFSET(channel);
    uint32_t offset;

    switch (reg) {
    case K3_SPI_HL_SYSCONFIG: offset = MCSPI_HL_SYSCONFIG_OFFSET; break;
    case K3_SPI_SYSCONFIG:    offset = MCSPI_SYSCONFIG_OFFSET;    break;
    case K3_SPI_IRQSTATUS:    offset = MCSPI_IRQSTATUS_OFFSET;    break;
    case K3_SPI_MODULCTRL:    offset = MCSPI_MODULCTRL_OFFSET;    break;
    case K3_SPI_CHCONF:       offset = MCSPI_CHCONF0_OFFSET + ch; break;
    case K3_SPI_CHSTAT:       offset = MCSPI_CHSTAT0_OFFSET + ch; break;
    case K3_SPI_CHCTRL:       offset = MCSPI_CHCTRL0_OFFSET + ch; break;
    default:                  return 0U;
    }
    return *(volatile uint32_t *)(SPID1.base + offset);
}

/*===========================================================================*/
/* I2C                                                                       */
/*===========================================================================*/

/* The driver keeps a pointer to its configuration. */
static I2CConfig i2c0_cfg;
static bool i2c0_pads_done;

bool k3_i2c0_start(uint32_t frequency_hz)
{
    i2c0_cfg.frequency = frequency_hz;

    if (drvGetStateX(&I2CD1) == HAL_DRV_STATE_READY) {
        return drvSetCfgX(&I2CD1, &i2c0_cfg) == HAL_RET_SUCCESS;
    }
    if (drvGetStateX(&I2CD1) == I2C_LOCKED) {
        drvStop(&I2CD1);
    }

    /* The driver does not touch the pads. */
    if (!i2c0_pads_done) {
        board_i2c0_pinmux();
        i2c0_pads_done = true;
    }

    return (drvStart(&I2CD1, &i2c0_cfg) == HAL_RET_SUCCESS) && I2CD1.ready;
}

bool k3_i2c0_is_started(void)
{
    return drvGetStateX(&I2CD1) == HAL_DRV_STATE_READY;
}

uint32_t k3_i2c0_init_error(void)
{
    return I2CD1.init_error;
}

k3_i2c_result_t k3_i2c0_transfer(uint8_t addr,
                                 const uint8_t *send, size_t send_len,
                                 uint8_t *recv, size_t recv_len,
                                 uint32_t timeout_ms)
{
    if ((send_len == 0U && recv_len == 0U) || addr == 0U) {
        return K3_I2C_FAILED;
    }

    /* A timed out transfer leaves the driver locked; a stop and start
       resets the controller and releases the bus with a STOP. */
    if (drvGetStateX(&I2CD1) == I2C_LOCKED) {
        drvStop(&I2CD1);
        if (drvStart(&I2CD1, &i2c0_cfg) != HAL_RET_SUCCESS || !I2CD1.ready) {
            return K3_I2C_FAILED;
        }
    }
    if (drvGetStateX(&I2CD1) != HAL_DRV_STATE_READY) {
        return K3_I2C_FAILED;
    }

    /* +1: the first tick can be a fraction of a millisecond. */
    const sysinterval_t timeout = TIME_MS2I(timeout_ms) + 1U;
    msg_t msg;
    if (send_len > 0U) {
        msg = i2cMasterTransmitTimeout(&I2CD1, addr, send, send_len,
                                       recv, recv_len, timeout);
    } else {
        msg = i2cMasterReceiveTimeout(&I2CD1, addr, recv, recv_len, timeout);
    }

    switch (msg) {
    case MSG_OK:
        return K3_I2C_OK;
    case MSG_TIMEOUT:
        return K3_I2C_TIMEOUT;
    case MSG_RESET:
        return (i2cGetErrorsX(&I2CD1) & I2C_ACK_FAILURE) ? K3_I2C_NACK : K3_I2C_FAILED;
    default:
        /* HAL_RET_HW_BUSY: the bus was not free, the transfer never started. */
        return K3_I2C_FAILED;
    }
}

/*===========================================================================*/
/* UART                                                                      */
/*===========================================================================*/

struct k3_uart {
    hal_sio_driver_c *sio;
    hal_buffered_sio_c bsio;
    SIOConfig cfg;              /* the driver keeps a pointer to it */
    bool bound;
    bool started;
};

static struct k3_uart uart1 = { .sio = &SIOD1 };

k3_uart_t *k3_uart1(void)
{
    return &uart1;
}

bool k3_uart_start(k3_uart_t *u, uint32_t baud,
                   uint8_t *rx_buf, size_t rx_size,
                   uint8_t *tx_buf, size_t tx_size)
{
    msg_t ret;

    if (!u->bound) {
        /* Here rather than at static init: the SIO driver object is
           initialised by halInit(). */
        bsioObjectInit(&u->bsio, u->sio, rx_buf, rx_size, tx_buf, tx_size);
        u->bound = true;
    }

    u->cfg.baud = baud;
    u->cfg.lcr  = TI_UART_LCR_8N1;
    u->cfg.fcr  = TI_UART_FCR_FIFOEN | TI_UART_FCR_RXTRIGGER_8;
    ret = u->started ? drvSetCfgX(&u->bsio, &u->cfg)
                     : drvStart(&u->bsio, &u->cfg);
    u->started = (ret == HAL_RET_SUCCESS);
    return u->started;
}

void k3_uart_stop(k3_uart_t *u)
{
    if (u->started) {
        drvStop(&u->bsio);
        u->started = false;
    }
}

size_t k3_uart_read(k3_uart_t *u, uint8_t *buf, size_t n)
{
    if (!u->started) {
        return 0;
    }
    return chnReadTimeout(&u->bsio.chn, buf, n, TIME_IMMEDIATE);
}

size_t k3_uart_write(k3_uart_t *u, const uint8_t *buf, size_t n)
{
    if (!u->started) {
        return 0;
    }
    return chnWriteTimeout(&u->bsio.chn, buf, n, TIME_IMMEDIATE);
}

size_t k3_uart_rx_available(k3_uart_t *u)
{
    size_t n;

    if (!u->started) {
        return 0;
    }
    chSysLock();
    n = iqGetFullI(&u->bsio.iqueue);
    chSysUnlock();
    return n;
}

size_t k3_uart_tx_space(k3_uart_t *u)
{
    size_t n;

    if (!u->started) {
        return 0;
    }
    chSysLock();
    n = oqGetEmptyI(&u->bsio.oqueue);
    chSysUnlock();
    return n;
}

size_t k3_uart_tx_pending(k3_uart_t *u)
{
    size_t n;

    if (!u->started) {
        return 0;
    }
    chSysLock();
    n = oqGetFullI(&u->bsio.oqueue);
    chSysUnlock();
    return n;
}

void k3_uart_rx_discard(k3_uart_t *u)
{
    if (!u->started) {
        return;
    }
    chSysLock();
    iqResetI(&u->bsio.iqueue);
    chSysUnlock();
}

/*===========================================================================*/
/* PWM                                                                       */
/*===========================================================================*/

/* CMPCTL's SHDWAFULL/SHDWBFULL bits are status, not configuration. */
#define EPWM_CMPCTL_STATUS_MASK     0x0300U

struct k3_epwm {
    hal_pwm_driver_c *pwm;
    uint32_t base;              /* registers, readable before the driver starts */
    PWMConfig cfg;              /* the driver keeps a pointer to it */
    uint16_t snap[5];
};

static struct k3_epwm epwm[2] = {
    { .pwm = &PWMD1, .base = AM67_EPWM0_BASE },
    { .pwm = &PWMD2, .base = AM67_EPWM1_BASE },
};

static uint16_t epwm_rd16(unsigned p, uint32_t offset)
{
    return *(volatile uint16_t *)(epwm[p].base + offset);
}

static void epwm_read_config(unsigned p, uint16_t regs[5])
{
    regs[0] = epwm_rd16(p, EPWM_TBCTL);
    regs[1] = epwm_rd16(p, EPWM_TBPRD);
    regs[2] = epwm_rd16(p, EPWM_CMPCTL) & (uint16_t)~EPWM_CMPCTL_STATUS_MASK;
    regs[3] = epwm_rd16(p, EPWM_AQCTLA);
    regs[4] = epwm_rd16(p, EPWM_AQCTLB);
}

bool k3_epwm_start(unsigned p, uint32_t tick_hz, uint32_t period_ticks)
{
    struct k3_epwm *e = &epwm[p];

    e->cfg.frequency        = tick_hz;
    e->cfg.period           = (pwmcnt_t)period_ticks;
    e->cfg.enabled_events   = 0U;
    e->cfg.channels[0].mode = PWM_OUTPUT_ACTIVE_HIGH;
    e->cfg.channels[1].mode = PWM_OUTPUT_ACTIVE_HIGH;
    return drvStart(e->pwm, &e->cfg) == HAL_RET_SUCCESS;
}

void k3_epwm_reapply(unsigned p)
{
    (void)drvSetCfgX(epwm[p].pwm, &epwm[p].cfg);
}

void k3_epwm_set_period(unsigned p, uint32_t period_ticks)
{
    /* Kept in the configuration too, for k3_epwm_reapply(). The driver
       works from its own copy of the period, not from this field. */
    epwm[p].cfg.period = (pwmcnt_t)period_ticks;
    pwmChangePeriod(epwm[p].pwm, (pwmcnt_t)period_ticks);
}

void k3_epwm_enable(unsigned p, unsigned output, uint32_t width_ticks)
{
    pwmEnableChannel(epwm[p].pwm, (pwmchannel_t)output, (pwmcnt_t)width_ticks);
}

void k3_epwm_enable_i(unsigned p, unsigned output, uint32_t width_ticks)
{
    pwmEnableChannelI(epwm[p].pwm, (pwmchannel_t)output, (pwmcnt_t)width_ticks);
}

void k3_epwm_disable(unsigned p, unsigned output)
{
    pwmDisableChannel(epwm[p].pwm, (pwmchannel_t)output);
}

uint16_t k3_epwm_counter(unsigned p)
{
    return epwm_rd16(p, EPWM_TBCTR);
}

uint16_t k3_epwm_period_reg(unsigned p)
{
    return epwm_rd16(p, EPWM_TBPRD);
}

uint16_t k3_epwm_compare_reg(unsigned p, unsigned output)
{
    return epwm_rd16(p, output == 0U ? EPWM_CMPA : EPWM_CMPB);
}

void k3_epwm_snapshot(unsigned p)
{
    epwm_read_config(p, epwm[p].snap);
}

bool k3_epwm_changed(unsigned p)
{
    uint16_t now[5];
    unsigned i;

    epwm_read_config(p, now);
    for (i = 0U; i < 5U; i++) {
        if (now[i] != epwm[p].snap[i]) {
            return true;
        }
    }
    return false;
}

bool k3_epwm_forced_low(unsigned p, unsigned output)
{
    const uint16_t mask = (output == 0U) ? EPWM_AQCSFRC_CSFA_MASK
                                         : EPWM_AQCSFRC_CSFB_MASK;

    return (epwm_rd16(p, EPWM_AQCSFRC) & mask) != 0U;
}

#endif /* CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS_K3 */
