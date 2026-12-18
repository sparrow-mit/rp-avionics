/* Bare-metal bounded DW_apb_i2c master on I2C0 (GP16 SDA, GP17 SCL, 400 kHz Fast Mode).
 * Clocked from clk_sys = 125 MHz. Zero interrupts, zero unbounded loops. */
#include "hal/hal.h"
#include "rp_internal.h"
#include "regs.h"

#define I2C0_SDA_PIN        16u
#define I2C0_SCL_PIN        17u
#define FUNC_I2C            3u
#define FUNC_SIO            5u

#define IC_CON              (I2C0_BASE + 0x00u)
#define IC_TAR              (I2C0_BASE + 0x04u)
#define IC_DATA_CMD         (I2C0_BASE + 0x10u)
#define IC_FS_SCL_HCNT      (I2C0_BASE + 0x1Cu)
#define IC_FS_SCL_LCNT      (I2C0_BASE + 0x20u)
#define IC_RAW_INTR_STAT    (I2C0_BASE + 0x34u)
#define IC_CLR_TX_ABRT      (I2C0_BASE + 0x54u)
#define IC_CLR_STOP_DET     (I2C0_BASE + 0x60u)
#define IC_ENABLE           (I2C0_BASE + 0x6Cu)
#define IC_STATUS           (I2C0_BASE + 0x70u)
#define IC_SDA_HOLD         (I2C0_BASE + 0x7Cu)
#define IC_TX_ABRT_SOURCE   (I2C0_BASE + 0x80u)
#define IC_ENABLE_STATUS    (I2C0_BASE + 0x9Cu)
#define IC_FS_SPKLEN        (I2C0_BASE + 0xA0u)

/* IC_CON: MASTER_MODE (0x01) | FAST_SPEED (0x04) | RESTART_EN (0x20) | SLAVE_DISABLE (0x40) | TX_EMPTY_CTRL (0x100) */
#define IC_CON_VAL          0x165u

#define CMD_READ            (1u << 8)
#define CMD_STOP            (1u << 9)
#define CMD_RESTART         (1u << 10)

#define STAT_TFNF           (1u << 1)
#define STAT_TFE            (1u << 2)
#define STAT_RFNE           (1u << 3)
#define STAT_MST_ACT        (1u << 5)

#define INTR_TX_ABRT        (1u << 6)

#define I2C_POLL_LIMIT      200000u

static int s_i2c_ready;

static void i2c_nop_delay(uint32_t cycles)
{
    for (uint32_t i = 0u; i < cycles; i++) {
        __asm__ __volatile__("nop");
    }
}

/* Open-drain 9-clock bus recovery before attaching I2C0 peripheral. */
static void i2c_bus_recover(void)
{
    uint32_t sda_mask = 1u << I2C0_SDA_PIN;
    uint32_t scl_mask = 1u << I2C0_SCL_PIN;
    uint32_t pad = PAD_IE_BIT | PAD_PUE_BIT | PAD_DRIVE_4MA | PAD_SCHMITT_BIT;

    REG32(SIO_BASE + SIO_GPIO_OE_CLR)  = sda_mask | scl_mask;
    REG32(SIO_BASE + SIO_GPIO_OUT_CLR) = sda_mask | scl_mask;
    rp_gpio_setup(I2C0_SDA_PIN, FUNC_SIO, pad);
    rp_gpio_setup(I2C0_SCL_PIN, FUNC_SIO, pad);
    i2c_nop_delay(650u);

    if ((REG32(SIO_BASE + SIO_GPIO_IN) & sda_mask) == 0u) {
        for (uint32_t i = 0u; i < 9u; i++) {
            REG32(SIO_BASE + SIO_GPIO_OE_SET) = scl_mask;   /* SCL low */
            i2c_nop_delay(650u);
            REG32(SIO_BASE + SIO_GPIO_OE_CLR) = scl_mask;   /* SCL high (pull-up) */
            i2c_nop_delay(650u);
            if ((REG32(SIO_BASE + SIO_GPIO_IN) & sda_mask) != 0u) {
                break;
            }
        }
        /* Emit STOP condition: SDA low while SCL low -> SCL high -> SDA high. */
        REG32(SIO_BASE + SIO_GPIO_OE_SET) = scl_mask;
        i2c_nop_delay(650u);
        REG32(SIO_BASE + SIO_GPIO_OE_SET) = sda_mask;
        i2c_nop_delay(650u);
        REG32(SIO_BASE + SIO_GPIO_OE_CLR) = scl_mask;
        i2c_nop_delay(650u);
        REG32(SIO_BASE + SIO_GPIO_OE_CLR) = sda_mask;
        i2c_nop_delay(650u);
    }
}

static hal_status_t i2c_set_enable(uint32_t en)
{
    REG32(IC_ENABLE) = en;
    for (uint32_t i = 0u; i < I2C_POLL_LIMIT; i++) {
        if ((REG32(IC_ENABLE_STATUS) & 1u) == en) {
            return HAL_OK;
        }
    }
    return HAL_ERR_TIMEOUT;
}

void hal_i2c_init(void)
{
    if (rp_reset_release(RESET_I2C0) != HAL_OK) {
        s_i2c_ready = 0;
        return;
    }

    i2c_bus_recover();

    uint32_t pad = PAD_IE_BIT | PAD_PUE_BIT | PAD_DRIVE_4MA | PAD_SCHMITT_BIT;
    rp_gpio_setup(I2C0_SDA_PIN, FUNC_I2C, pad);
    rp_gpio_setup(I2C0_SCL_PIN, FUNC_I2C, pad);

    if (i2c_set_enable(0u) != HAL_OK) {
        s_i2c_ready = 0;
        return;
    }

    /* 400 kHz Fast Mode from clk_sys = 125 MHz (period = 312 cycles: 60% low, 40% high). */
    REG32(IC_CON)         = IC_CON_VAL;
    REG32(IC_FS_SCL_HCNT) = 125u;
    REG32(IC_FS_SCL_LCNT) = 187u;
    REG32(IC_FS_SPKLEN)   = 7u;
    REG32(IC_SDA_HOLD)    = 38u;      /* ~304 ns hold time at 125 MHz */

    s_i2c_ready = 1;
}

static hal_status_t i2c_check_abort(void)
{
    if ((REG32(IC_RAW_INTR_STAT) & INTR_TX_ABRT) != 0u) {
        uint32_t src = REG32(IC_TX_ABRT_SOURCE);   /* must read BEFORE IC_CLR_TX_ABRT */
        (void)REG32(IC_CLR_TX_ABRT);
        return ((src & 0x01u) != 0u) ? HAL_ERR_DEVICE : HAL_ERR_BUS;
    }
    return HAL_OK;
}

static hal_status_t i2c_begin(uint8_t addr7)
{
    if (!s_i2c_ready) {
        return HAL_ERR_NOT_READY;
    }
    if (addr7 < 0x08u || addr7 > 0x77u) {
        return HAL_ERR_PARAM;
    }
    hal_status_t st = i2c_set_enable(0u);
    if (st != HAL_OK) {
        return st;
    }
    REG32(IC_TAR) = (uint32_t)addr7;
    (void)REG32(IC_CLR_TX_ABRT);
    (void)REG32(IC_CLR_STOP_DET);
    st = i2c_set_enable(1u);
    if (st != HAL_OK) {
        return st;
    }
    for (uint32_t i = 0u; i < 16u; i++) {          /* drain stale RX entries */
        if ((REG32(IC_STATUS) & STAT_RFNE) == 0u) {
            break;
        }
        (void)REG32(IC_DATA_CMD);
    }
    return HAL_OK;
}

static hal_status_t i2c_push_cmd(uint32_t word)
{
    for (uint32_t i = 0u; i < I2C_POLL_LIMIT; i++) {
        hal_status_t ab = i2c_check_abort();
        if (ab != HAL_OK) {
            return ab;
        }
        if ((REG32(IC_STATUS) & STAT_TFNF) != 0u) {
            REG32(IC_DATA_CMD) = word;
            return HAL_OK;
        }
    }
    return HAL_ERR_TIMEOUT;
}

static hal_status_t i2c_pop_byte(uint8_t *out)
{
    for (uint32_t i = 0u; i < I2C_POLL_LIMIT; i++) {
        hal_status_t ab = i2c_check_abort();
        if (ab != HAL_OK) {
            return ab;
        }
        if ((REG32(IC_STATUS) & STAT_RFNE) != 0u) {
            *out = (uint8_t)(REG32(IC_DATA_CMD) & 0xFFu);
            return HAL_OK;
        }
    }
    return HAL_ERR_TIMEOUT;
}

static hal_status_t i2c_wait_idle(void)
{
    for (uint32_t i = 0u; i < I2C_POLL_LIMIT; i++) {
        hal_status_t ab = i2c_check_abort();
        if (ab != HAL_OK) {
            return ab;
        }
        uint32_t st = REG32(IC_STATUS);
        if ((st & STAT_TFE) != 0u && (st & STAT_MST_ACT) == 0u) {
            return i2c_check_abort();
        }
    }
    return HAL_ERR_TIMEOUT;
}

hal_status_t hal_i2c_write(uint8_t addr7, const uint8_t *tx, size_t len)
{
    if (tx == NULL || len == 0u || len > HAL_I2C_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    hal_status_t st = i2c_begin(addr7);
    if (st != HAL_OK) {
        return st;
    }
    for (size_t i = 0u; i < len; i++) {
        uint32_t cmd = (uint32_t)tx[i];
        if (i + 1u == len) {
            cmd |= CMD_STOP;
        }
        st = i2c_push_cmd(cmd);
        if (st != HAL_OK) {
            return st;
        }
    }
    return i2c_wait_idle();
}

hal_status_t hal_i2c_read(uint8_t addr7, uint8_t *rx, size_t len)
{
    if (rx == NULL || len == 0u || len > HAL_I2C_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    hal_status_t st = i2c_begin(addr7);
    if (st != HAL_OK) {
        return st;
    }
    for (size_t i = 0u; i < len; i++) {
        uint32_t cmd = CMD_READ;
        if (i + 1u == len) {
            cmd |= CMD_STOP;
        }
        st = i2c_push_cmd(cmd);
        if (st != HAL_OK) {
            return st;
        }
        st = i2c_pop_byte(&rx[i]);
        if (st != HAL_OK) {
            return st;
        }
    }
    return i2c_wait_idle();
}

hal_status_t hal_i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    uint8_t buf[2];
    buf[0] = reg;
    buf[1] = val;
    return hal_i2c_write(addr7, buf, 2u);
}

hal_status_t hal_i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *rx, size_t len)
{
    if (rx == NULL || len == 0u || len > HAL_I2C_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    hal_status_t st = i2c_begin(addr7);
    if (st != HAL_OK) {
        return st;
    }
    /* Write register address without STOP, then Repeated START into read phase. */
    st = i2c_push_cmd((uint32_t)reg);
    if (st != HAL_OK) {
        return st;
    }
    for (size_t i = 0u; i < len; i++) {
        uint32_t cmd = CMD_READ;
        if (i == 0u) {
            cmd |= CMD_RESTART;
        }
        if (i + 1u == len) {
            cmd |= CMD_STOP;
        }
        st = i2c_push_cmd(cmd);
        if (st != HAL_OK) {
            return st;
        }
        st = i2c_pop_byte(&rx[i]);
        if (st != HAL_OK) {
            return st;
        }
    }
    return i2c_wait_idle();
}
