#include "hal/hal.h"
#include "rp_internal.h"
#include "regs.h"

#define RESET_POLL_LIMIT 200000u
#define SPI_POLL_LIMIT   200000u

#define LED_PIN          15u   /* external status LED */
#ifdef BOARD_LED_PIN
#define LED_MASK         ((1u << LED_PIN) | (1u << BOARD_LED_PIN))
#else
#define LED_MASK         (1u << LED_PIN)
#endif
#define SPI0_SCK         2u
#define SPI0_MOSI        3u
#define SPI0_MISO        4u
#define BARO_CS          5u
#define MPU_CS           6u
#define LIS_CS           7u
#define ADXL_CS          8u

#define SPI1_SCK         10u
#define SPI1_MOSI        11u
#define SPI1_MISO        12u
#define FLASH_CS         13u

#define FUNC_SPI         1u
#define FUNC_SIO         5u

/* clk_peri = 12 MHz: SPI0 = 12/12 = 1.0 MHz (MPU config limit), SPI1 = 12/2 = 6.0 MHz (Flash) */
#define SPI0_CPSDVSR     12u
#define SPI1_CPSDVSR     2u

typedef struct {
    uint32_t base;
    uint32_t cs_mask;
} spi_cfg_t;

static const spi_cfg_t g_spi[HAL_SPI_COUNT] = {
    { SPI0_BASE, 1u << BARO_CS  },
    { SPI0_BASE, 1u << MPU_CS   },
    { SPI0_BASE, 1u << LIS_CS   },
    { SPI0_BASE, 1u << ADXL_CS  },
    { SPI1_BASE, 1u << FLASH_CS },
};

const char *hal_target_name(void)
{
    return TARGET_NAME;
}

hal_status_t rp_reset_release(uint32_t mask)
{
    REG32(REG_ALIAS_CLR(RESETS_BASE) + 0x00u) = mask;
    for (uint32_t i = 0u; i < RESET_POLL_LIMIT; i++) {
        if ((REG32(RESETS_BASE + 0x08u) & mask) == mask) {
            return HAL_OK;
        }
    }
    return HAL_ERR_TIMEOUT;
}

void rp_gpio_setup(uint32_t pin, uint32_t funcsel, uint32_t pad)
{
    REG32(IO_BANK0_BASE + 0x04u + pin * 8u) = funcsel;
    REG32(PADS_BANK0_BASE + 0x04u + pin * 4u) = pad;   /* ISO (RP2350) and OD cleared */
}

static void cs_init(uint32_t pin)
{
    REG32(SIO_BASE + SIO_GPIO_OUT_SET) = 1u << pin;   /* idle high first */
    REG32(SIO_BASE + SIO_GPIO_OE_SET)  = 1u << pin;
    rp_gpio_setup(pin, FUNC_SIO, PAD_IE_BIT | PAD_DRIVE_4MA | PAD_PUE_BIT | PAD_SCHMITT_BIT);
}

static void spi_hw_init(uint32_t base, uint32_t sck, uint32_t mosi, uint32_t miso, uint32_t cpsdvsr)
{
    rp_gpio_setup(sck,  FUNC_SPI, PAD_IE_BIT | PAD_DRIVE_4MA | PAD_SCHMITT_BIT);
    rp_gpio_setup(mosi, FUNC_SPI, PAD_IE_BIT | PAD_DRIVE_4MA | PAD_SCHMITT_BIT);
    rp_gpio_setup(miso, FUNC_SPI, PAD_IE_BIT | PAD_PUE_BIT | PAD_SCHMITT_BIT);

    REG32(base + 0x04u) = 0u;                         /* SSPCR1: disable */
    REG32(base + 0x10u) = cpsdvsr;                    /* SSPCPSR */
    REG32(base + 0x00u) = (1u << 7) | (1u << 6) | 7u; /* SCR=0, SPH=1, SPO=1 (mode 3), 8 bit */
    REG32(base + 0x04u) = (1u << 1);                  /* SSE */
}

hal_status_t hal_board_init(void)
{
#ifdef BOARD_LED_PIN
    if (g_clk_fail_stage != 0u) {
        rp_blink_code_forever(g_clk_fail_stage);
    }
#endif
    hal_status_t st = rp_reset_release(RESET_IO_BANK0 | RESET_PADS_BANK0 |
                                       RESET_SPI0 | RESET_SPI1);
    if (st != HAL_OK) {
#ifdef BOARD_LED_PIN
        rp_blink_code_forever(BOOT_FAIL_RESETS);
#endif
        return st;
    }

    rp_gpio_setup(LED_PIN, FUNC_SIO, PAD_DRIVE_4MA | PAD_SCHMITT_BIT);
#ifdef BOARD_LED_PIN
    rp_gpio_setup(BOARD_LED_PIN, FUNC_SIO, PAD_DRIVE_4MA | PAD_SCHMITT_BIT);
#endif
    /* Turn OFF here (clocks_init turned it ON) so solid-ON = hung in clocks_init,
     * solid-OFF = hung before 400 Hz loop, steady 2/8 Hz blink = loop running. */
    REG32(SIO_BASE + SIO_GPIO_OUT_CLR) = LED_MASK;
    REG32(SIO_BASE + SIO_GPIO_OE_SET)  = LED_MASK;

    /* Drive all 5 SPI chip-selects HIGH before configuring SPI peripherals. */
    cs_init(BARO_CS);
    cs_init(MPU_CS);
    cs_init(LIS_CS);
    cs_init(ADXL_CS);
    cs_init(FLASH_CS);

    spi_hw_init(SPI0_BASE, SPI0_SCK, SPI0_MOSI, SPI0_MISO, SPI0_CPSDVSR);
    spi_hw_init(SPI1_BASE, SPI1_SCK, SPI1_MOSI, SPI1_MISO, SPI1_CPSDVSR);

    hal_i2c_init();
    hal_uart_init();
    hal_usb_cdc_init();
    return HAL_OK;
}

void hal_led_set(int on)
{
    REG32(SIO_BASE + ((on != 0) ? SIO_GPIO_OUT_SET : SIO_GPIO_OUT_CLR)) = LED_MASK;
}

void hal_led_toggle(void)
{
    REG32(SIO_BASE + SIO_GPIO_OUT_XOR) = LED_MASK;
}

static hal_status_t spi_wait(uint32_t base, uint32_t mask, uint32_t want)
{
    for (uint32_t i = 0u; i < SPI_POLL_LIMIT; i++) {
        if ((REG32(base + 0x0Cu) & mask) == want) {
            return HAL_OK;
        }
    }
    return HAL_ERR_TIMEOUT;
}

static void spi_cs_delay(uint32_t cycles)
{
    for (uint32_t i = 0u; i < cycles; i++) {
        __asm__ __volatile__("nop");
    }
}

static hal_status_t spi_clock_byte(uint32_t base, uint8_t tx_byte, uint8_t *rx_out)
{
    hal_status_t st = spi_wait(base, 1u << 1, 1u << 1);   /* TNF */
    if (st != HAL_OK) {
        return st;
    }
    REG32(base + 0x08u) = (uint32_t)tx_byte;
    st = spi_wait(base, 1u << 2, 1u << 2);                /* RNE */
    if (st != HAL_OK) {
        return st;
    }
    uint8_t b = (uint8_t)REG32(base + 0x08u);
    if (rx_out != NULL) {
        *rx_out = b;
    }
    return HAL_OK;
}

hal_status_t hal_spi_transfer_sg(
    hal_spi_id_t id,
    const uint8_t *hdr,
    size_t hdr_len,
    const uint8_t *tx,
    uint8_t *rx,
    size_t data_len)
{
    if ((unsigned)id >= (unsigned)HAL_SPI_COUNT) {
        return HAL_ERR_PARAM;
    }
    if (hdr_len > HAL_SPI_MAX_XFER || data_len > HAL_SPI_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    size_t total = hdr_len + data_len;
    if (total == 0u || total > HAL_SPI_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    if (hdr_len > 0u && hdr == NULL) {
        return HAL_ERR_PARAM;
    }

    const spi_cfg_t *c = &g_spi[id];
    hal_status_t st = HAL_OK;

    for (uint32_t i = 0u; i < 16u; i++) {            /* drain stale RX (FIFO depth 8) */
        if ((REG32(c->base + 0x0Cu) & (1u << 2)) == 0u) {
            break;
        }
        (void)REG32(c->base + 0x08u);
    }

    spi_cs_delay(150u);                               /* >= 1.2 us CS high (t_CSD) at 125 MHz */
    REG32(SIO_BASE + SIO_GPIO_OUT_CLR) = c->cs_mask;  /* CS low */
    spi_cs_delay(32u);                                /* >= 250 ns CS setup (t_CSS) */

    for (size_t i = 0u; i < hdr_len; i++) {
        st = spi_clock_byte(c->base, hdr[i], NULL);
        if (st != HAL_OK) {
            break;
        }
    }
    if (st == HAL_OK) {
        for (size_t i = 0u; i < data_len; i++) {
            uint8_t tb = (tx != NULL) ? tx[i] : 0xFFu;
            uint8_t rb = 0u;
            st = spi_clock_byte(c->base, tb, (rx != NULL) ? &rb : NULL);
            if (st != HAL_OK) {
                break;
            }
            if (rx != NULL) {
                rx[i] = rb;
            }
        }
    }
    if (st == HAL_OK) {
        st = spi_wait(c->base, 1u << 4, 0u);          /* BSY clear */
    }

    spi_cs_delay(32u);                                /* >= 250 ns CS hold (t_CSH) */
    REG32(SIO_BASE + SIO_GPIO_OUT_SET) = c->cs_mask;  /* CS high, even on error */
    return st;
}

hal_status_t hal_spi_transfer(hal_spi_id_t id, const uint8_t *tx, uint8_t *rx, size_t len)
{
    return hal_spi_transfer_sg(id, NULL, 0u, tx, rx, len);
}
