#include "hal/hal.h"
#include "rp_internal.h"
#include "regs.h"

#define RESET_POLL_LIMIT 200000u
#define SPI_POLL_LIMIT   200000u

#define LED_PIN          15u
#define BARO_SCK         2u
#define BARO_MOSI        3u
#define BARO_MISO        4u
#define BARO_CS          5u
#define IMU_SCK          10u
#define IMU_MOSI         11u
#define IMU_MISO         12u
#define IMU_CS           13u

#define FUNC_SPI         1u
#define FUNC_SIO         5u

typedef struct {
    uint32_t base;
    uint32_t cs_mask;
} spi_cfg_t;

static const spi_cfg_t g_spi[HAL_SPI_COUNT] = {
    { SPI0_BASE, 1u << BARO_CS },
    { SPI1_BASE, 1u << IMU_CS  },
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

static void spi_hw_init(uint32_t base, uint32_t sck, uint32_t mosi, uint32_t miso)
{
    rp_gpio_setup(sck,  FUNC_SPI, PAD_IE_BIT | PAD_DRIVE_4MA | PAD_SCHMITT_BIT);
    rp_gpio_setup(mosi, FUNC_SPI, PAD_IE_BIT | PAD_DRIVE_4MA | PAD_SCHMITT_BIT);
    rp_gpio_setup(miso, FUNC_SPI, PAD_IE_BIT | PAD_PUE_BIT | PAD_SCHMITT_BIT);

    REG32(base + 0x04u) = 0u;                         /* SSPCR1: disable */
    REG32(base + 0x10u) = 6u;                         /* SSPCPSR: 12 MHz / 6 = 2 MHz */
    REG32(base + 0x00u) = (1u << 7) | (1u << 6) | 7u; /* SCR=0, SPH=1, SPO=1 (mode 3), 8 bit */
    REG32(base + 0x04u) = (1u << 1);                  /* SSE */
}

hal_status_t hal_board_init(void)
{
    hal_status_t st = rp_reset_release(RESET_IO_BANK0 | RESET_PADS_BANK0 |
                                       RESET_SPI0 | RESET_SPI1);
    if (st != HAL_OK) {
        return st;
    }

    rp_gpio_setup(LED_PIN, FUNC_SIO, PAD_DRIVE_4MA | PAD_SCHMITT_BIT);
    REG32(SIO_BASE + SIO_GPIO_OUT_CLR) = 1u << LED_PIN;
    REG32(SIO_BASE + SIO_GPIO_OE_SET)  = 1u << LED_PIN;

    cs_init(BARO_CS);
    cs_init(IMU_CS);
    spi_hw_init(SPI0_BASE, BARO_SCK, BARO_MOSI, BARO_MISO);
    spi_hw_init(SPI1_BASE, IMU_SCK, IMU_MOSI, IMU_MISO);

    hal_uart_init();
    hal_usb_cdc_init();
    return HAL_OK;
}

void hal_led_set(int on)
{
    REG32(SIO_BASE + ((on != 0) ? SIO_GPIO_OUT_SET : SIO_GPIO_OUT_CLR)) = 1u << LED_PIN;
}

void hal_led_toggle(void)
{
    REG32(SIO_BASE + SIO_GPIO_OUT_XOR) = 1u << LED_PIN;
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

hal_status_t hal_spi_transfer(hal_spi_id_t id, const uint8_t *tx, uint8_t *rx, size_t len)
{
    if ((unsigned)id >= (unsigned)HAL_SPI_COUNT || len == 0u || len > HAL_SPI_MAX_XFER) {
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
    for (size_t i = 0u; i < len; i++) {
        st = spi_wait(c->base, 1u << 1, 1u << 1);     /* TNF */
        if (st != HAL_OK) {
            break;
        }
        REG32(c->base + 0x08u) = (tx != NULL) ? (uint32_t)tx[i] : 0xFFu;
        st = spi_wait(c->base, 1u << 2, 1u << 2);     /* RNE */
        if (st != HAL_OK) {
            break;
        }
        uint8_t b = (uint8_t)REG32(c->base + 0x08u);
        if (rx != NULL) {
            rx[i] = b;
        }
    }
    if (st == HAL_OK) {
        st = spi_wait(c->base, 1u << 4, 0u);          /* BSY clear */
    }
    spi_cs_delay(32u);                                /* >= 250 ns CS hold (t_CSH) */
    REG32(SIO_BASE + SIO_GPIO_OUT_SET) = c->cs_mask;  /* CS high, even on error */
    return st;
}
