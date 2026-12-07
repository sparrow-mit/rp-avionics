#include <string.h>
#include "hal/hal.h"
#include "hal_sim.h"

#define UART_CAP 65536u

static uint64_t s_now_us;
static uint8_t  s_bmp_regs[256];
static uint8_t  s_adxl_regs[64];
static int      s_bmp_present;
static int      s_adxl_present;
static char     s_uart[UART_CAP];
static size_t   s_uart_len;
static int      s_led;

void sim_reset(void)
{
    memset(s_bmp_regs, 0, sizeof s_bmp_regs);
    memset(s_adxl_regs, 0, sizeof s_adxl_regs);
    s_now_us = 0u;
    s_bmp_present = 1;
    s_adxl_present = 1;
    s_bmp_regs[0xD0] = 0x58u;
    s_adxl_regs[0x00] = 0xE5u;
    s_uart_len = 0u;
    s_led = 0;
}

void sim_advance_us(uint64_t us) { s_now_us += us; }

void sim_bmp_present(int present) { s_bmp_present = present; }
void sim_bmp_set_id(uint8_t id) { s_bmp_regs[0xD0] = id; }
void sim_bmp_set_spl06_id(uint8_t id) { s_bmp_regs[0x8D] = id; }   /* read as 0x0D | 0x80 */
void sim_bmp_set_calib(const uint8_t cal[24]) { memcpy(&s_bmp_regs[0x88], cal, 24u); }

void sim_bmp_set_adc(int32_t adc_p, int32_t adc_t)
{
    s_bmp_regs[0xF7] = (uint8_t)(adc_p >> 12);
    s_bmp_regs[0xF8] = (uint8_t)(adc_p >> 4);
    s_bmp_regs[0xF9] = (uint8_t)((adc_p & 0xF) << 4);
    s_bmp_regs[0xFA] = (uint8_t)(adc_t >> 12);
    s_bmp_regs[0xFB] = (uint8_t)(adc_t >> 4);
    s_bmp_regs[0xFC] = (uint8_t)((adc_t & 0xF) << 4);
}

void sim_adxl_present(int present) { s_adxl_present = present; }

void sim_adxl_set_raw(int16_t x, int16_t y, int16_t z)
{
    s_adxl_regs[0x32] = (uint8_t)((uint16_t)x & 0xFFu);
    s_adxl_regs[0x33] = (uint8_t)((uint16_t)x >> 8);
    s_adxl_regs[0x34] = (uint8_t)((uint16_t)y & 0xFFu);
    s_adxl_regs[0x35] = (uint8_t)((uint16_t)y >> 8);
    s_adxl_regs[0x36] = (uint8_t)((uint16_t)z & 0xFFu);
    s_adxl_regs[0x37] = (uint8_t)((uint16_t)z >> 8);
}

const char *sim_uart_buf(void) { return s_uart; }
size_t sim_uart_len(void) { return s_uart_len; }
void sim_uart_clear(void) { s_uart_len = 0u; s_uart[0] = '\0'; }
int sim_led_state(void) { return s_led; }

const char *hal_target_name(void) { return "host"; }
hal_status_t hal_board_init(void) { return HAL_OK; }
void hal_led_set(int on) { s_led = (on != 0); }
void hal_led_toggle(void) { s_led = !s_led; }
uint64_t hal_time_now_us(void) { return s_now_us; }
void hal_delay_us(uint32_t us) { s_now_us += us; }
void hal_memory_barrier(void) {}
void hal_uart_pump(void) {}
void hal_uart_set_banner(const uint8_t *data, size_t len) { (void)data; (void)len; }
size_t hal_uart_tx_free(void) { return UART_CAP - 1u - s_uart_len; }

hal_status_t hal_uart_write(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u) {
        return HAL_ERR_PARAM;
    }
    if (len > hal_uart_tx_free()) {
        return HAL_ERR_NOT_READY;
    }
    memcpy(&s_uart[s_uart_len], data, len);
    s_uart_len += len;
    s_uart[s_uart_len] = '\0';
    return HAL_OK;
}

hal_status_t hal_spi_transfer(hal_spi_id_t id, const uint8_t *tx, uint8_t *rx, size_t len)
{
    if ((unsigned)id >= (unsigned)HAL_SPI_COUNT || tx == NULL || len == 0u || len > HAL_SPI_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    int present = (id == HAL_SPI_BARO) ? s_bmp_present : s_adxl_present;
    if (!present) {
        if (rx != NULL) {
            memset(rx, 0xFF, len);          /* floating bus reads high (pull-up on MISO) */
        }
        return HAL_OK;
    }
    if (rx != NULL) {
        memset(rx, 0, len);
    }

    if (id == HAL_SPI_BARO) {
        if ((tx[0] & 0x80u) != 0u) {
            uint8_t reg = tx[0];
            for (size_t i = 1u; i < len; i++) {
                if (rx != NULL) {
                    rx[i] = s_bmp_regs[(uint8_t)(reg + (uint8_t)(i - 1u))];
                }
            }
        } else if (len >= 2u) {
            s_bmp_regs[(uint8_t)(tx[0] | 0x80u)] = tx[1];
        }
    } else {
        uint8_t reg = (uint8_t)(tx[0] & 0x3Fu);
        if ((tx[0] & 0x80u) != 0u) {
            for (size_t i = 1u; i < len; i++) {
                if (rx != NULL) {
                    rx[i] = s_adxl_regs[(reg + i - 1u) & 0x3Fu];
                }
            }
        } else if (len >= 2u) {
            s_adxl_regs[reg] = tx[1];
        }
    }
    return HAL_OK;
}
