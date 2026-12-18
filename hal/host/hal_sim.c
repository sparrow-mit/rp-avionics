#include <string.h>
#include "hal/hal.h"
#include "hal_sim.h"

#define UART_CAP    131072u
#define UART_RX_CAP 256u

static uint64_t s_now_us;

static uint8_t  s_bmp_regs[256];
static int      s_bmp_present;

static uint8_t  s_mpu_regs[128];
static int      s_mpu_present;

static uint8_t  s_lis_regs[64];
static int      s_lis_present;

static uint8_t  s_adxl_regs[64];
static int      s_adxl_present;
static int      s_adxl_on_i2c;

static uint8_t  s_mmc_regs[64];
static int      s_mmc_present;

static uint8_t  s_flash_mem[SIM_FLASH_SIZE];
static int      s_flash_present;
static int      s_flash_wren;
static uint32_t s_flash_busy_polls;

static char     s_uart[UART_CAP];
static size_t   s_uart_len;
static uint8_t  s_uart_rx[UART_RX_CAP];
static size_t   s_uart_rx_head;
static size_t   s_uart_rx_tail;
static int      s_led;

static void pack_be16(uint8_t *p, int16_t v)
{
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u >> 8);
    p[1] = (uint8_t)(u & 0xFFu);
}

static void pack_le16(uint8_t *p, uint16_t u)
{
    p[0] = (uint8_t)(u & 0xFFu);
    p[1] = (uint8_t)(u >> 8);
}

void sim_reset(void)
{
    memset(s_bmp_regs, 0, sizeof s_bmp_regs);
    memset(s_mpu_regs, 0, sizeof s_mpu_regs);
    memset(s_lis_regs, 0, sizeof s_lis_regs);
    memset(s_adxl_regs, 0, sizeof s_adxl_regs);
    memset(s_mmc_regs, 0, sizeof s_mmc_regs);
    memset(s_flash_mem, 0xFF, sizeof s_flash_mem);

    s_now_us = 0u;

    s_bmp_present = 1;
    s_bmp_regs[0xD0] = 0x58u;

    s_mpu_present = 1;
    s_mpu_regs[0x75] = 0x70u;    /* MPU-6500 */

    s_lis_present = 1;
    s_lis_regs[0x0F] = 0x33u;
    s_lis_regs[0x17] = 0x04u;    /* simulated factory trim bits [6:0] */

    s_adxl_present = 1;
    s_adxl_on_i2c = 0;
    s_adxl_regs[0x00] = 0xE5u;

    s_mmc_present = 1;
    s_mmc_regs[0x39] = 0x10u;
    sim_mmc_set_mgauss(0, 0, 0);

    s_flash_present = 1;
    s_flash_wren = 0;
    s_flash_busy_polls = 0u;

    s_uart_len = 0u;
    s_uart[0] = '\0';
    s_uart_rx_head = 0u;
    s_uart_rx_tail = 0u;
    s_led = 0;
}

void sim_advance_us(uint64_t us) { s_now_us += us; }

void sim_bmp_present(int present) { s_bmp_present = present; }
void sim_bmp_set_id(uint8_t id) { s_bmp_regs[0xD0] = id; }
void sim_bmp_set_spl06_id(uint8_t id) { s_bmp_regs[0x8D] = id; }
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

void sim_mpu_present(int present) { s_mpu_present = present; }
void sim_mpu_set_id(uint8_t id) { s_mpu_regs[0x75] = id; }

void sim_mpu_set_raw(int16_t ax, int16_t ay, int16_t az, int16_t temp,
                     int16_t gx, int16_t gy, int16_t gz)
{
    pack_be16(&s_mpu_regs[0x3B], ax);
    pack_be16(&s_mpu_regs[0x3D], ay);
    pack_be16(&s_mpu_regs[0x3F], az);
    pack_be16(&s_mpu_regs[0x41], temp);
    pack_be16(&s_mpu_regs[0x43], gx);
    pack_be16(&s_mpu_regs[0x45], gy);
    pack_be16(&s_mpu_regs[0x47], gz);
}

int sim_mpu_i2c_disabled(void) { return (s_mpu_regs[0x6A] & 0x10u) != 0u; }

void sim_lis_present(int present) { s_lis_present = present; }

void sim_lis_set_raw12(int16_t x12, int16_t y12, int16_t z12)
{
    uint16_t ux = (uint16_t)((uint16_t)x12 << 4);
    uint16_t uy = (uint16_t)((uint16_t)y12 << 4);
    uint16_t uz = (uint16_t)((uint16_t)z12 << 4);
    pack_le16(&s_lis_regs[0x28], ux);
    pack_le16(&s_lis_regs[0x2A], uy);
    pack_le16(&s_lis_regs[0x2C], uz);
}

uint8_t sim_lis_reg17(void) { return s_lis_regs[0x17]; }

void sim_adxl_present(int present) { s_adxl_present = present; }
void sim_adxl_use_i2c(int use_i2c) { s_adxl_on_i2c = (use_i2c != 0); }

void sim_adxl_set_raw(int16_t x, int16_t y, int16_t z)
{
    pack_le16(&s_adxl_regs[0x32], (uint16_t)x);
    pack_le16(&s_adxl_regs[0x34], (uint16_t)y);
    pack_le16(&s_adxl_regs[0x36], (uint16_t)z);
}

void sim_mmc_present(int present) { s_mmc_present = present; }
void sim_mmc_set_id(uint8_t id) { s_mmc_regs[0x39] = id; }

static uint32_t mgauss_to_raw20(int32_t mg)
{
    int32_t v = 524288 + mg * 16;
    if (v < 0) { v = 0; }
    if (v > 1048575) { v = 1048575; }
    return (uint32_t)v;
}

void sim_mmc_set_mgauss(int32_t mx, int32_t my, int32_t mz)
{
    uint32_t rx = mgauss_to_raw20(mx);
    uint32_t ry = mgauss_to_raw20(my);
    uint32_t rz = mgauss_to_raw20(mz);
    s_mmc_regs[0x00] = (uint8_t)((rx >> 12) & 0xFFu);
    s_mmc_regs[0x01] = (uint8_t)((rx >> 4) & 0xFFu);
    s_mmc_regs[0x02] = (uint8_t)((ry >> 12) & 0xFFu);
    s_mmc_regs[0x03] = (uint8_t)((ry >> 4) & 0xFFu);
    s_mmc_regs[0x04] = (uint8_t)((rz >> 12) & 0xFFu);
    s_mmc_regs[0x05] = (uint8_t)((rz >> 4) & 0xFFu);
    s_mmc_regs[0x06] = (uint8_t)((rx & 0xFu) << 4);
    s_mmc_regs[0x07] = (uint8_t)((ry & 0xFu) << 4);
    s_mmc_regs[0x08] = (uint8_t)((rz & 0xFu) << 4);
}

void sim_flash_present(int present) { s_flash_present = present; }

void sim_flash_prefill_pages(uint32_t page_count)
{
    for (uint32_t p = 0u; p < page_count && (p * 256u) < SIM_FLASH_SIZE; p++) {
        uint8_t *pg = &s_flash_mem[p * 256u];
        pg[0] = 0x4Bu;
        pg[1] = 0x52u;
        pg[2] = 0x01u;
        pg[3] = 0x00u;
    }
}

const uint8_t *sim_flash_raw_mem(void) { return s_flash_mem; }

const char *sim_uart_buf(void) { return s_uart; }
size_t sim_uart_len(void) { return s_uart_len; }
void sim_uart_clear(void) { s_uart_len = 0u; s_uart[0] = '\0'; }
int sim_led_state(void) { return s_led; }

void sim_uart_inject_rx(const char *cmd)
{
    if (cmd == NULL) {
        return;
    }
    for (size_t i = 0u; cmd[i] != '\0' && (s_uart_rx_head - s_uart_rx_tail) < UART_RX_CAP; i++) {
        s_uart_rx[s_uart_rx_head % UART_RX_CAP] = (uint8_t)cmd[i];
        s_uart_rx_head++;
    }
}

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

int hal_uart_read_byte(uint8_t *out)
{
    if (out == NULL || s_uart_rx_head == s_uart_rx_tail) {
        return 0;
    }
    *out = s_uart_rx[s_uart_rx_tail % UART_RX_CAP];
    s_uart_rx_tail++;
    return 1;
}

static void sim_flash_xfer(const uint8_t *all_tx, uint8_t *all_rx, size_t total)
{
    uint8_t cmd = all_tx[0];
    if (cmd == 0xABu) {
        return;
    }
    if (cmd == 0x9Fu && total >= 4u) {
        all_rx[1] = 0xEFu;   /* Winbond */
        all_rx[2] = 0x40u;
        all_rx[3] = 0x10u;   /* 2^16 = 64 KB simulated */
        return;
    }
    if (cmd == 0x06u) {
        s_flash_wren = 1;
        return;
    }
    if (cmd == 0x05u && total >= 2u) {
        uint8_t sr1 = (s_flash_wren != 0) ? 0x02u : 0x00u;
        if (s_flash_busy_polls > 0u) {
            sr1 |= 0x01u;
            s_flash_busy_polls--;
        }
        all_rx[1] = sr1;
        return;
    }
    if (cmd == 0x03u && total >= 5u) {
        uint32_t addr = ((uint32_t)all_tx[1] << 16) | ((uint32_t)all_tx[2] << 8) | (uint32_t)all_tx[3];
        for (size_t i = 4u; i < total; i++) {
            uint32_t a = addr + (uint32_t)(i - 4u);
            all_rx[i] = (a < SIM_FLASH_SIZE) ? s_flash_mem[a] : 0xFFu;
        }
        return;
    }
    if (cmd == 0x02u && total >= 5u) {
        if (s_flash_wren != 0 && s_flash_busy_polls == 0u) {
            uint32_t addr = ((uint32_t)all_tx[1] << 16) | ((uint32_t)all_tx[2] << 8) | (uint32_t)all_tx[3];
            for (size_t i = 4u; i < total; i++) {
                uint32_t a = addr + (uint32_t)(i - 4u);
                if (a < SIM_FLASH_SIZE) {
                    s_flash_mem[a] &= all_tx[i];    /* NOR flash only clears 1 -> 0 */
                }
            }
            s_flash_wren = 0;
            s_flash_busy_polls = 2u;                /* busy for 2 status polls */
        }
        return;
    }
    if (cmd == 0x20u && total >= 4u) {
        if (s_flash_wren != 0 && s_flash_busy_polls == 0u) {
            uint32_t addr = ((uint32_t)all_tx[1] << 16) | ((uint32_t)all_tx[2] << 8) | (uint32_t)all_tx[3];
            addr &= ~4095u;
            if (addr + 4096u <= SIM_FLASH_SIZE) {
                memset(&s_flash_mem[addr], 0xFF, 4096u);
            }
            s_flash_wren = 0;
            s_flash_busy_polls = 2u;
        }
        return;
    }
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

    int present = 0;
    if (id == HAL_SPI_BARO)  { present = s_bmp_present; }
    if (id == HAL_SPI_MPU)   { present = s_mpu_present; }
    if (id == HAL_SPI_LIS)   { present = s_lis_present; }
    if (id == HAL_SPI_ADXL)  { present = (s_adxl_present && !s_adxl_on_i2c); }
    if (id == HAL_SPI_FLASH) { present = s_flash_present; }

    if (!present) {
        if (rx != NULL) {
            memset(rx, 0xFF, data_len);
        }
        return HAL_OK;
    }

    uint8_t all_tx[HAL_SPI_MAX_XFER];
    uint8_t all_rx[HAL_SPI_MAX_XFER];
    memset(all_tx, 0xFF, total);
    memset(all_rx, 0, total);
    if (hdr_len > 0u) {
        memcpy(all_tx, hdr, hdr_len);
    }
    if (data_len > 0u && tx != NULL) {
        memcpy(&all_tx[hdr_len], tx, data_len);
    }

    if (id == HAL_SPI_BARO) {
        if ((all_tx[0] & 0x80u) != 0u) {
            uint8_t reg = all_tx[0];
            for (size_t i = 1u; i < total; i++) {
                all_rx[i] = s_bmp_regs[(uint8_t)(reg + (uint8_t)(i - 1u))];
            }
        } else if (total >= 2u) {
            s_bmp_regs[(uint8_t)(all_tx[0] | 0x80u)] = all_tx[1];
        }
    } else if (id == HAL_SPI_MPU) {
        uint8_t reg = (uint8_t)(all_tx[0] & 0x7Fu);
        if ((all_tx[0] & 0x80u) != 0u) {
            for (size_t i = 1u; i < total; i++) {
                all_rx[i] = s_mpu_regs[(reg + i - 1u) & 0x7Fu];
            }
        } else if (total >= 2u) {
            if (reg != 0x75u) {
                s_mpu_regs[reg] = all_tx[1];
            }
        }
    } else if (id == HAL_SPI_LIS) {
        uint8_t reg = (uint8_t)(all_tx[0] & 0x3Fu);
        if ((all_tx[0] & 0x80u) != 0u) {
            for (size_t i = 1u; i < total; i++) {
                all_rx[i] = s_lis_regs[(reg + i - 1u) & 0x3Fu];
            }
        } else if (total >= 2u) {
            if (reg != 0x0Fu) {
                s_lis_regs[reg] = all_tx[1];
            }
        }
    } else if (id == HAL_SPI_ADXL) {
        uint8_t reg = (uint8_t)(all_tx[0] & 0x3Fu);
        if ((all_tx[0] & 0x80u) != 0u) {
            for (size_t i = 1u; i < total; i++) {
                all_rx[i] = s_adxl_regs[(reg + i - 1u) & 0x3Fu];
            }
        } else if (total >= 2u) {
            s_adxl_regs[reg] = all_tx[1];
        }
    } else if (id == HAL_SPI_FLASH) {
        sim_flash_xfer(all_tx, all_rx, total);
    }

    if (rx != NULL && data_len > 0u) {
        memcpy(rx, &all_rx[hdr_len], data_len);
    }
    return HAL_OK;
}

hal_status_t hal_spi_transfer(hal_spi_id_t id, const uint8_t *tx, uint8_t *rx, size_t len)
{
    return hal_spi_transfer_sg(id, NULL, 0u, tx, rx, len);
}

hal_status_t hal_i2c_write(uint8_t addr7, const uint8_t *tx, size_t len)
{
    if (tx == NULL || len == 0u || len > HAL_I2C_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    if (addr7 == 0x30u) {
        if (!s_mmc_present) {
            return HAL_ERR_DEVICE;
        }
        if (len >= 2u) {
            uint8_t reg = (uint8_t)(tx[0] & 0x3Fu);
            if (reg != 0x39u) {
                s_mmc_regs[reg] = tx[1];
            }
        }
        return HAL_OK;
    }
    if (addr7 == 0x53u) {
        if (!s_adxl_present || !s_adxl_on_i2c) {
            return HAL_ERR_DEVICE;
        }
        if (len >= 2u) {
            uint8_t reg = (uint8_t)(tx[0] & 0x3Fu);
            s_adxl_regs[reg] = tx[1];
        }
        return HAL_OK;
    }
    return HAL_ERR_DEVICE;
}

hal_status_t hal_i2c_read(uint8_t addr7, uint8_t *rx, size_t len)
{
    if (rx == NULL || len == 0u || len > HAL_I2C_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    return hal_i2c_read_regs(addr7, 0x00u, rx, len);
}

hal_status_t hal_i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    uint8_t b[2];
    b[0] = reg;
    b[1] = val;
    return hal_i2c_write(addr7, b, 2u);
}

hal_status_t hal_i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *rx, size_t len)
{
    if (rx == NULL || len == 0u || len > HAL_I2C_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    if (addr7 == 0x30u) {
        if (!s_mmc_present) {
            return HAL_ERR_DEVICE;
        }
        for (size_t i = 0u; i < len; i++) {
            rx[i] = s_mmc_regs[(reg + i) & 0x3Fu];
        }
        return HAL_OK;
    }
    if (addr7 == 0x53u) {
        if (!s_adxl_present || !s_adxl_on_i2c) {
            return HAL_ERR_DEVICE;
        }
        for (size_t i = 0u; i < len; i++) {
            rx[i] = s_adxl_regs[(reg + i) & 0x3Fu];
        }
        return HAL_OK;
    }
    return HAL_ERR_DEVICE;
}
