#pragma once
#include <stddef.h>
#include <stdint.h>

typedef enum {
    HAL_OK = 0,
    HAL_ERR_TIMEOUT,
    HAL_ERR_PARAM,
    HAL_ERR_BUS,
    HAL_ERR_DEVICE,
    HAL_ERR_NOT_READY
} hal_status_t;

typedef enum {
    HAL_SPI_BARO  = 0,   /* BMP280/BME280 on SPI0, CS=GP5  */
    HAL_SPI_MPU   = 1,   /* MPU-9250/6500 on SPI0, CS=GP6  */
    HAL_SPI_LIS   = 2,   /* LIS3DH        on SPI0, CS=GP7  */
    HAL_SPI_ADXL  = 3,   /* ADXL345       on SPI0, CS=GP8  */
    HAL_SPI_FLASH = 4,   /* W25Qxx Flash  on SPI1, CS=GP13 */
    HAL_SPI_COUNT
} hal_spi_id_t;

#define HAL_SPI_MAX_XFER 264u
#define HAL_I2C_MAX_XFER 32u

const char  *hal_target_name(void);
hal_status_t hal_board_init(void);
void         hal_led_set(int on);
void         hal_led_toggle(void);

hal_status_t hal_spi_transfer(
    hal_spi_id_t id,
    const uint8_t *tx,
    uint8_t *rx,
    size_t len
);

hal_status_t hal_spi_transfer_sg(
    hal_spi_id_t id,
    const uint8_t *hdr,
    size_t hdr_len,
    const uint8_t *tx,
    uint8_t *rx,
    size_t data_len
);

hal_status_t hal_i2c_write(uint8_t addr7, const uint8_t *tx, size_t len);
hal_status_t hal_i2c_read(uint8_t addr7, uint8_t *rx, size_t len);
hal_status_t hal_i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val);
hal_status_t hal_i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *rx, size_t len);

hal_status_t hal_uart_write(const uint8_t *data, size_t len);
void         hal_uart_set_banner(const uint8_t *data, size_t len);
size_t       hal_uart_tx_free(void);
void         hal_uart_pump(void);
int          hal_uart_read_byte(uint8_t *out);

uint64_t     hal_time_now_us(void);
void         hal_delay_us(uint32_t us);
void         hal_memory_barrier(void);
