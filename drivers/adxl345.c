#include "drivers/adxl345.h"

#define REG_DEVID       0x00u
#define REG_BW_RATE     0x2Cu
#define REG_POWER_CTL   0x2Du
#define REG_DATA_FORMAT 0x31u
#define REG_DATAX0      0x32u

#define DEVID_VALUE     0xE5u
#define BW_RATE_400HZ   0x0Cu
#define FORMAT_FULL_16G 0x0Bu
#define POWER_MEASURE   0x08u

static hal_status_t read_reg(uint8_t reg, uint8_t *val)
{
    uint8_t tx[2];
    uint8_t rx[2];
    tx[0] = (uint8_t)(reg | 0x80u);
    tx[1] = 0u;
    rx[0] = 0u;
    rx[1] = 0u;
    hal_status_t st = hal_spi_transfer(HAL_SPI_IMU, tx, rx, 2u);
    if (st == HAL_OK) {
        *val = rx[1];
    }
    return st;
}

static hal_status_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    tx[0] = (uint8_t)(reg & 0x3Fu);
    tx[1] = val;
    return hal_spi_transfer(HAL_SPI_IMU, tx, NULL, 2u);
}

int32_t adxl345_raw_to_mg(int16_t raw)
{

    int32_t v = (int32_t)raw * 125;
    return (v + 16) >> 5;
}

hal_status_t adxl345_init(adxl345_dev_t *dev)
{
    if (dev == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t id = 0u;
    hal_status_t st = read_reg(REG_DEVID, &id);
    if (st != HAL_OK) {
        return st;
    }
    dev->dev_id = id;
    if (id != DEVID_VALUE) {
        return HAL_ERR_DEVICE;
    }

    st = write_reg(REG_DATA_FORMAT, FORMAT_FULL_16G);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_BW_RATE, BW_RATE_400HZ);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_POWER_CTL, POWER_MEASURE);
    if (st != HAL_OK) {
        return st;
    }

    uint8_t fmt = 0u;
    st = read_reg(REG_DATA_FORMAT, &fmt);
    if (st != HAL_OK) {
        return st;
    }
    return (fmt == FORMAT_FULL_16G) ? HAL_OK : HAL_ERR_BUS;
}

hal_status_t adxl345_read_sample(adxl345_dev_t *dev, adxl345_sample_t *out)
{
    if (dev == NULL || out == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t tx[7];
    uint8_t rx[7];
    tx[0] = (uint8_t)(REG_DATAX0 | 0xC0u);   /* read + multi-byte */
    for (uint32_t i = 1u; i < 7u; i++) {
        tx[i] = 0u;
    }
    for (uint32_t i = 0u; i < 7u; i++) {
        rx[i] = 0u;
    }
    hal_status_t st = hal_spi_transfer(HAL_SPI_IMU, tx, rx, 7u);
    if (st != HAL_OK) {
        return st;
    }

    out->flags = 0u;
    for (uint32_t a = 0u; a < 3u; a++) {
        int16_t raw = (int16_t)((uint16_t)rx[1u + 2u * a] | ((uint16_t)rx[2u + 2u * a] << 8));
        out->raw[a] = raw;
        out->mg[a]  = (int16_t)adxl345_raw_to_mg(raw);
        if (raw >= 4095 || raw <= -4095) {
            out->flags |= ADXL345_FLAG_SATURATED;
        }
    }
    return HAL_OK;
}
