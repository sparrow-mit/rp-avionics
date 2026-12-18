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

static hal_status_t read_reg_bus(int on_i2c, uint8_t reg, uint8_t *val)
{
    if (on_i2c != 0) {
        return hal_i2c_read_regs(ADXL345_I2C_ADDR, reg, val, 1u);
    }
    uint8_t cmd = (uint8_t)(reg | 0x80u);
    return hal_spi_transfer_sg(HAL_SPI_ADXL, &cmd, 1u, NULL, val, 1u);
}

static hal_status_t write_reg_bus(int on_i2c, uint8_t reg, uint8_t val)
{
    if (on_i2c != 0) {
        return hal_i2c_write_reg(ADXL345_I2C_ADDR, reg, val);
    }
    uint8_t tx[2];
    tx[0] = (uint8_t)(reg & 0x3Fu);
    tx[1] = val;
    return hal_spi_transfer(HAL_SPI_ADXL, tx, NULL, 2u);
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
    dev->on_i2c = 0u;
    hal_status_t st = read_reg_bus(0, REG_DEVID, &id);
    if (st != HAL_OK || id != DEVID_VALUE) {
        /* Fallback probe on I2C0 @ 0x53 (zero-IC shared-SPI isolation option). */
        uint8_t i2c_id = 0u;
        hal_status_t ist = read_reg_bus(1, REG_DEVID, &i2c_id);
        if (ist == HAL_OK && i2c_id == DEVID_VALUE) {
            dev->on_i2c = 1u;
            id = i2c_id;
            st = HAL_OK;
        } else {
            dev->dev_id = id;
            return (st != HAL_OK) ? st : HAL_ERR_DEVICE;
        }
    }
    dev->dev_id = id;

    int bus = (int)dev->on_i2c;
    st = write_reg_bus(bus, REG_DATA_FORMAT, FORMAT_FULL_16G);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg_bus(bus, REG_BW_RATE, BW_RATE_400HZ);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg_bus(bus, REG_POWER_CTL, POWER_MEASURE);
    if (st != HAL_OK) {
        return st;
    }

    uint8_t fmt = 0u;
    st = read_reg_bus(bus, REG_DATA_FORMAT, &fmt);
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
    uint8_t d[6];
    hal_status_t st;
    if (dev->on_i2c != 0u) {
        st = hal_i2c_read_regs(ADXL345_I2C_ADDR, REG_DATAX0, d, sizeof d);
    } else {
        uint8_t cmd = (uint8_t)(REG_DATAX0 | 0xC0u);   /* read + multi-byte */
        st = hal_spi_transfer_sg(HAL_SPI_ADXL, &cmd, 1u, NULL, d, sizeof d);
    }
    if (st != HAL_OK) {
        return st;
    }

    out->flags = 0u;
    for (uint32_t a = 0u; a < 3u; a++) {
        int16_t raw = (int16_t)((uint16_t)d[2u * a] | ((uint16_t)d[2u * a + 1u] << 8));
        out->raw[a] = raw;
        out->mg[a]  = (int16_t)adxl345_raw_to_mg(raw);
        if (raw >= 4095 || raw <= -4095) {
            out->flags |= ADXL345_FLAG_SATURATED;
        }
    }
    return HAL_OK;
}
