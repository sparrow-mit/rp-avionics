#include "drivers/lis3dh.h"

#define REG_WHO_AM_I    0x0Fu
#define REG_I2C_CFG     0x17u
#define REG_CTRL_REG1   0x20u
#define REG_CTRL_REG4   0x23u
#define REG_OUT_X_L     0x28u

#define WHO_AM_I_VALUE  0x33u
#define I2C_DISABLE_BIT 0x80u
#define CTRL1_400HZ_XYZ 0x77u   /* ODR=400 Hz, LPen=0, Z/Y/X enabled */
#define CTRL4_BDU_16G_HR 0xB8u  /* BDU=1, BLE=0, FS=+/-16g (11), HR=1 (12-bit), 4-wire SPI */

static hal_status_t read_reg(uint8_t reg, uint8_t *val)
{
    uint8_t cmd = (uint8_t)(reg | 0x80u);
    return hal_spi_transfer_sg(HAL_SPI_LIS, &cmd, 1u, NULL, val, 1u);
}

static hal_status_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    tx[0] = (uint8_t)(reg & 0x3Fu);
    tx[1] = val;
    return hal_spi_transfer(HAL_SPI_LIS, tx, NULL, 2u);
}

static int16_t extract_raw12(uint16_t raw16_le)
{
    uint16_t u12 = raw16_le >> 4;
    if ((u12 & 0x0800u) != 0u) {
        return (int16_t)((int32_t)u12 - 4096);
    }
    return (int16_t)u12;
}

int32_t lis3dh_raw16_to_mg(uint16_t raw16_le)
{
    /* ST LIS3DH datasheet Table 4: +/-16 g High-Resolution (12-bit) = 12 mg/digit */
    return (int32_t)extract_raw12(raw16_le) * 12;
}

hal_status_t lis3dh_init(lis3dh_dev_t *dev)
{
    if (dev == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t id = 0u;
    hal_status_t st = read_reg(REG_WHO_AM_I, &id);
    if (st != HAL_OK) {
        return st;
    }
    dev->chip_id = id;
    if (id != WHO_AM_I_VALUE) {
        return HAL_ERR_DEVICE;
    }

    /* Disable internal I2C state machine when CS=1, preserving factory trim bits [6:0]. */
    uint8_t r17 = 0u;
    st = read_reg(REG_I2C_CFG, &r17);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_I2C_CFG, (uint8_t)(r17 | I2C_DISABLE_BIT));
    if (st != HAL_OK) {
        return st;
    }

    st = write_reg(REG_CTRL_REG4, CTRL4_BDU_16G_HR);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_CTRL_REG1, CTRL1_400HZ_XYZ);
    if (st != HAL_OK) {
        return st;
    }

    uint8_t back = 0u;
    st = read_reg(REG_CTRL_REG4, &back);
    if (st != HAL_OK) {
        return st;
    }
    return (back == CTRL4_BDU_16G_HR) ? HAL_OK : HAL_ERR_BUS;
}

hal_status_t lis3dh_read_sample(lis3dh_dev_t *dev, lis3dh_sample_t *out)
{
    if (dev == NULL || out == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t cmd = (uint8_t)(REG_OUT_X_L | 0xC0u);   /* read + auto-increment */
    uint8_t d[6];
    hal_status_t st = hal_spi_transfer_sg(HAL_SPI_LIS, &cmd, 1u, NULL, d, sizeof d);
    if (st != HAL_OK) {
        return st;
    }

    out->flags = 0u;
    for (uint32_t a = 0u; a < 3u; a++) {
        uint16_t raw16 = (uint16_t)((uint16_t)d[2u * a] | ((uint16_t)d[2u * a + 1u] << 8));
        int16_t d12 = extract_raw12(raw16);
        out->raw12[a] = d12;
        out->mg[a]    = (int16_t)((int32_t)d12 * 12);
        if (d12 >= 2047 || d12 <= -2047) {
            out->flags |= LIS3DH_FLAG_SATURATED;
        }
    }
    return HAL_OK;
}
