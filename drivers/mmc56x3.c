#include "drivers/mmc56x3.h"

#define REG_XOUT0       0x00u
#define REG_ODR         0x1Au
#define REG_CTRL0       0x1Bu
#define REG_CTRL1       0x1Cu
#define REG_CTRL2       0x1Du
#define REG_PRODUCT_ID  0x39u

#define PRODUCT_ID_VAL  0x10u
#define CTRL0_DO_SET    0x08u
#define CTRL0_CMM_SR    0xA0u   /* Cmm_freq_en (0x80) | Auto_SR_en (0x20) */
#define CTRL1_SW_RESET  0x80u
#define CTRL1_BW01      0x01u   /* ~3.5 ms measurement period */
#define CTRL2_CMM_EN    0x10u   /* continuous measurement mode */
#define ODR_50HZ        50u

int32_t mmc56x3_raw20_to_mgauss(uint32_t raw20)
{
    /* 20-bit midpoint = 524288 (2^19), nominal scale = 0.0625 mG/LSB = 1/16 mG/LSB. */
    int32_t centered = (int32_t)(raw20 & 0xFFFFFu) - 524288;
    if (centered >= 0) {
        return (centered + 8) / 16;
    }
    return (centered - 8) / 16;
}

hal_status_t mmc56x3_init(mmc56x3_dev_t *dev)
{
    if (dev == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t id = 0u;
    hal_status_t st = hal_i2c_read_regs(MMC56X3_I2C_ADDR, REG_PRODUCT_ID, &id, 1u);
    if (st != HAL_OK) {
        dev->product_id = 0u;
        return st;
    }
    dev->product_id = id;
    if (id != PRODUCT_ID_VAL) {
        return HAL_ERR_DEVICE;
    }

    st = hal_i2c_write_reg(MMC56X3_I2C_ADDR, REG_CTRL1, CTRL1_SW_RESET);
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(20000u);

    st = hal_i2c_write_reg(MMC56X3_I2C_ADDR, REG_CTRL0, CTRL0_DO_SET);
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(1000u);

    st = hal_i2c_write_reg(MMC56X3_I2C_ADDR, REG_CTRL1, CTRL1_BW01);
    if (st != HAL_OK) {
        return st;
    }
    st = hal_i2c_write_reg(MMC56X3_I2C_ADDR, REG_ODR, ODR_50HZ);
    if (st != HAL_OK) {
        return st;
    }
    st = hal_i2c_write_reg(MMC56X3_I2C_ADDR, REG_CTRL0, CTRL0_CMM_SR);
    if (st != HAL_OK) {
        return st;
    }
    return hal_i2c_write_reg(MMC56X3_I2C_ADDR, REG_CTRL2, CTRL2_CMM_EN);
}

hal_status_t mmc56x3_read_sample(mmc56x3_dev_t *dev, mmc56x3_sample_t *out)
{
    if (dev == NULL || out == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t d[9];
    hal_status_t st = hal_i2c_read_regs(MMC56X3_I2C_ADDR, REG_XOUT0, d, sizeof d);
    if (st != HAL_OK) {
        return st;
    }

    /* Xout0..Zout1 at d[0..5], Xout2..Zout2 upper nibbles at d[6..8]. */
    out->raw20[0] = ((uint32_t)d[0] << 12) | ((uint32_t)d[1] << 4) | ((uint32_t)d[6] >> 4);
    out->raw20[1] = ((uint32_t)d[2] << 12) | ((uint32_t)d[3] << 4) | ((uint32_t)d[7] >> 4);
    out->raw20[2] = ((uint32_t)d[4] << 12) | ((uint32_t)d[5] << 4) | ((uint32_t)d[8] >> 4);

    for (uint32_t a = 0u; a < 3u; a++) {
        out->mgauss[a] = mmc56x3_raw20_to_mgauss(out->raw20[a]);
    }
    return HAL_OK;
}
