#include "drivers/mpu6500.h"

#define REG_SMPLRT_DIV        0x19u
#define REG_CONFIG            0x1Au
#define REG_GYRO_CONFIG       0x1Bu
#define REG_ACCEL_CONFIG      0x1Cu
#define REG_ACCEL_CONFIG2     0x1Du
#define REG_ACCEL_XOUT_H      0x3Bu
#define REG_SIGNAL_PATH_RESET 0x68u
#define REG_USER_CTRL         0x6Au
#define REG_PWR_MGMT_1        0x6Bu
#define REG_PWR_MGMT_2        0x6Cu
#define REG_WHO_AM_I          0x75u

#define ID_MPU6500            0x70u
#define ID_MPU9250            0x71u
#define ID_MPU9255            0x73u

#define USER_CTRL_I2C_IF_DIS  0x10u
#define GYRO_FS_2000DPS       0x18u
#define ACCEL_FS_16G          0x18u
#define DLPF_184HZ            0x01u

static hal_status_t read_reg(uint8_t reg, uint8_t *val)
{
    uint8_t cmd = (uint8_t)(reg | 0x80u);
    return hal_spi_transfer_sg(HAL_SPI_MPU, &cmd, 1u, NULL, val, 1u);
}

static hal_status_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    tx[0] = (uint8_t)(reg & 0x7Fu);
    tx[1] = val;
    return hal_spi_transfer(HAL_SPI_MPU, tx, NULL, 2u);
}

static int16_t i16_be(const uint8_t *b)
{
    return (int16_t)(((uint16_t)b[0] << 8) | (uint16_t)b[1]);
}

int32_t mpu6500_raw_to_mg(int16_t raw)
{
    /* +/-16 g = 2048 LSB/g = 125 / 256 mg/LSB */
    int32_t v = (int32_t)raw * 125;
    return (v + 128) >> 8;
}

int32_t mpu6500_raw_to_dps10(int16_t raw)
{
    /* +/-2000 dps = 16.4 LSB/dps -> 10 / 16.4 = 0.60976 dps10/LSB; 1249 / 2048 = 0.60986 */
    int32_t v = (int32_t)raw * 1249;
    return (v + 1024) >> 11;
}

hal_status_t mpu6500_init(mpu6500_dev_t *dev)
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
    if (id != ID_MPU6500 && id != ID_MPU9250 && id != ID_MPU9255) {
        return HAL_ERR_DEVICE;
    }

    /* Soft reset, then immediately lock out the internal I2C slave for shared-SPI safety. */
    st = write_reg(REG_PWR_MGMT_1, 0x80u);
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(10000u);

    st = write_reg(REG_SIGNAL_PATH_RESET, 0x07u);
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(10000u);

    st = write_reg(REG_PWR_MGMT_1, 0x01u);            /* wake, auto-select PLL clock */
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_PWR_MGMT_2, 0x00u);            /* enable all 6 axes */
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_USER_CTRL, USER_CTRL_I2C_IF_DIS);
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(1000u);

    st = write_reg(REG_CONFIG, DLPF_184HZ);           /* 1 kHz gyro rate, 184 Hz DLPF */
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_SMPLRT_DIV, 0x01u);            /* 500 Hz sample rate */
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_GYRO_CONFIG, GYRO_FS_2000DPS);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_ACCEL_CONFIG, ACCEL_FS_16G);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_ACCEL_CONFIG2, DLPF_184HZ);    /* 1 kHz accel rate, 184 Hz DLPF */
    if (st != HAL_OK) {
        return st;
    }

    uint8_t back = 0u;
    st = read_reg(REG_ACCEL_CONFIG, &back);
    if (st != HAL_OK) {
        return st;
    }
    return (back == ACCEL_FS_16G) ? HAL_OK : HAL_ERR_BUS;
}

hal_status_t mpu6500_read_sample(mpu6500_dev_t *dev, mpu6500_sample_t *out)
{
    if (dev == NULL || out == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t cmd = (uint8_t)(REG_ACCEL_XOUT_H | 0x80u);
    uint8_t d[14];
    hal_status_t st = hal_spi_transfer_sg(HAL_SPI_MPU, &cmd, 1u, NULL, d, sizeof d);
    if (st != HAL_OK) {
        return st;
    }

    out->flags = 0u;
    for (uint32_t a = 0u; a < 3u; a++) {
        int16_t ra = i16_be(&d[2u * a]);
        int16_t rg = i16_be(&d[8u + 2u * a]);
        out->raw_accel[a]  = ra;
        out->accel_mg[a]   = (int16_t)mpu6500_raw_to_mg(ra);
        out->raw_gyro[a]   = rg;
        out->gyro_dps10[a] = (int16_t)mpu6500_raw_to_dps10(rg);
        if (ra >= 32760 || ra <= -32760) {
            out->flags |= MPU6500_FLAG_ACCEL_SAT;
        }
        if (rg >= 32760 || rg <= -32760) {
            out->flags |= MPU6500_FLAG_GYRO_SAT;
        }
    }
    int16_t raw_t = i16_be(&d[6]);
    /* T_degC = raw_t / 333.87 + 21.0 -> 0.01 deg C ~ (raw_t * 307 + 512) >> 10 + 2100 */
    out->temp_c100 = (int16_t)((((int32_t)raw_t * 307 + 512) >> 10) + 2100);
    return HAL_OK;
}
