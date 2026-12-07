#include "drivers/bmp280.h"

#define REG_SPL06_ID   0x0Du
#define REG_CAL        0x88u
#define REG_ID         0xD0u
#define REG_RESET      0xE0u
#define REG_STATUS     0xF3u
#define REG_CTRL_HUM   0xF2u
#define REG_CTRL_MEAS  0xF4u
#define REG_CONFIG     0xF5u
#define REG_DATA       0xF7u

#define ID_BMP280      0x58u
#define ID_BME280      0x60u
#define CAL_LEN        24u
#define CONFIG_VALUE   0x04u   /* t_sb = 0.5 ms, IIR coefficient 2, SPI 4-wire */
#define CTRL_MEAS_VALUE 0x2Fu 
#define ADC_SKIPPED    0x80000

#define IM_UPDATE_TRIES 10u

static hal_status_t read_regs(uint8_t reg, uint8_t *buf, size_t n)
{
    uint8_t tx[HAL_SPI_MAX_XFER];
    uint8_t rx[HAL_SPI_MAX_XFER];
    if (n == 0u || n + 1u > HAL_SPI_MAX_XFER) {
        return HAL_ERR_PARAM;
    }
    for (uint32_t i = 0u; i < HAL_SPI_MAX_XFER; i++) {
        tx[i] = 0u;
        rx[i] = 0u;
    }
    tx[0] = (uint8_t)(reg | 0x80u);
    hal_status_t st = hal_spi_transfer(HAL_SPI_BARO, tx, rx, n + 1u);
    if (st != HAL_OK) {
        return st;
    }
    for (size_t i = 0u; i < n; i++) {
        buf[i] = rx[i + 1u];
    }
    return HAL_OK;
}

static hal_status_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    tx[0] = (uint8_t)(reg & 0x7Fu);
    tx[1] = val;
    return hal_spi_transfer(HAL_SPI_BARO, tx, NULL, 2u);
}

static uint16_t u16_le(const uint8_t *b)
{
    return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

hal_status_t bmp280_init(bmp280_dev_t *dev)
{
    if (dev == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t id = 0u;
    hal_status_t st = read_regs(REG_ID, &id, 1u);     /* first CS edge latches SPI mode */
    if (st != HAL_OK) {
        return st;
    }
    st = read_regs(REG_ID, &id, 1u);                  /* fast presence check (< 35 us) */
    if (st != HAL_OK) {
        return st;
    }
    dev->chip_id = id;
    dev->diag_spl06_id = 0u;
    if (id != ID_BMP280 && id != ID_BME280) {
        (void)read_regs(REG_SPL06_ID, &dev->diag_spl06_id, 1u);
        return HAL_ERR_DEVICE;
    }

    st = write_reg(REG_RESET, 0xB6u);
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(3000u);

    uint8_t status = 1u;
    for (uint32_t i = 0u; i < IM_UPDATE_TRIES; i++) {
        st = read_regs(REG_STATUS, &status, 1u);
        if (st != HAL_OK) {
            return st;
        }
        if ((status & 0x01u) == 0u) {
            break;
        }
        hal_delay_us(1000u);
    }
    if ((status & 0x01u) != 0u) {
        return HAL_ERR_TIMEOUT;
    }

    st = read_regs(REG_ID, &id, 1u);
    if (st != HAL_OK) {
        return st;
    }
    dev->chip_id = id;
    if (id != ID_BMP280 && id != ID_BME280) {
        return HAL_ERR_DEVICE;
    }

    uint8_t c[CAL_LEN];
    st = read_regs(REG_CAL, c, CAL_LEN);
    if (st != HAL_OK) {
        return st;
    }
    dev->dig_t1 = u16_le(&c[0]);
    dev->dig_t2 = (int16_t)u16_le(&c[2]);
    dev->dig_t3 = (int16_t)u16_le(&c[4]);
    dev->dig_p1 = u16_le(&c[6]);
    dev->dig_p2 = (int16_t)u16_le(&c[8]);
    dev->dig_p3 = (int16_t)u16_le(&c[10]);
    dev->dig_p4 = (int16_t)u16_le(&c[12]);
    dev->dig_p5 = (int16_t)u16_le(&c[14]);
    dev->dig_p6 = (int16_t)u16_le(&c[16]);
    dev->dig_p7 = (int16_t)u16_le(&c[18]);
    dev->dig_p8 = (int16_t)u16_le(&c[20]);
    dev->dig_p9 = (int16_t)u16_le(&c[22]);
    if (dev->dig_t1 == 0u || dev->dig_t1 == 0xFFFFu || dev->dig_p1 == 0u || dev->dig_p1 == 0xFFFFu) {
        return HAL_ERR_BUS;
    }

    dev->t_fine = 0;
    dev->last_adc_p = -1;
    dev->last_adc_t = -1;

    if (id == ID_BME280) {
        st = write_reg(REG_CTRL_HUM, 0x00u);          /* humidity off; must precede ctrl_meas */
        if (st != HAL_OK) {
            return st;
        }
    }
    st = write_reg(REG_CONFIG, CONFIG_VALUE);
    if (st != HAL_OK) {
        return st;
    }
    st = write_reg(REG_CTRL_MEAS, CTRL_MEAS_VALUE);
    if (st != HAL_OK) {
        return st;
    }
    uint8_t back = 0u;
    st = read_regs(REG_CTRL_MEAS, &back, 1u);
    if (st != HAL_OK) {
        return st;
    }
    return (back == CTRL_MEAS_VALUE) ? HAL_OK : HAL_ERR_BUS;
}

int32_t bmp280_compensate_temp_c100(bmp280_dev_t *dev, int32_t adc_t)
{
    int32_t t1 = (int32_t)dev->dig_t1;
    int32_t var1 = ((((adc_t >> 3) - (t1 << 1))) * (int32_t)dev->dig_t2) >> 11;
    int32_t d = (adc_t >> 4) - t1;
    int32_t var2 = (((d * d) >> 12) * (int32_t)dev->dig_t3) >> 14;
    dev->t_fine = var1 + var2;
    return (dev->t_fine * 5 + 128) >> 8;
}

uint32_t bmp280_compensate_press_q24_8(const bmp280_dev_t *dev, int32_t adc_p)
{
    int64_t var1 = (int64_t)dev->t_fine - 128000;
    int64_t var2 = var1 * var1 * (int64_t)dev->dig_p6;
    var2 = var2 + (var1 * (int64_t)dev->dig_p5) * ((int64_t)1 << 17);
    var2 = var2 + ((int64_t)dev->dig_p4) * ((int64_t)1 << 35);
    var1 = ((var1 * var1 * (int64_t)dev->dig_p3) >> 8) + (var1 * (int64_t)dev->dig_p2) * ((int64_t)1 << 12);
    var1 = ((((int64_t)1 << 47) + var1) * (int64_t)dev->dig_p1) >> 33;
    if (var1 == 0) {
        return 0u;
    }
    int64_t p = 1048576 - (int64_t)adc_p;
    p = ((p * ((int64_t)1 << 31) - var2) * 3125) / var1;
    var1 = ((int64_t)dev->dig_p9 * (p >> 13) * (p >> 13)) >> 25;
    var2 = ((int64_t)dev->dig_p8 * p) >> 19;
    p = ((p + var1 + var2) >> 8) + ((int64_t)dev->dig_p7 * 16);
    return (uint32_t)p;
}

hal_status_t bmp280_read_sample(bmp280_dev_t *dev, bmp280_sample_t *out)
{
    if (dev == NULL || out == NULL) {
        return HAL_ERR_PARAM;
    }
    uint8_t d[6];
    hal_status_t st = read_regs(REG_DATA, d, 6u);     /* one burst keeps P and T consistent */
    if (st != HAL_OK) {
        return st;
    }
    int32_t adc_p = (int32_t)(((uint32_t)d[0] << 12) | ((uint32_t)d[1] << 4) | ((uint32_t)d[2] >> 4));
    int32_t adc_t = (int32_t)(((uint32_t)d[3] << 12) | ((uint32_t)d[4] << 4) | ((uint32_t)d[5] >> 4));

    out->adc_p = adc_p;
    out->adc_t = adc_t;
    out->flags = 0u;
    out->temp_c100 = 0;
    out->press_q24_8 = 0u;
    out->press_pa = 0u;

    if (adc_p == ADC_SKIPPED || adc_t == ADC_SKIPPED) {
        out->flags |= BMP280_FLAG_SKIPPED;
        return HAL_ERR_NOT_READY;
    }
    if (adc_p == dev->last_adc_p && adc_t == dev->last_adc_t) {
        out->flags |= BMP280_FLAG_STALE;
    }
    dev->last_adc_p = adc_p;
    dev->last_adc_t = adc_t;

    out->temp_c100 = bmp280_compensate_temp_c100(dev, adc_t);
    out->press_q24_8 = bmp280_compensate_press_q24_8(dev, adc_p);
    out->press_pa = (out->press_q24_8 + 128u) >> 8;
    return HAL_OK;
}
