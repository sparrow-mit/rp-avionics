#pragma once
#include <stdint.h>
#include "hal/hal.h"

#define BMP280_FLAG_STALE   0x01u   /* identical raw data to the previous read */
#define BMP280_FLAG_SKIPPED 0x02u   /* sensor reported "measurement skipped" (0x80000) */

typedef struct {
    uint8_t  chip_id;         /* 0x58 BMP280, 0x60 BME280 */
    uint8_t  diag_spl06_id;   /* value at 0x0D, read only when chip_id is unknown */
    uint16_t dig_t1;
    int16_t  dig_t2, dig_t3;
    uint16_t dig_p1;
    int16_t  dig_p2, dig_p3, dig_p4, dig_p5, dig_p6, dig_p7, dig_p8, dig_p9;
    int32_t  t_fine;
    int32_t  last_adc_p;
    int32_t  last_adc_t;
} bmp280_dev_t;

typedef struct {
    int32_t  adc_p;
    int32_t  adc_t;
    int32_t  temp_c100;
    uint32_t press_q24_8;     /* Pa in Q24.8 */
    uint32_t press_pa;
    uint8_t  flags;
} bmp280_sample_t;

hal_status_t bmp280_init(bmp280_dev_t *dev);
hal_status_t bmp280_read_sample(bmp280_dev_t *dev, bmp280_sample_t *out);
int32_t      bmp280_compensate_temp_c100(bmp280_dev_t *dev, int32_t adc_t);
uint32_t     bmp280_compensate_press_q24_8(const bmp280_dev_t *dev, int32_t adc_p);
