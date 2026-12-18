#pragma once
#include <stdint.h>
#include "hal/hal.h"

#define ADXL345_FLAG_SATURATED 0x01u
#define ADXL345_I2C_ADDR       0x53u

typedef struct {
    uint8_t dev_id;
    uint8_t on_i2c;   /* 0 = SPI0 (GP8), 1 = I2C0 (0x53) fallback */
} adxl345_dev_t;

typedef struct {
    int16_t mg[3];
    int16_t raw[3];
    uint8_t flags;
} adxl345_sample_t;

hal_status_t adxl345_init(adxl345_dev_t *dev);
hal_status_t adxl345_read_sample(adxl345_dev_t *dev, adxl345_sample_t *out);
int32_t      adxl345_raw_to_mg(int16_t raw);
