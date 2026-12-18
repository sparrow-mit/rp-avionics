#pragma once
#include <stdint.h>
#include "hal/hal.h"

#define MMC56X3_I2C_ADDR 0x30u

typedef struct {
    uint8_t product_id;   /* 0x10 */
} mmc56x3_dev_t;

typedef struct {
    int32_t  mgauss[3];   /* milligauss (1000 mG = 1 G = 100 uT) */
    uint32_t raw20[3];    /* unsigned 20-bit ADC readings */
} mmc56x3_sample_t;

hal_status_t mmc56x3_init(mmc56x3_dev_t *dev);
hal_status_t mmc56x3_read_sample(mmc56x3_dev_t *dev, mmc56x3_sample_t *out);
int32_t      mmc56x3_raw20_to_mgauss(uint32_t raw20);
