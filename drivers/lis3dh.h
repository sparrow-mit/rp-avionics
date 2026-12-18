#pragma once
#include <stdint.h>
#include "hal/hal.h"

#define LIS3DH_FLAG_SATURATED 0x01u

typedef struct {
    uint8_t chip_id;   /* 0x33 */
} lis3dh_dev_t;

typedef struct {
    int16_t mg[3];
    int16_t raw12[3];
    uint8_t flags;
} lis3dh_sample_t;

hal_status_t lis3dh_init(lis3dh_dev_t *dev);
hal_status_t lis3dh_read_sample(lis3dh_dev_t *dev, lis3dh_sample_t *out);
int32_t      lis3dh_raw16_to_mg(uint16_t raw16_le);
