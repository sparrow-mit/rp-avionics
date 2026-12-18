#pragma once
#include <stdint.h>
#include "hal/hal.h"

#define MPU6500_FLAG_ACCEL_SAT 0x01u
#define MPU6500_FLAG_GYRO_SAT  0x02u

typedef struct {
    uint8_t chip_id;   /* 0x70 MPU-6500, 0x71 MPU-9250, 0x73 MPU-9255 */
} mpu6500_dev_t;

typedef struct {
    int16_t accel_mg[3];
    int16_t gyro_dps10[3];   /* 0.1 deg/s units */
    int16_t temp_c100;       /* 0.01 deg C */
    int16_t raw_accel[3];
    int16_t raw_gyro[3];
    uint8_t flags;
} mpu6500_sample_t;

hal_status_t mpu6500_init(mpu6500_dev_t *dev);
hal_status_t mpu6500_read_sample(mpu6500_dev_t *dev, mpu6500_sample_t *out);
int32_t      mpu6500_raw_to_mg(int16_t raw);
int32_t      mpu6500_raw_to_dps10(int16_t raw);
