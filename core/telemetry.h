#pragma once
#include <stddef.h>
#include <stdint.h>

#define TELEM_FLAG_BARO_OK        (1u << 0)
#define TELEM_FLAG_MPU_OK         (1u << 1)
#define TELEM_FLAG_LIS_OK         (1u << 2)
#define TELEM_FLAG_ADXL_OK        (1u << 3)
#define TELEM_FLAG_MAG_OK         (1u << 4)
#define TELEM_FLAG_FLASH_OK       (1u << 5)
#define TELEM_FLAG_P0_LOCKED      (1u << 6)
#define TELEM_FLAG_IMU_SAT        (1u << 7)
#define TELEM_FLAG_ACCEL_MISMATCH (1u << 8)
#define TELEM_FLAG_FLASH_FULL     (1u << 9)
#define TELEM_FLAG_UART_DROP      (1u << 10)
#define TELEM_FLAG_OVERRUN        (1u << 11)

typedef struct {
    uint32_t t_us;
    int16_t  ax_mg, ay_mg, az_mg;             /* active primary 50 Hz avg (MPU -> LIS -> ADXL) */
    int16_t  peak_az_mg;                      /* signed peak vertical impulse in 8-sample window */
    int16_t  gx_dps10, gy_dps10, gz_dps10;    /* MPU-9250/6500 gyro in 0.1 deg/s */
    int16_t  mpu_mg[3];                       /* MPU-9250/6500 50 Hz avg accel */
    int16_t  lis_mg[3];                       /* LIS3DH 50 Hz avg accel */
    int16_t  adxl_mg[3];                      /* ADXL345 50 Hz avg accel */
    int16_t  mag_mgauss[3];                   /* MMC56x3 magnetic field in mG */
    uint32_t press_pa;
    int16_t  temp_c100;
    int32_t  rel_alt_cm;
    uint32_t flash_pages;                     /* committed/used 256-byte NOR flash pages */
    uint16_t flags;
} telem_sample_t;

/* Bounded text builders. Each returns the new position, never writes past cap. */
size_t telem_append_str(char *buf, size_t cap, size_t pos, const char *s);
size_t telem_append_u32(char *buf, size_t cap, size_t pos, uint32_t v);
size_t telem_append_i32(char *buf, size_t cap, size_t pos, int32_t v);
size_t telem_append_hex8(char *buf, size_t cap, size_t pos, uint8_t v);

#define TELEM_CSV_HEADER \
    "t_us,ax_mg,ay_mg,az_mg,peak_az_mg,gx_dps10,gy_dps10,gz_dps10," \
    "lis_az_mg,adxl_az_mg,mx_mg,my_mg,mz_mg,press_pa,temp_c100,alt_cm,flash_pg,flags"

/* One CSV line terminated by "\r\n". Returns length, 0 if it does not fit. */
size_t telem_format_csv(const telem_sample_t *s, char *buf, size_t cap);
