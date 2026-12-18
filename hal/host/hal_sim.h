#pragma once
/* Host simulation of the HAL: fake clock, scripted SPI0/SPI1/I2C0 sensors,
 * simulated 64 KB W25Qxx NOR flash with busy countdown, and UART TX/RX capture. */
#include <stddef.h>
#include <stdint.h>

#define SIM_FLASH_SIZE 65536u   /* 64 KB = 256 pages = 16 sectors */

void        sim_reset(void);
void        sim_advance_us(uint64_t us);

/* BMP280 / BME280 (SPI0 CS=GP5) */
void        sim_bmp_present(int present);
void        sim_bmp_set_id(uint8_t id);
void        sim_bmp_set_spl06_id(uint8_t id);
void        sim_bmp_set_calib(const uint8_t cal[24]);
void        sim_bmp_set_adc(int32_t adc_p, int32_t adc_t);

/* MPU-9250 / MPU-6500 (SPI0 CS=GP6) */
void        sim_mpu_present(int present);
void        sim_mpu_set_id(uint8_t id);
void        sim_mpu_set_raw(int16_t ax, int16_t ay, int16_t az, int16_t temp,
                            int16_t gx, int16_t gy, int16_t gz);
int         sim_mpu_i2c_disabled(void);

/* LIS3DH (SPI0 CS=GP7) */
void        sim_lis_present(int present);
void        sim_lis_set_raw12(int16_t x12, int16_t y12, int16_t z12);
uint8_t     sim_lis_reg17(void);

/* ADXL345 (SPI0 CS=GP8, or I2C0 @ 0x53 fallback) */
void        sim_adxl_present(int present);
void        sim_adxl_use_i2c(int use_i2c);
void        sim_adxl_set_raw(int16_t x, int16_t y, int16_t z);

/* MMC56x3 (I2C0 @ 0x30) */
void        sim_mmc_present(int present);
void        sim_mmc_set_id(uint8_t id);
void        sim_mmc_set_mgauss(int32_t mx, int32_t my, int32_t mz);

/* 7Semi W25Qxx NOR Flash (SPI1 CS=GP13) */
void        sim_flash_present(int present);
void        sim_flash_prefill_pages(uint32_t page_count);
const uint8_t *sim_flash_raw_mem(void);

/* UART TX capture, RX command injection & virtual LED */
const char *sim_uart_buf(void);
size_t      sim_uart_len(void);
void        sim_uart_clear(void);
void        sim_uart_inject_rx(const char *cmd);
int         sim_led_state(void);
