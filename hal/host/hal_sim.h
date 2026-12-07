#pragma once
/* Host simulation of the HAL: fake clock, scripted BMP280/ADXL345 on two SPI buses, captured UART. */
#include <stddef.h>
#include <stdint.h>

void        sim_reset(void);
void        sim_advance_us(uint64_t us);

void        sim_bmp_present(int present);
void        sim_bmp_set_id(uint8_t id);
void        sim_bmp_set_spl06_id(uint8_t id);
void        sim_bmp_set_calib(const uint8_t cal[24]);
void        sim_bmp_set_adc(int32_t adc_p, int32_t adc_t);

void        sim_adxl_present(int present);
void        sim_adxl_set_raw(int16_t x, int16_t y, int16_t z);

const char *sim_uart_buf(void);
size_t      sim_uart_len(void);
void        sim_uart_clear(void);
int         sim_led_state(void);
