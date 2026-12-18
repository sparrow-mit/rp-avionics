#pragma once
/* Portable application layer. Run-to-completion step functions, no main(), no blocking.
 * Super-loop today (arch/common/main.c); FreeRTOS tasks later call the same functions. */
#include <stdint.h>
#include "core/ringbuf.h"
#include "core/telemetry.h"
#include "hal/hal.h"

#define IMU_WINDOW_SAMPLES 8u     /* 400 Hz -> 50 Hz boxcar */
#define P0_SAMPLES         64u

hal_status_t avionics_init(void);
void avionics_step_imu_400hz(void);
void avionics_step_baro_50hz(void);
void avionics_step_mag_50hz(void);
void avionics_step_telem_50hz(void);
void avionics_step_flash_50hz(void);
void avionics_step_io(void);
void avionics_note_overrun(void);

/* Inspection (tests, future tasks) */
int      avionics_bmp_online(void);
int      avionics_mpu_online(void);
int      avionics_lis_online(void);
int      avionics_adxl_online(void);
int      avionics_mmc_online(void);
int      avionics_flash_online(void);
int      avionics_p0_locked(void);
uint32_t avionics_telem_frames(void);
uint32_t avionics_telem_dropped(void);
uint32_t avionics_flash_pages(void);
telem_ring_t *avionics_ring(void);
/* Latest 2-sample (200 Hz) averaged acceleration, for later fusion work. Returns 0 if none yet. */
int avionics_get_accel_200hz(int16_t mg_out[3]);
