#include <stdint.h>
#include "core/app.h"
#include "hal/hal.h"

#define TICK_US 2500u   /* 400 Hz base tick */

int main(void)
{
    (void)avionics_init();   /* keep running on partial sensor faults for diag & reprobe */

    uint64_t next = hal_time_now_us() + TICK_US;
    uint32_t tick = 0u;

    for (;;) {
        avionics_step_io();
        uint64_t now = hal_time_now_us();
        if ((int64_t)(now - next) >= 0) {
            if ((now - next) > TICK_US) {
                avionics_note_overrun();
                next = now;
            }
            next += TICK_US;

            avionics_step_imu_400hz();
            uint32_t slot = tick & 7u;
            if (slot == 0u) {
                avionics_step_baro_50hz();
            } else if (slot == 2u) {
                avionics_step_mag_50hz();
            } else if (slot == 4u) {
                avionics_step_telem_50hz();
            } else if (slot == 6u) {
                avionics_step_flash_50hz();
            }
            tick++;
        }
    }
}
