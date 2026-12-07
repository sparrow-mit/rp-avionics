#include <stdint.h>
#include "core/app.h"
#include "hal/hal.h"

#define TICK_US 2500u   //400hz

int main(void)
{
    (void)avionics_init();      //handel missing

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
	  if ((tick & 7u) == 0u) {
	      avionics_step_baro_50hz();
	  }
	  if ((tick & 7u) == 4u) {
	      avionics_step_telem_50hz();
	  }
	  tick++;
      }
    }
}
