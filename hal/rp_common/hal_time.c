#include "hal/hal.h"
#include "regs.h"

#define DELAY_MAX_US     50000u
#define DELAY_LOOP_LIMIT 20000000u

uint64_t hal_time_now_us(void)
{
    /* TIMERAWH/TIMERAWL have no latch side effects. Constant time, no loop. */
    uint32_t hi  = REG32(TIMER_BASE + 0x24u);
    uint32_t lo  = REG32(TIMER_BASE + 0x28u);
    uint32_t hi2 = REG32(TIMER_BASE + 0x24u);
    if (hi2 != hi) {            /* low word wrapped between the reads */
        hi = hi2;
        lo = REG32(TIMER_BASE + 0x28u);
    }
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

void hal_delay_us(uint32_t us)
{
    if (us > DELAY_MAX_US) {
        us = DELAY_MAX_US;
    }
    uint64_t start = hal_time_now_us();
    for (uint32_t i = 0u; i < DELAY_LOOP_LIMIT; i++) {
        if ((i & 0xFFu) == 0u) {
            hal_uart_pump();             /* service USB/UART during boot/sensor waits */
        }
        if ((hal_time_now_us() - start) >= (uint64_t)us) {
            break;
        }
    }
}

void hal_memory_barrier(void)
{
    __asm__ __volatile__("dmb" ::: "memory");
}
