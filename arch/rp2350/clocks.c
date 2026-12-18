#include <stdint.h>
#include "regs.h"
#include "hal/rp_common/rp_internal.h"

#define XOSC_POLL_LIMIT  1000000u
#define PLL_POLL_LIMIT   1000000u
#define CLK_POLL_LIMIT   100000u

#define CLK_REF_CTRL      (CLOCKS_BASE + 0x30u)
#define CLK_REF_DIV       (CLOCKS_BASE + 0x34u)
#define CLK_REF_SELECTED  (CLOCKS_BASE + 0x38u)
#define CLK_SYS_CTRL      (CLOCKS_BASE + 0x3Cu)
#define CLK_SYS_DIV       (CLOCKS_BASE + 0x40u)
#define CLK_SYS_SELECTED  (CLOCKS_BASE + 0x44u)
#define CLK_PERI_CTRL     (CLOCKS_BASE + 0x48u)
#define CLK_PERI_DIV      (CLOCKS_BASE + 0x4Cu)
#define CLK_USB_CTRL      (CLOCKS_BASE + CLK_USB_CTRL_OFFSET)
#define CLK_USB_DIV       (CLOCKS_BASE + CLK_USB_DIV_OFFSET)

/* All RP2350 clock dividers use 16.16 fixed-point format (INT LSB = 16). */
#define CLK_DIV_1_0       (1u << 16)
#define CLK_CTRL_ENABLE   (1u << 11)

/* Drive both external status LED (GP15) and Pico 2 onboard LED (GP25). */
#define EARLY_LED_PIN_EXT 15u
#define EARLY_LED_MASK    ((1u << EARLY_LED_PIN_EXT) | (1u << BOARD_LED_PIN))

volatile uint32_t g_clk_fail_stage;

static int wait_reg_eq(uint32_t addr, uint32_t mask, uint32_t want, uint32_t limit)
{
    for (uint32_t i = 0u; i < limit; i++) {
        if ((REG32(addr) & mask) == want) {
            return 1;
        }
    }
    return 0;
}

static void nop_delay(uint32_t n)
{
    for (uint32_t i = 0u; i < n; i++) {
        __asm__ __volatile__("nop");
    }
}

/* Needs only IO_BANK0/PADS_BANK0/SIO (clocked by clk_sys, always running). */
static void led_early_init(void)
{
    uint32_t m = RESET_IO_BANK0 | RESET_PADS_BANK0;
    REG32(REG_ALIAS_CLR(RESETS_BASE)) = m;
    (void)wait_reg_eq(RESETS_BASE + 0x08u, m, m, CLK_POLL_LIMIT);
    REG32(IO_BANK0_BASE + 0x04u + EARLY_LED_PIN_EXT * 8u)   = 5u;
    REG32(PADS_BANK0_BASE + 0x04u + EARLY_LED_PIN_EXT * 4u) = PAD_DRIVE_4MA;
    REG32(IO_BANK0_BASE + 0x04u + BOARD_LED_PIN * 8u)       = 5u;
    REG32(PADS_BANK0_BASE + 0x04u + BOARD_LED_PIN * 4u)     = PAD_DRIVE_4MA;
    REG32(SIO_BASE + SIO_GPIO_OUT_SET) = EARLY_LED_MASK;
    REG32(SIO_BASE + SIO_GPIO_OE_SET)  = EARLY_LED_MASK;
}

/* Terminal diagnostic state (never returns). Tuned for 125 MHz Cortex-M33 (~2 cyc/iter):
 * code 1..8 = N slow (~400 ms) blinks + 1.6 s OFF pause.
 * code 0    = 10 rapid (~140 ms) blinks + 1.6 s OFF pause (CPU fault handler; never looks solid). */
void rp_blink_code_forever(uint32_t code)
{
    led_early_init();
    for (;;) {
        uint32_t count = (code == 0u) ? 10u : code;
        uint32_t half  = (code == 0u) ? 9000000u : 25000000u;
        for (uint32_t k = 0u; k < count; k++) {
            REG32(SIO_BASE + SIO_GPIO_OUT_SET) = EARLY_LED_MASK;
            nop_delay(half);
            REG32(SIO_BASE + SIO_GPIO_OUT_CLR) = EARLY_LED_MASK;
            nop_delay(half);
        }
        nop_delay(100000000u);
    }
}

static int pll_init(uint32_t base, uint32_t reset_mask, uint32_t fbdiv, uint32_t pd1, uint32_t pd2)
{
    REG32(REG_ALIAS_SET(RESETS_BASE)) = reset_mask;
    REG32(REG_ALIAS_CLR(RESETS_BASE)) = reset_mask;
    if (!wait_reg_eq(RESETS_BASE + 0x08u, reset_mask, reset_mask, CLK_POLL_LIMIT)) {
        return 0;
    }
    REG32(base + 0x00u) = 1u;                              /* REFDIV = 1 (12 MHz ref) */
    REG32(base + 0x08u) = fbdiv;                           /* FBDIV_INT */
    REG32(REG_ALIAS_CLR(base + 0x04u)) = (1u << 0) | (1u << 5);   /* clear PD, VCOPD */
    if (!wait_reg_eq(base + 0x00u, 1u << 31, 1u << 31, PLL_POLL_LIMIT)) {
        return 0;
    }
    REG32(base + 0x0Cu) = (pd1 << 16) | (pd2 << 12);       /* POSTDIV1, POSTDIV2 */
    REG32(REG_ALIAS_CLR(base + 0x04u)) = (1u << 3);        /* clear POSTDIVPD */
    return 1;
}

/* Matches pico-sdk runtime_init_clocks.c for RP2350:
 * 1. Park clk_sys and clk_ref on ROSC before touching XOSC/PLLs (safe after USB BOOTSEL reboot).
 * 2. Enable 12 MHz XOSC, set all 16.16 dividers to 1.0 (0x00010000).
 * 3. Bring up PLL_SYS (125 MHz) & PLL_USB (48 MHz), glitch-free enable clk_usb & clk_peri (12 MHz XOSC).
 * 4. Start TIMER0 1 us tick generator. */
void clocks_init(void)
{
    g_clk_fail_stage = 0u;
    led_early_init();

    /* Step 1: ensure 12 MHz XOSC is running & stable first (never rely on ROSC being active). */
    if ((REG32(XOSC_BASE + 0x04u) & (1u << 31)) == 0u) {
        REG32(XOSC_BASE + 0x0Cu) = 47u;                    /* ~1 ms startup delay at 12 MHz */
        REG32(XOSC_BASE + 0x00u) = 0xAA0u | (0xFABu << 12);
        if (!wait_reg_eq(XOSC_BASE + 0x04u, 1u << 31, 1u << 31, XOSC_POLL_LIMIT)) {
            g_clk_fail_stage = BOOT_FAIL_XOSC;
            return;
        }
    }

    /* Step 2: move clk_sys -> clk_ref and clk_ref -> XOSC / 1 (12 MHz) before touching PLLs. */
    REG32(REG_ALIAS_CLR(CLK_SYS_CTRL)) = 0x1u;
    if (!wait_reg_eq(CLK_SYS_SELECTED, 0x1u, 0x1u, CLK_POLL_LIMIT)) {
        g_clk_fail_stage = BOOT_FAIL_CLK_SYS_REF;
        return;
    }
    REG32(CLK_REF_DIV)  = CLK_DIV_1_0;
    REG32(CLK_REF_CTRL) = 2u;                              /* SRC = XOSC (glitchless, non-aux) */
    if (!wait_reg_eq(CLK_REF_SELECTED, 0xFu, 1u << 2, CLK_POLL_LIMIT)) {
        g_clk_fail_stage = BOOT_FAIL_CLK_REF;
        return;
    }
    REG32(CLK_REF_DIV)  = CLK_DIV_1_0;

    /* Step 4: clk_peri = XOSC / 1 = 12 MHz (disable first for glitch-free AUXSRC switch). */
    REG32(REG_ALIAS_CLR(CLK_PERI_CTRL)) = CLK_CTRL_ENABLE;
    nop_delay(64u);
    REG32(CLK_PERI_DIV)  = CLK_DIV_1_0;
    REG32(CLK_PERI_CTRL) = CLK_CTRL_ENABLE | (4u << 5);    /* ENABLE, AUXSRC = XOSC (12 MHz) */

    /* Step 5: PLL_SYS = 12 MHz * 125 / (6 * 2) = 125 MHz -> clk_sys. */
    if (pll_init(PLL_SYS_BASE, RESET_PLL_SYS, 125u, 6u, 2u)) {
        REG32(CLK_SYS_DIV)  = CLK_DIV_1_0;
        REG32(CLK_SYS_CTRL) = 0u;                          /* AUXSRC = 0 (pll_sys), SRC = 0 */
        REG32(CLK_SYS_CTRL) = 1u;                          /* SRC = clk_sys_aux */
        if (!wait_reg_eq(CLK_SYS_SELECTED, 0xFu, 1u << 1, CLK_POLL_LIMIT)) {
            g_clk_fail_stage = BOOT_FAIL_CLK_SYS_PLL;
        }
    } else {
        g_clk_fail_stage = BOOT_FAIL_PLL_SYS;
    }

    /* Step 6: PLL_USB = 12 MHz * 100 / (5 * 5) = 48 MHz -> clk_usb. */
    if (pll_init(PLL_USB_BASE, RESET_PLL_USB, 100u, 5u, 5u)) {
        REG32(REG_ALIAS_CLR(CLK_USB_CTRL)) = CLK_CTRL_ENABLE;
        nop_delay(64u);
        REG32(CLK_USB_DIV)  = CLK_USB_DIV_1_0;
        REG32(CLK_USB_CTRL) = CLK_CTRL_ENABLE | (0u << 5); /* ENABLE, AUXSRC = 0 (pll_usb) */
    } else if (g_clk_fail_stage == 0u) {
        g_clk_fail_stage = BOOT_FAIL_PLL_USB;
    }

    /* Step 7: release TIMER0 and start 1 us tick generator from 12 MHz clk_ref. */
    REG32(REG_ALIAS_CLR(RESETS_BASE)) = RESET_TIMER;
    (void)wait_reg_eq(RESETS_BASE + 0x08u, RESET_TIMER, RESET_TIMER, CLK_POLL_LIMIT);
    REG32(TICKS_BASE + TICKS_TIMER0_CTRL)   = 0u;
    REG32(TICKS_BASE + TICKS_TIMER0_CYCLES) = 12u;
    REG32(TICKS_BASE + TICKS_TIMER0_CTRL)   = 1u;
}
