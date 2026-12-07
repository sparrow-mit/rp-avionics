#include <stdint.h>
#include "regs.h"

#define XOSC_POLL_LIMIT  1000000u
#define PLL_POLL_LIMIT   1000000u
#define CLK_POLL_LIMIT   100000u

#define CLK_REF_CTRL      (CLOCKS_BASE + 0x30u)
#define CLK_REF_SELECTED  (CLOCKS_BASE + 0x38u)
#define CLK_SYS_CTRL      (CLOCKS_BASE + 0x3Cu)
#define CLK_SYS_SELECTED  (CLOCKS_BASE + 0x44u)
#define CLK_PERI_CTRL     (CLOCKS_BASE + 0x48u)
#define CLK_USB_CTRL      (CLOCKS_BASE + CLK_USB_CTRL_OFFSET)
#define CLK_USB_DIV       (CLOCKS_BASE + CLK_USB_DIV_OFFSET)

static int wait_reg_eq(uint32_t addr, uint32_t mask, uint32_t want, uint32_t limit)
{
    for (uint32_t i = 0u; i < limit; i++) {
        if ((REG32(addr) & mask) == want) {
            return 1;
        }
    }
    return 0;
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

/* 12 MHz XOSC -> clk_ref (12 MHz), PLL_SYS -> clk_sys (125 MHz),
 * PLL_USB -> clk_usb (48 MHz), XOSC -> clk_peri (12 MHz), TIMER0 1 us tick. */
void clocks_init(void)
{
    REG32(XOSC_BASE + 0x00u) = 0xAA0u;
    REG32(XOSC_BASE + 0x0Cu) = 47u;
    REG32(XOSC_BASE + 0x00u) = 0xAA0u | (0xFABu << 12);
    if (!wait_reg_eq(XOSC_BASE + 0x04u, 1u << 31, 1u << 31, XOSC_POLL_LIMIT)) {
        return;
    }

    REG32(CLK_REF_CTRL) = 2u;                              /* SRC = XOSC */
    if (!wait_reg_eq(CLK_REF_SELECTED, 0xFu, 1u << 2, CLK_POLL_LIMIT)) {
        return;
    }
    REG32(CLK_SYS_CTRL) = 0u;                              /* glitchless SRC = clk_ref */
    if (!wait_reg_eq(CLK_SYS_SELECTED, 0xFu, 1u << 0, CLK_POLL_LIMIT)) {
        return;
    }

    /* PLL_SYS: 12 MHz * 125 = 1500 MHz VCO; / (6 * 2) = 125 MHz */
    if (pll_init(PLL_SYS_BASE, RESET_PLL_SYS, 125u, 6u, 2u)) {
        REG32(CLK_SYS_CTRL) = 0u;                          /* AUXSRC = 0 (pll_sys), SRC = 0 */
        REG32(CLK_SYS_CTRL) = 1u;                          /* SRC = clk_sys_aux */
        (void)wait_reg_eq(CLK_SYS_SELECTED, 0xFu, 1u << 1, CLK_POLL_LIMIT);
    }

    /* PLL_USB: 12 MHz * 100 = 1200 MHz VCO; / (5 * 5) = 48 MHz */
    if (pll_init(PLL_USB_BASE, RESET_PLL_USB, 100u, 5u, 5u)) {
        REG32(CLK_USB_CTRL) = 0u;
        REG32(CLK_USB_DIV)  = CLK_USB_DIV_1_0;
        REG32(CLK_USB_CTRL) = (1u << 11) | (0u << 5);      /* ENABLE, AUXSRC = 0 (pll_usb) */
    }

    REG32(CLK_PERI_CTRL) = (1u << 11) | (4u << 5);         /* ENABLE, AUXSRC = XOSC (12 MHz) */

    REG32(REG_ALIAS_CLR(RESETS_BASE)) = RESET_TIMER;
    (void)wait_reg_eq(RESETS_BASE + 0x08u, RESET_TIMER, RESET_TIMER, CLK_POLL_LIMIT);
    REG32(TICKS_BASE + TICKS_TIMER0_CTRL)   = 0u;          /* stop before changing divider */
    REG32(TICKS_BASE + TICKS_TIMER0_CYCLES) = 12u;         /* 12 clk_ref cycles = 1 us */
    REG32(TICKS_BASE + TICKS_TIMER0_CTRL)   = 1u;
}
