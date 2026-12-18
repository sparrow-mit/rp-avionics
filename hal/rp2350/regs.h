#pragma once
/* RP2350 (Pico 2) register map. Values taken from datasheet/SDK summaries:
 * confirm against hardware/regs/addressmap.h before trusting a new block. */
#include <stdint.h>

#define TARGET_NAME "rp2350"
#define BOARD_LED_PIN 25u   /* Pico 2 onboard LED (mirrors the GP15 status LED) */

#define REG32(addr)       (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG_ALIAS_XOR(a)  ((a) + 0x1000u)
#define REG_ALIAS_SET(a)  ((a) + 0x2000u)
#define REG_ALIAS_CLR(a)  ((a) + 0x3000u)

#define CLOCKS_BASE       0x40010000u
#define RESETS_BASE       0x40020000u
#define IO_BANK0_BASE     0x40028000u
#define PADS_BANK0_BASE   0x40038000u
#define XOSC_BASE         0x40048000u
#define PLL_SYS_BASE      0x40050000u
#define PLL_USB_BASE      0x40058000u
#define UART0_BASE        0x40070000u
#define SPI0_BASE         0x40080000u
#define SPI1_BASE         0x40088000u
#define I2C0_BASE         0x40090000u
#define TIMER_BASE        0x400B0000u   /* TIMER0 */
#define WATCHDOG_BASE     0x400D8000u
#define TICKS_BASE        0x40108000u
#define USBCTRL_DPRAM_BASE 0x50100000u
#define USBCTRL_REGS_BASE  0x50110000u
#define SIO_BASE          0xD0000000u

#define RESET_I2C0        (1u << 4)
#define RESET_IO_BANK0    (1u << 6)
#define RESET_PADS_BANK0  (1u << 9)
#define RESET_PLL_SYS     (1u << 14)
#define RESET_PLL_USB     (1u << 15)
#define RESET_SPI0        (1u << 18)
#define RESET_SPI1        (1u << 19)
#define RESET_TIMER       (1u << 23)    /* TIMER0 */
#define RESET_UART0       (1u << 26)
#define RESET_USBCTRL     (1u << 28)

#define CLK_USB_CTRL_OFFSET 0x60u
#define CLK_USB_DIV_OFFSET  0x64u
#define CLK_USB_DIV_1_0     (1u << 16)

/* Writing a whole pad word without bit 8 (ISO) clears pad isolation. */
#define PAD_SCHMITT_BIT   (1u << 1)
#define PAD_PDE_BIT       (1u << 2)
#define PAD_PUE_BIT       (1u << 3)
#define PAD_DRIVE_4MA     (1u << 4)
#define PAD_IE_BIT        (1u << 6)

#define SIO_GPIO_IN       0x004u
#define SIO_GPIO_OUT_SET  0x018u
#define SIO_GPIO_OUT_CLR  0x020u
#define SIO_GPIO_OUT_XOR  0x028u
#define SIO_GPIO_OE_SET   0x038u
#define SIO_GPIO_OE_CLR   0x040u

#define TICKS_TIMER0_CTRL   0x18u
#define TICKS_TIMER0_CYCLES 0x1Cu
