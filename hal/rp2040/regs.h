#pragma once
/* RP2040 (Pico W) register map. Verify against the RP2040 datasheet when extending. */
#include <stdint.h>

#define TARGET_NAME "rp2040"

#define REG32(addr)       (*(volatile uint32_t *)(uintptr_t)(addr))
#define REG_ALIAS_XOR(a)  ((a) + 0x1000u)
#define REG_ALIAS_SET(a)  ((a) + 0x2000u)
#define REG_ALIAS_CLR(a)  ((a) + 0x3000u)

#define CLOCKS_BASE       0x40008000u
#define RESETS_BASE       0x4000C000u
#define IO_BANK0_BASE     0x40014000u
#define PADS_BANK0_BASE   0x4001C000u
#define XOSC_BASE         0x40024000u
#define PLL_SYS_BASE      0x40028000u
#define PLL_USB_BASE      0x4002C000u
#define UART0_BASE        0x40034000u
#define SPI0_BASE         0x4003C000u
#define SPI1_BASE         0x40040000u
#define I2C0_BASE         0x40044000u
#define TIMER_BASE        0x40054000u
#define WATCHDOG_BASE     0x40058000u
#define USBCTRL_DPRAM_BASE 0x50100000u
#define USBCTRL_REGS_BASE  0x50110000u
#define SIO_BASE          0xD0000000u

#define RESET_I2C0        (1u << 3)
#define RESET_IO_BANK0    (1u << 5)
#define RESET_PADS_BANK0  (1u << 8)
#define RESET_PLL_SYS     (1u << 12)
#define RESET_PLL_USB     (1u << 13)
#define RESET_SPI0        (1u << 16)
#define RESET_SPI1        (1u << 17)
#define RESET_TIMER       (1u << 21)
#define RESET_UART0       (1u << 22)
#define RESET_USBCTRL     (1u << 24)

#define CLK_USB_CTRL_OFFSET 0x54u
#define CLK_USB_DIV_OFFSET  0x58u
#define CLK_USB_DIV_1_0     (1u << 8)

#define PAD_SCHMITT_BIT   (1u << 1)
#define PAD_PDE_BIT       (1u << 2)
#define PAD_PUE_BIT       (1u << 3)
#define PAD_DRIVE_4MA     (1u << 4)
#define PAD_IE_BIT        (1u << 6)

#define SIO_GPIO_IN       0x004u
#define SIO_GPIO_OUT_SET  0x014u
#define SIO_GPIO_OUT_CLR  0x018u
#define SIO_GPIO_OUT_XOR  0x01Cu
#define SIO_GPIO_OE_SET   0x024u
#define SIO_GPIO_OE_CLR   0x028u
