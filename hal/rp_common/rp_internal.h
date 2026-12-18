#pragma once
#include "hal/hal.h"

/* Shared RP2040/RP2350 internals. Register definitions come from the per-target
 * "regs.h" selected with -Ihal/<target> in the Makefile. */
void         hal_uart_init(void);
void         hal_i2c_init(void);
hal_status_t rp_reset_release(uint32_t mask);
void         rp_gpio_setup(uint32_t pin, uint32_t funcsel, uint32_t pad);

/* Bare-metal Full-Speed USB CDC-ACM (/dev/ttyACM0) */
void         hal_usb_cdc_init(void);
hal_status_t hal_usb_cdc_write(const uint8_t *data, size_t len);
size_t       hal_usb_cdc_tx_free(void);
void         hal_usb_cdc_set_banner(const uint8_t *data, size_t len);
void         hal_usb_cdc_poll(void);
int          hal_usb_cdc_connected(void);
int          hal_usb_cdc_read_byte(uint8_t *out);

/* Boot diagnostics (targets defining BOARD_LED_PIN, i.e. Pico 2 onboard LED).
 * g_clk_fail_stage is set by clocks_init(); 0 = all clocks OK. */
#define BOOT_FAIL_XOSC        1u
#define BOOT_FAIL_CLK_REF     2u
#define BOOT_FAIL_CLK_SYS_REF 3u
#define BOOT_FAIL_PLL_SYS     4u
#define BOOT_FAIL_CLK_SYS_PLL 5u
#define BOOT_FAIL_PLL_USB     6u
#define BOOT_FAIL_RESETS      7u
#define BOOT_FAIL_USB_RESET   8u
extern volatile uint32_t g_clk_fail_stage;
void rp_blink_code_forever(uint32_t code);   /* terminal: never returns; 0 = fast flicker (CPU fault) */
