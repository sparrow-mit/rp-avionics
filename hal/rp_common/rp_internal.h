#pragma once
#include "hal/hal.h"

/* Shared RP2040/RP2350 internals. Register definitions come from the per-target
 * "regs.h" selected with -Ihal/<target> in the Makefile. */
void         hal_uart_init(void);
hal_status_t rp_reset_release(uint32_t mask);
void         rp_gpio_setup(uint32_t pin, uint32_t funcsel, uint32_t pad);

/* Bare-metal Full-Speed USB CDC-ACM (/dev/ttyACM0) */
void         hal_usb_cdc_init(void);
hal_status_t hal_usb_cdc_write(const uint8_t *data, size_t len);
size_t       hal_usb_cdc_tx_free(void);
void         hal_usb_cdc_set_banner(const uint8_t *data, size_t len);
void         hal_usb_cdc_poll(void);
int          hal_usb_cdc_connected(void);
