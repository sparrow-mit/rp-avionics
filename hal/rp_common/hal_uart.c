#include "hal/hal.h"
#include "rp_internal.h"
#include "regs.h"

#define UART_RING_SIZE 512u
#define UART_PUMP_MAX  32u

static uint8_t  s_ring[UART_RING_SIZE];
static uint32_t s_head;   /* free-running producer index */
static uint32_t s_tail;   /* free-running consumer index */

void hal_uart_init(void)
{
    (void)rp_reset_release(RESET_UART0);

    /* 115200 baud at clk_peri = 12 MHz: IBRD = 6, FBRD = 33 */
    REG32(UART0_BASE + 0x30u) = 0u;            /* UARTCR: disable */
    REG32(UART0_BASE + 0x24u) = 6u;            /* UARTIBRD */
    REG32(UART0_BASE + 0x28u) = 33u;           /* UARTFBRD */
    REG32(UART0_BASE + 0x2Cu) = 0x70u;         /* UARTLCR_H: 8N1, FIFO enable */
    REG32(UART0_BASE + 0x30u) = 0x301u;        /* UARTEN | TXE | RXE */

    rp_gpio_setup(0u, 2u, PAD_DRIVE_4MA | PAD_SCHMITT_BIT);                  /* TX */
    rp_gpio_setup(1u, 2u, PAD_IE_BIT | PAD_PUE_BIT | PAD_SCHMITT_BIT);       /* RX */
}

void hal_uart_set_banner(const uint8_t *data, size_t len)
{
    hal_usb_cdc_set_banner(data, len);
}

size_t hal_uart_tx_free(void)
{
    return (size_t)(UART_RING_SIZE - (s_head - s_tail));
}

void hal_uart_pump(void)
{
    for (uint32_t i = 0u; i < UART_PUMP_MAX; i++) {
        if (s_head == s_tail) {
            break;
        }
        if ((REG32(UART0_BASE + 0x18u) & (1u << 5)) != 0u) {   /* TXFF */
            break;
        }
        REG32(UART0_BASE + 0x00u) = (uint32_t)s_ring[s_tail % UART_RING_SIZE];
        s_tail++;
    }
    hal_usb_cdc_poll();
}

hal_status_t hal_uart_write(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u || len > UART_RING_SIZE) {
        return HAL_ERR_PARAM;
    }

    /* Always mirror to USB CDC (/dev/ttyACM0) AND hardware UART0 (GP0/GP1). */
    hal_status_t usb_st = hal_usb_cdc_write(data, len);

    hal_status_t uart_st = HAL_ERR_NOT_READY;
    if (len <= hal_uart_tx_free()) {
        for (size_t i = 0u; i < len; i++) {
            s_ring[s_head % UART_RING_SIZE] = data[i];
            s_head++;
        }
        uart_st = HAL_OK;
    }

    hal_uart_pump();
    if (hal_usb_cdc_connected()) {
        return usb_st;
    }
    return uart_st;
}

int hal_uart_read_byte(uint8_t *out)
{
    if (out == NULL) {
        return 0;
    }
    if (hal_usb_cdc_read_byte(out) != 0) {
        return 1;
    }
    if ((REG32(UART0_BASE + 0x18u) & (1u << 4)) == 0u) {   /* RXFE clear */
        *out = (uint8_t)(REG32(UART0_BASE + 0x00u) & 0xFFu);
        return 1;
    }
    return 0;
}
