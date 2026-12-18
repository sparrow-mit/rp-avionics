/* Bare-metal Full-Speed USB CDC-ACM device (/dev/ttyACM0) for RP2040 & RP2350.
 * Polled from hal_uart_pump() — no interrupts, no heap, no unbounded loops. */
#include "hal/hal.h"
#include "rp_internal.h"
#include "regs.h"

/* USBCTRL_REGS offsets */
#define USB_ADDR_ENDP        (USBCTRL_REGS_BASE + 0x00u)
#define USB_MAIN_CTRL        (USBCTRL_REGS_BASE + 0x40u)
#define USB_SIE_CTRL         (USBCTRL_REGS_BASE + 0x4Cu)
#define USB_SIE_STATUS       (USBCTRL_REGS_BASE + 0x50u)
#define USB_BUFF_STATUS      (USBCTRL_REGS_BASE + 0x58u)
#define USB_EP_STALL_ARM     (USBCTRL_REGS_BASE + 0x68u)
#define USB_MUXING           (USBCTRL_REGS_BASE + 0x74u)
#define USB_PWR              (USBCTRL_REGS_BASE + 0x78u)

/* USBCTRL_DPRAM offsets */
#define DPRAM_SETUP          (USBCTRL_DPRAM_BASE + 0x000u)
#define DPRAM_EP1_IN_CTRL    (USBCTRL_DPRAM_BASE + 0x008u)
#define DPRAM_EP2_IN_CTRL    (USBCTRL_DPRAM_BASE + 0x010u)
#define DPRAM_EP2_OUT_CTRL   (USBCTRL_DPRAM_BASE + 0x014u)
#define DPRAM_EP0_IN_BUF     (USBCTRL_DPRAM_BASE + 0x080u)
#define DPRAM_EP0_OUT_BUF    (USBCTRL_DPRAM_BASE + 0x084u)
#define DPRAM_EP1_IN_BUF     (USBCTRL_DPRAM_BASE + 0x088u)
#define DPRAM_EP2_IN_BUF     (USBCTRL_DPRAM_BASE + 0x090u)
#define DPRAM_EP2_OUT_BUF    (USBCTRL_DPRAM_BASE + 0x094u)

#define DPRAM_EP0_DATA_OFF   0x0100u
#define DPRAM_EP1_IN_OFF     0x0180u
#define DPRAM_EP2_IN_OFF     0x01C0u
#define DPRAM_EP2_OUT_OFF    0x0200u

/* Bitfields */
#define SIE_CTRL_EP0_INT_1BUF  0x20000000u
#define SIE_CTRL_PULLUP_EN     0x00010000u
#define SIE_STATUS_SETUP_REC   0x00020000u
#define SIE_STATUS_BUS_RESET   0x00080000u

#define EP_CTRL_ENABLE         0x80000000u
#define EP_CTRL_INT_PER_BUF    0x20000000u
#define EP_TYPE_BULK           (2u << 26)
#define EP_TYPE_INTERRUPT      (3u << 26)

#define BUF_CTRL_FULL          0x00008000u
#define BUF_CTRL_DATA1_PID     0x00002000u
#define BUF_CTRL_STALL         0x00000800u
#define BUF_CTRL_AVAIL         0x00000400u

#define USB_RING_SIZE          2048u
#define USB_RING_MASK          (USB_RING_SIZE - 1u)
#define USB_RX_RING_SIZE       64u
#define USB_RX_RING_MASK       (USB_RX_RING_SIZE - 1u)
#define USB_BANNER_MAX         512u
#define USB_BULK_CHUNK_MAX     63u    /* < 64 B so Linux cdc_acm flushes immediately */

typedef enum {
    EP0_IDLE = 0,
    EP0_TX_DATA,
    EP0_STATUS_IN,
    EP0_STATUS_OUT,
    EP0_RX_LINE_CODING
} ep0_state_t;

/* Device Descriptor (18 bytes): Raspberry Pi VID 0x2E8A, Pico CDC PID 0x000A */
static const uint8_t s_dev_desc[18] = {
    18u, 0x01u, 0x00u, 0x02u,       /* bLength, Device, bcdUSB 2.00 */
    0x02u, 0x00u, 0x00u, 64u,       /* CDC class, sub 0, proto 0, EP0 max 64 */
    0x8Au, 0x2Eu, 0x0Au, 0x00u,     /* idVendor 0x2E8A, idProduct 0x000A */
    0x00u, 0x01u,                   /* bcdDevice 1.00 */
    1u, 2u, 3u, 1u                  /* iMfg, iProd, iSerial, bNumConfigs */
};

/* Configuration Descriptor (67 bytes): CDC ACM (Protocol 0 = no AT ModemManager probe) */
static const uint8_t s_cfg_desc[] = {
    /* Configuration (9) */
    9u, 0x02u, 67u, 0u, 2u, 1u, 0u, 0x80u, 100u,
    /* Interface 0: CDC Control (9) */
    9u, 0x04u, 0u, 0u, 1u, 0x02u, 0x02u, 0x00u, 0u,
    /* CDC Header (5) */
    5u, 0x24u, 0x00u, 0x10u, 0x01u,
    /* CDC Call Management (5) */
    5u, 0x24u, 0x01u, 0x00u, 1u,
    /* CDC ACM (4): supports SET/GET_LINE_CODING + SET_CONTROL_LINE_STATE */
    4u, 0x24u, 0x02u, 0x02u,
    /* CDC Union (5): master 0, slave 1 */
    5u, 0x24u, 0x06u, 0u, 1u,
    /* Endpoint 1 IN: Notification, Interrupt, 8 B, 16 ms (7) */
    7u, 0x05u, 0x81u, 0x03u, 8u, 0u, 16u,
    /* Interface 1: CDC Data (9) */
    9u, 0x04u, 1u, 0u, 2u, 0x0Au, 0x00u, 0x00u, 0u,
    /* Endpoint 2 OUT: Bulk, 64 B (7) */
    7u, 0x05u, 0x02u, 0x02u, 64u, 0u, 0u,
    /* Endpoint 2 IN: Bulk, 64 B (7) */
    7u, 0x05u, 0x82u, 0x02u, 64u, 0u, 0u
};

typedef char chk_cfg_desc_len[(sizeof(s_cfg_desc) == 67u) ? 1 : -1];

static const uint8_t s_str0_desc[4] = { 4u, 0x03u, 0x09u, 0x04u }; /* en-US */

static int         s_usb_ready;
static int         s_configured;
static int         s_dtr;
static uint8_t     s_pending_addr;
static int         s_set_addr_pending;
static ep0_state_t s_ep0_state;
static const uint8_t *s_ep0_tx_ptr;
static uint16_t    s_ep0_tx_rem;
static uint32_t    s_ep0_tx_pid;
static uint8_t     s_ep0_scratch[64];

static uint8_t     s_line_coding[7] = { 0x00u, 0xC2u, 0x01u, 0x00u, 0u, 0u, 8u }; /* 115200 8N1 */

static uint32_t    s_ep2_in_pid;
static uint32_t    s_ep2_out_pid;
static int         s_ep2_tx_busy;

static uint8_t     s_ring[USB_RING_SIZE];
static uint32_t    s_head;
static uint32_t    s_tail;

static uint8_t     s_rx_ring[USB_RX_RING_SIZE];
static uint32_t    s_rx_head;
static uint32_t    s_rx_tail;

static uint8_t     s_banner[USB_BANNER_MAX];
static size_t      s_banner_len;

static void usb_buf_arm(uint32_t buf_ctrl_addr, uint32_t val)
{
    REG32(buf_ctrl_addr) = val & ~BUF_CTRL_AVAIL;
    for (uint32_t i = 0u; i < 12u; i++) {
        __asm__ __volatile__("nop");
    }
    REG32(buf_ctrl_addr) = val | BUF_CTRL_AVAIL;
}

static void dpram_write(uint32_t off, const uint8_t *src, size_t len)
{
    volatile uint8_t *dst = (volatile uint8_t *)(uintptr_t)(USBCTRL_DPRAM_BASE + off);
    for (size_t i = 0u; i < len && i < 64u; i++) {
        dst[i] = src[i];
    }
}

static void dpram_read(uint32_t off, uint8_t *dst, size_t len)
{
    const volatile uint8_t *src = (const volatile uint8_t *)(uintptr_t)(USBCTRL_DPRAM_BASE + off);
    for (size_t i = 0u; i < len && i < 64u; i++) {
        dst[i] = src[i];
    }
}

static void ep0_stall(void)
{
    REG32(USB_EP_STALL_ARM)  = 0x03u;    /* auto-clear EP0 IN/OUT stall on next SETUP */
    REG32(DPRAM_EP0_IN_BUF)  = BUF_CTRL_STALL;
    REG32(DPRAM_EP0_OUT_BUF) = BUF_CTRL_STALL;
    s_ep0_state = EP0_IDLE;
}

static void ep0_send_zlp(void)
{
    s_ep0_state = EP0_STATUS_IN;
    usb_buf_arm(DPRAM_EP0_IN_BUF, BUF_CTRL_FULL | BUF_CTRL_DATA1_PID);
}

static void ep0_send_next_chunk(void)
{
    uint16_t chunk = (s_ep0_tx_rem > 64u) ? 64u : s_ep0_tx_rem;
    if (chunk > 0u) {
        dpram_write(DPRAM_EP0_DATA_OFF, s_ep0_tx_ptr, chunk);
        s_ep0_tx_ptr += chunk;
        s_ep0_tx_rem = (uint16_t)(s_ep0_tx_rem - chunk);
    }
    uint32_t pid = s_ep0_tx_pid;
    s_ep0_tx_pid ^= BUF_CTRL_DATA1_PID;
    usb_buf_arm(DPRAM_EP0_IN_BUF, BUF_CTRL_FULL | pid | (uint32_t)chunk);
}

static void ep0_start_tx(const uint8_t *data, uint16_t len, uint16_t wLength)
{
    if (len > wLength) {
        len = wLength;
    }
    s_ep0_tx_ptr = data;
    s_ep0_tx_rem = len;
    s_ep0_tx_pid = BUF_CTRL_DATA1_PID;
    s_ep0_state  = EP0_TX_DATA;
    ep0_send_next_chunk();
}

static uint16_t build_string_desc(const char *ascii)
{
    size_t n = 0u;
    for (size_t i = 0u; i < 30u; i++) {
        if (ascii[i] == '\0') {
            break;
        }
        s_ep0_scratch[2u + 2u * i] = (uint8_t)ascii[i];
        s_ep0_scratch[3u + 2u * i] = 0u;
        n++;
    }
    uint16_t total = (uint16_t)(2u + 2u * n);
    s_ep0_scratch[0] = (uint8_t)total;
    s_ep0_scratch[1] = 0x03u;
    return total;
}

static void ep2_arm_out(void)
{
    usb_buf_arm(DPRAM_EP2_OUT_BUF, s_ep2_out_pid | 64u);
}

static void usb_reset_state(void)
{
    REG32(USB_ADDR_ENDP)     = 0u;
    REG32(DPRAM_EP0_IN_BUF)  = 0u;
    REG32(DPRAM_EP0_OUT_BUF) = 0u;
    REG32(DPRAM_EP1_IN_BUF)  = 0u;
    REG32(DPRAM_EP2_IN_BUF)  = 0u;
    REG32(DPRAM_EP2_OUT_BUF) = 0u;
    s_configured       = 0;
    s_dtr              = 0;
    s_pending_addr     = 0u;
    s_set_addr_pending = 0;
    s_ep0_state        = EP0_IDLE;
    s_ep2_in_pid       = 0u;
    s_ep2_out_pid      = 0u;
    s_ep2_tx_busy      = 0;
    s_rx_head          = 0u;
    s_rx_tail          = 0u;
}

static void usb_enqueue_banner(void)
{
    s_head = 0u;
    s_tail = 0u;
    for (size_t i = 0u; i < s_banner_len && i < USB_BANNER_MAX; i++) {
        s_ring[s_head & USB_RING_MASK] = s_banner[i];
        s_head++;
    }
}

static void handle_get_descriptor(uint16_t wValue, uint16_t wLength)
{
    uint8_t dtype = (uint8_t)(wValue >> 8);
    uint8_t didx  = (uint8_t)(wValue & 0xFFu);

    if (dtype == 0x01u) {
        ep0_start_tx(s_dev_desc, (uint16_t)sizeof(s_dev_desc), wLength);
    } else if (dtype == 0x02u) {
        ep0_start_tx(s_cfg_desc, (uint16_t)sizeof(s_cfg_desc), wLength);
    } else if (dtype == 0x03u) {
        if (didx == 0u) {
            ep0_start_tx(s_str0_desc, (uint16_t)sizeof(s_str0_desc), wLength);
        } else if (didx == 1u) {
            ep0_start_tx(s_ep0_scratch, build_string_desc("RocketAvionics"), wLength);
        } else if (didx == 2u) {
            ep0_start_tx(s_ep0_scratch, build_string_desc("Pico Dual-SPI Telemetry"), wLength);
        } else if (didx == 3u) {
            ep0_start_tx(s_ep0_scratch, build_string_desc(TARGET_NAME "-0001"), wLength);
        } else {
            ep0_stall();
        }
    } else {
        ep0_stall();
    }
}

static void handle_setup_packet(void)
{
    uint8_t pkt[8];
    dpram_read(0u, pkt, 8u);

    uint8_t  bmReq   = pkt[0];
    uint8_t  bReq    = pkt[1];
    uint16_t wValue  = (uint16_t)((uint16_t)pkt[2] | ((uint16_t)pkt[3] << 8));
    uint16_t wIndex  = (uint16_t)((uint16_t)pkt[4] | ((uint16_t)pkt[5] << 8));
    uint16_t wLength = (uint16_t)((uint16_t)pkt[6] | ((uint16_t)pkt[7] << 8));

    REG32(DPRAM_EP0_IN_BUF)  = 0u;
    REG32(DPRAM_EP0_OUT_BUF) = 0u;
    s_ep0_state = EP0_IDLE;

    if ((bmReq & 0x60u) == 0x00u) {               /* Standard request */
        if (bReq == 0x06u) {                      /* GET_DESCRIPTOR */
            handle_get_descriptor(wValue, wLength);
        } else if (bReq == 0x05u) {               /* SET_ADDRESS (deferred until Status ZLP) */
            s_pending_addr     = (uint8_t)(wValue & 0x7Fu);
            s_set_addr_pending = 1;
            ep0_send_zlp();
        } else if (bReq == 0x09u) {               /* SET_CONFIGURATION */
            s_configured  = ((wValue & 0xFFu) == 1u) ? 1 : 0;
            s_ep2_in_pid  = 0u;
            s_ep2_out_pid = 0u;
            s_ep2_tx_busy = 0;
            if (s_configured) {
                ep2_arm_out();
            }
            ep0_send_zlp();
        } else if (bReq == 0x08u) {               /* GET_CONFIGURATION */
            s_ep0_scratch[0] = (uint8_t)(s_configured ? 1u : 0u);
            ep0_start_tx(s_ep0_scratch, 1u, wLength);
        } else if (bReq == 0x00u) {               /* GET_STATUS */
            s_ep0_scratch[0] = 0u;
            s_ep0_scratch[1] = 0u;
            ep0_start_tx(s_ep0_scratch, 2u, wLength);
        } else if (bReq == 0x01u || bReq == 0x03u || bReq == 0x0Bu) {
            if (bReq == 0x01u && wValue == 0u) {  /* CLEAR_FEATURE ENDPOINT_HALT */
                if (wIndex == 0x82u) { s_ep2_in_pid = 0u; s_ep2_tx_busy = 0; }
                if (wIndex == 0x02u) { s_ep2_out_pid = 0u; ep2_arm_out(); }
            }
            ep0_send_zlp();
        } else {
            ep0_stall();
        }
    } else if ((bmReq & 0x60u) == 0x20u) {        /* CDC Class request */
        if (bReq == 0x20u && wLength == 7u) {     /* SET_LINE_CODING */
            s_ep0_state = EP0_RX_LINE_CODING;
            usb_buf_arm(DPRAM_EP0_OUT_BUF, BUF_CTRL_DATA1_PID | 64u);
        } else if (bReq == 0x21u) {               /* GET_LINE_CODING */
            ep0_start_tx(s_line_coding, 7u, wLength);
        } else if (bReq == 0x22u) {               /* SET_CONTROL_LINE_STATE */
            int new_dtr = ((wValue & 0x01u) != 0u) ? 1 : 0;
            if (new_dtr != 0 && s_dtr == 0) {
                usb_enqueue_banner();
            }
            s_dtr = new_dtr;
            ep0_send_zlp();
        } else {
            ep0_send_zlp();
        }
    } else {
        ep0_stall();
    }
}

static void usb_try_kick_tx(void)
{
    if (!s_configured || s_ep2_tx_busy != 0) {
        return;
    }
    uint32_t avail = s_head - s_tail;
    if (avail == 0u) {
        return;
    }
    uint32_t n = (avail > USB_BULK_CHUNK_MAX) ? USB_BULK_CHUNK_MAX : avail;
    volatile uint8_t *dst = (volatile uint8_t *)(uintptr_t)(USBCTRL_DPRAM_BASE + DPRAM_EP2_IN_OFF);
    for (uint32_t i = 0u; i < n; i++) {
        dst[i] = s_ring[s_tail & USB_RING_MASK];
        s_tail++;
    }
    uint32_t pid = s_ep2_in_pid;
    s_ep2_in_pid ^= BUF_CTRL_DATA1_PID;
    s_ep2_tx_busy = 1;
    usb_buf_arm(DPRAM_EP2_IN_BUF, BUF_CTRL_FULL | pid | n);
}

void hal_usb_cdc_init(void)
{
    REG32(REG_ALIAS_SET(RESETS_BASE)) = RESET_USBCTRL;
    if (rp_reset_release(RESET_USBCTRL) != HAL_OK) {
#ifdef BOARD_LED_PIN
        rp_blink_code_forever(BOOT_FAIL_USB_RESET);
#endif
        return;
    }
    for (uint32_t off = 0u; off < 4096u; off += 4u) {
        REG32(USBCTRL_DPRAM_BASE + off) = 0u;
    }
    usb_reset_state();

    /* RP2350 USB PHY starts isolated (MAIN_CTRL.PHY_ISO = bit 2 = 1); clear isolation
     * BEFORE routing MUXING/PWR to the internal PHY (no-op on RP2040 where bit 2 is 0). */
    REG32(REG_ALIAS_CLR(USB_MAIN_CTRL)) = (1u << 2);
    for (uint32_t i = 0u; i < 4096u; i++) {
        __asm__ __volatile__("nop");
    }
    REG32(USB_MUXING)    = 0x01u | 0x08u;         /* TO_PHY | SOFTCON */
    REG32(USB_PWR)       = 0x04u | 0x08u;         /* VBUS_DETECT | OVERRIDE_EN */
    REG32(USB_MAIN_CTRL) = 0x01u;                 /* CONTROLLER_EN (device mode, PHY_ISO=0) */
    REG32(USB_SIE_CTRL)  = SIE_CTRL_EP0_INT_1BUF;

    REG32(DPRAM_EP1_IN_CTRL)  = EP_CTRL_ENABLE | EP_CTRL_INT_PER_BUF | EP_TYPE_INTERRUPT | DPRAM_EP1_IN_OFF;
    REG32(DPRAM_EP2_IN_CTRL)  = EP_CTRL_ENABLE | EP_CTRL_INT_PER_BUF | EP_TYPE_BULK      | DPRAM_EP2_IN_OFF;
    REG32(DPRAM_EP2_OUT_CTRL) = EP_CTRL_ENABLE | EP_CTRL_INT_PER_BUF | EP_TYPE_BULK      | DPRAM_EP2_OUT_OFF;

    /* Hold D+ pull-up low ~2 ms so PHY bias settles and host sees a clean reconnect. */
    for (uint32_t i = 0u; i < 125000u; i++) {
        __asm__ __volatile__("nop");
    }
    REG32(REG_ALIAS_SET(USB_SIE_CTRL)) = SIE_CTRL_PULLUP_EN;
    s_usb_ready = 1;
}

void hal_usb_cdc_set_banner(const uint8_t *data, size_t len)
{
    if (data == NULL) {
        return;
    }
    if (len > USB_BANNER_MAX) {
        len = USB_BANNER_MAX;
    }
    for (size_t i = 0u; i < len; i++) {
        s_banner[i] = data[i];
    }
    s_banner_len = len;
}

size_t hal_usb_cdc_tx_free(void)
{
    return (size_t)(USB_RING_SIZE - (s_head - s_tail));
}

int hal_usb_cdc_connected(void)
{
    return s_configured;
}

int hal_usb_cdc_read_byte(uint8_t *out)
{
    if (out == NULL || s_rx_head == s_rx_tail) {
        return 0;
    }
    *out = s_rx_ring[s_rx_tail & USB_RX_RING_MASK];
    s_rx_tail++;
    return 1;
}

hal_status_t hal_usb_cdc_write(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0u || len > USB_RING_SIZE) {
        return HAL_ERR_PARAM;
    }
    if (!s_configured) {
        return HAL_ERR_NOT_READY;
    }
    if (len > hal_usb_cdc_tx_free()) {
        return HAL_ERR_NOT_READY;
    }
    for (size_t i = 0u; i < len; i++) {
        s_ring[s_head & USB_RING_MASK] = data[i];
        s_head++;
    }
    usb_try_kick_tx();
    return HAL_OK;
}

void hal_usb_cdc_poll(void)
{
    if (!s_usb_ready) {
        return;
    }

    uint32_t sie = REG32(USB_SIE_STATUS);
    if ((sie & SIE_STATUS_BUS_RESET) != 0u) {
        REG32(REG_ALIAS_CLR(USB_SIE_STATUS)) = SIE_STATUS_BUS_RESET;
        usb_reset_state();
        return;
    }

    uint32_t buf = REG32(USB_BUFF_STATUS);
    if ((buf & (1u << 0)) != 0u) {                /* EP0 IN complete */
        REG32(REG_ALIAS_CLR(USB_BUFF_STATUS)) = (1u << 0);
        if (s_set_addr_pending != 0) {
            REG32(USB_ADDR_ENDP) = (uint32_t)s_pending_addr;
            s_set_addr_pending = 0;
        }
        if (s_ep0_state == EP0_TX_DATA) {
            if (s_ep0_tx_rem > 0u) {
                ep0_send_next_chunk();
            } else {
                s_ep0_state = EP0_STATUS_OUT;
                usb_buf_arm(DPRAM_EP0_OUT_BUF, BUF_CTRL_DATA1_PID | 64u);
            }
        } else {
            s_ep0_state = EP0_IDLE;
        }
    }
    if ((buf & (1u << 1)) != 0u) {                /* EP0 OUT complete */
        REG32(REG_ALIAS_CLR(USB_BUFF_STATUS)) = (1u << 1);
        if (s_ep0_state == EP0_RX_LINE_CODING) {
            dpram_read(DPRAM_EP0_DATA_OFF, s_line_coding, 7u);
            ep0_send_zlp();
        } else {
            s_ep0_state = EP0_IDLE;
        }
    }
    if ((buf & (1u << 4)) != 0u) {                /* EP2 IN complete */
        REG32(REG_ALIAS_CLR(USB_BUFF_STATUS)) = (1u << 4);
        s_ep2_tx_busy = 0;
    }
    if ((buf & (1u << 5)) != 0u) {                /* EP2 OUT complete (host command RX) */
        REG32(REG_ALIAS_CLR(USB_BUFF_STATUS)) = (1u << 5);
        uint32_t rx_len = REG32(DPRAM_EP2_OUT_BUF) & 0x3FFu;
        if (rx_len > 64u) {
            rx_len = 64u;
        }
        const volatile uint8_t *src = (const volatile uint8_t *)(uintptr_t)(USBCTRL_DPRAM_BASE + DPRAM_EP2_OUT_OFF);
        for (uint32_t i = 0u; i < rx_len; i++) {
            if ((s_rx_head - s_rx_tail) < USB_RX_RING_SIZE) {
                s_rx_ring[s_rx_head & USB_RX_RING_MASK] = src[i];
                s_rx_head++;
            }
        }
        s_ep2_out_pid ^= BUF_CTRL_DATA1_PID;
        ep2_arm_out();
    }

    if ((sie & SIE_STATUS_SETUP_REC) != 0u) {
        REG32(REG_ALIAS_CLR(USB_SIE_STATUS)) = SIE_STATUS_SETUP_REC;
        handle_setup_packet();
    }

    usb_try_kick_tx();
}
