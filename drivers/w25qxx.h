#pragma once
#include <stddef.h>
#include <stdint.h>
#include "hal/hal.h"

#define W25Q_PAGE_SIZE   256u
#define W25Q_SECTOR_SIZE 4096u

typedef struct {
    uint8_t  mfg_id;          /* 0xEF Winbond, 0xC8 GigaDevice, etc. */
    uint8_t  mem_type;
    uint8_t  cap_code;        /* log2(capacity_bytes): 0x15=2MB, 0x17=8MB, 0x18=16MB */
    uint32_t capacity_bytes;
    uint32_t page_count;      /* capacity_bytes / 256 */
} w25q_dev_t;

hal_status_t w25q_init(w25q_dev_t *dev);
hal_status_t w25q_is_busy(const w25q_dev_t *dev, int *busy_out);
hal_status_t w25q_read(const w25q_dev_t *dev, uint32_t addr, uint8_t *buf, size_t len);
hal_status_t w25q_page_program_start(const w25q_dev_t *dev, uint32_t addr, const uint8_t *data, size_t len);
hal_status_t w25q_sector_erase_start(const w25q_dev_t *dev, uint32_t sector_addr);
