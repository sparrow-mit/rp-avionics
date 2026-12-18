#pragma once
/* Non-blocking 256-byte CRC-16/CCITT-FALSE NOR flash flight logger.
 * Page format: 8 B header + 5 x 48 B records (240 B) + 8 B trailer = 256 B. */
#include <stdint.h>
#include "core/telemetry.h"
#include "drivers/w25qxx.h"

#define FLASH_LOG_MAGIC      0x524Bu  /* "RK" little-endian */
#define FLASH_LOG_VERSION    1u
#define FLASH_LOG_REC_SIZE   48u
#define FLASH_LOG_RECS_PER_PG 5u

void     flash_log_init(const w25q_dev_t *dev);
void     flash_log_append(const telem_sample_t *s);
void     flash_log_step(void);                 /* called at 50 Hz (tick 6): async PP / erase */
int      flash_log_dump_step(void);            /* called at 50 Hz (tick 4): returns 1 while dumping */

void     flash_log_cmd_info(void);
void     flash_log_cmd_dump(void);
void     flash_log_cmd_erase(void);

int      flash_log_online(void);
int      flash_log_full(void);
int      flash_log_busy_cmd(void);             /* 1 while dump or erase is active */
uint32_t flash_log_next_page(void);
uint32_t flash_log_total_pages(void);
uint32_t flash_log_dropped_pages(void);
uint16_t flash_log_crc16(const uint8_t *data, size_t len);
