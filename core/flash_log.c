#include "core/flash_log.h"
#include "hal/hal.h"

#define HDR_SIZE        8u
#define TRAILER_CRC_OFF 254u
#define LINE_CAP        192u

typedef enum {
    LOG_MODE_IDLE = 0,
    LOG_MODE_DUMP,
    LOG_MODE_ERASE
} log_mode_t;

static const w25q_dev_t *s_dev;
static int               s_online;
static uint32_t          s_next_page;
static uint32_t          s_dropped_pages;
static log_mode_t        s_mode;

/* Double-buffered 256-byte staging so new records accumulate while previous page writes. */
static uint8_t  s_stage[2][W25Q_PAGE_SIZE];
static uint32_t s_wr_idx;
static uint32_t s_rec_in_page;
static int      s_pending_valid;
static uint32_t s_pending_idx;

/* File-static I/O scratch (keeps stack frames tiny under -fstack-usage). */
static uint8_t  s_io_page[W25Q_PAGE_SIZE];
static char     s_line[LINE_CAP];

/* Dump / erase state */
static uint32_t s_dump_cur;
static uint32_t s_dump_end;
static uint32_t s_dump_recs;
static uint32_t s_dump_bad_crc;
static uint32_t s_erase_sec;
static uint32_t s_erase_total;

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

uint16_t flash_log_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint32_t b = 0u; b < 8u; b++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void pack_record(uint8_t *dst, const telem_sample_t *s)
{
    put_u32(&dst[0],  s->t_us);
    put_u16(&dst[4],  (uint16_t)s->mpu_mg[0]);
    put_u16(&dst[6],  (uint16_t)s->mpu_mg[1]);
    put_u16(&dst[8],  (uint16_t)s->mpu_mg[2]);
    put_u16(&dst[10], (uint16_t)s->gx_dps10);
    put_u16(&dst[12], (uint16_t)s->gy_dps10);
    put_u16(&dst[14], (uint16_t)s->gz_dps10);
    put_u16(&dst[16], (uint16_t)s->lis_mg[0]);
    put_u16(&dst[18], (uint16_t)s->lis_mg[1]);
    put_u16(&dst[20], (uint16_t)s->lis_mg[2]);
    put_u16(&dst[22], (uint16_t)s->adxl_mg[0]);
    put_u16(&dst[24], (uint16_t)s->adxl_mg[1]);
    put_u16(&dst[26], (uint16_t)s->adxl_mg[2]);
    put_u16(&dst[28], (uint16_t)s->mag_mgauss[0]);
    put_u16(&dst[30], (uint16_t)s->mag_mgauss[1]);
    put_u16(&dst[32], (uint16_t)s->mag_mgauss[2]);
    put_u16(&dst[34], (uint16_t)s->peak_az_mg);
    put_u32(&dst[36], s->press_pa);
    put_u32(&dst[40], (uint32_t)s->rel_alt_cm);
    put_u16(&dst[44], (uint16_t)s->temp_c100);
    put_u16(&dst[46], s->flags);
}

static void unpack_record(const uint8_t *src, uint32_t page_idx, telem_sample_t *s)
{
    s->t_us          = get_u32(&src[0]);
    s->mpu_mg[0]     = (int16_t)get_u16(&src[4]);
    s->mpu_mg[1]     = (int16_t)get_u16(&src[6]);
    s->mpu_mg[2]     = (int16_t)get_u16(&src[8]);
    s->gx_dps10      = (int16_t)get_u16(&src[10]);
    s->gy_dps10      = (int16_t)get_u16(&src[12]);
    s->gz_dps10      = (int16_t)get_u16(&src[14]);
    s->lis_mg[0]     = (int16_t)get_u16(&src[16]);
    s->lis_mg[1]     = (int16_t)get_u16(&src[18]);
    s->lis_mg[2]     = (int16_t)get_u16(&src[20]);
    s->adxl_mg[0]    = (int16_t)get_u16(&src[22]);
    s->adxl_mg[1]    = (int16_t)get_u16(&src[24]);
    s->adxl_mg[2]    = (int16_t)get_u16(&src[26]);
    s->mag_mgauss[0] = (int16_t)get_u16(&src[28]);
    s->mag_mgauss[1] = (int16_t)get_u16(&src[30]);
    s->mag_mgauss[2] = (int16_t)get_u16(&src[32]);
    s->peak_az_mg    = (int16_t)get_u16(&src[34]);
    s->press_pa      = get_u32(&src[36]);
    s->rel_alt_cm    = (int32_t)get_u32(&src[40]);
    s->temp_c100     = (int16_t)get_u16(&src[44]);
    s->flags         = get_u16(&src[46]);
    s->flash_pages   = page_idx;

    if ((s->flags & TELEM_FLAG_MPU_OK) != 0u) {
        s->ax_mg = s->mpu_mg[0];
        s->ay_mg = s->mpu_mg[1];
        s->az_mg = s->mpu_mg[2];
    } else if ((s->flags & TELEM_FLAG_LIS_OK) != 0u) {
        s->ax_mg = s->lis_mg[0];
        s->ay_mg = s->lis_mg[1];
        s->az_mg = s->lis_mg[2];
    } else {
        s->ax_mg = s->adxl_mg[0];
        s->ay_mg = s->adxl_mg[1];
        s->az_mg = s->adxl_mg[2];
    }
}

static int is_blank_hdr4(const uint8_t b[4])
{
    return (b[0] == 0xFFu && b[1] == 0xFFu && b[2] == 0xFFu && b[3] == 0xFFu);
}

static uint32_t find_first_blank_page(const w25q_dev_t *dev)
{
    uint32_t lo = 0u;
    uint32_t hi = dev->page_count;
    for (uint32_t step = 0u; step < 24u && lo < hi; step++) {
        uint32_t mid = lo + ((hi - lo) >> 1);
        uint8_t h[4] = { 0u, 0u, 0u, 0u };
        if (w25q_read(dev, mid * W25Q_PAGE_SIZE, h, sizeof h) != HAL_OK) {
            return hi;
        }
        if (is_blank_hdr4(h)) {
            hi = mid;
        } else {
            lo = mid + 1u;
        }
    }
    return lo;
}

void flash_log_init(const w25q_dev_t *dev)
{
    s_dev = dev;
    s_online = (dev != NULL && dev->page_count > 0u) ? 1 : 0;
    s_next_page = 0u;
    s_dropped_pages = 0u;
    s_mode = LOG_MODE_IDLE;
    s_wr_idx = 0u;
    s_rec_in_page = 0u;
    s_pending_valid = 0;
    s_pending_idx = 0u;

    if (s_online != 0) {
        s_next_page = find_first_blank_page(dev);
    }
}

void flash_log_append(const telem_sample_t *s)
{
    if (s_online == 0 || s == NULL || s_mode != LOG_MODE_IDLE) {
        return;
    }
    if (s_next_page >= s_dev->page_count) {
        return;
    }
    uint8_t *pg = s_stage[s_wr_idx];
    if (s_rec_in_page == 0u) {
        for (uint32_t i = 0u; i < W25Q_PAGE_SIZE; i++) {
            pg[i] = 0xFFu;
        }
    }
    pack_record(&pg[HDR_SIZE + s_rec_in_page * FLASH_LOG_REC_SIZE], s);
    s_rec_in_page++;

    if (s_rec_in_page >= FLASH_LOG_RECS_PER_PG) {
        put_u16(&pg[0], FLASH_LOG_MAGIC);
        pg[2] = FLASH_LOG_VERSION;
        pg[3] = (uint8_t)s_rec_in_page;
        put_u32(&pg[4], s_next_page);
        for (uint32_t i = HDR_SIZE + FLASH_LOG_RECS_PER_PG * FLASH_LOG_REC_SIZE; i < TRAILER_CRC_OFF; i++) {
            pg[i] = 0u;
        }
        uint16_t crc = flash_log_crc16(pg, TRAILER_CRC_OFF);
        put_u16(&pg[TRAILER_CRC_OFF], crc);

        if (s_pending_valid != 0) {
            s_dropped_pages++;
        }
        s_pending_idx = s_wr_idx;
        s_pending_valid = 1;
        s_wr_idx ^= 1u;
        s_rec_in_page = 0u;
    }
}

void flash_log_step(void)
{
    if (s_online == 0) {
        return;
    }
    if (s_mode == LOG_MODE_ERASE) {
        int busy = 0;
        if (w25q_is_busy(s_dev, &busy) != HAL_OK || busy != 0) {
            return;
        }
        if (s_erase_sec < s_erase_total) {
            if (w25q_sector_erase_start(s_dev, s_erase_sec * W25Q_SECTOR_SIZE) == HAL_OK) {
                s_erase_sec++;
            }
            return;
        }
        s_next_page = 0u;
        s_rec_in_page = 0u;
        s_pending_valid = 0;
        s_mode = LOG_MODE_IDLE;

        size_t p = 0u;
        p = telem_append_str(s_line, LINE_CAP - 1u, p, "# erase_done sectors=");
        p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_erase_total);
        p = telem_append_str(s_line, LINE_CAP - 1u, p, "\r\n");
        (void)hal_uart_write((const uint8_t *)s_line, p);
        return;
    }

    if (s_mode != LOG_MODE_IDLE || s_pending_valid == 0) {
        return;
    }
    if (s_next_page >= s_dev->page_count) {
        s_pending_valid = 0;
        return;
    }
    int busy = 0;
    if (w25q_is_busy(s_dev, &busy) != HAL_OK || busy != 0) {
        return;
    }
    /* Refresh page_seq & CRC in case s_next_page advanced before flush. */
    uint8_t *pg = s_stage[s_pending_idx];
    put_u32(&pg[4], s_next_page);
    put_u16(&pg[TRAILER_CRC_OFF], flash_log_crc16(pg, TRAILER_CRC_OFF));

    if (w25q_page_program_start(s_dev, s_next_page * W25Q_PAGE_SIZE, pg, W25Q_PAGE_SIZE) == HAL_OK) {
        s_next_page++;
        s_pending_valid = 0;
    }
}

void flash_log_cmd_info(void)
{
    size_t p = 0u;
    if (s_online == 0) {
        p = telem_append_str(s_line, LINE_CAP - 1u, p, "# flash offline\r\n");
        (void)hal_uart_write((const uint8_t *)s_line, p);
        return;
    }
    p = telem_append_str(s_line, LINE_CAP - 1u, p, "# flash mfg=0x");
    p = telem_append_hex8(s_line, LINE_CAP - 1u, p, s_dev->mfg_id);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, " type=0x");
    p = telem_append_hex8(s_line, LINE_CAP - 1u, p, s_dev->mem_type);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, " cap=0x");
    p = telem_append_hex8(s_line, LINE_CAP - 1u, p, s_dev->cap_code);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, " size_kb=");
    p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_dev->capacity_bytes >> 10);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, " used_pages=");
    p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_next_page);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, " total_pages=");
    p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_dev->page_count);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, "\r\n");
    (void)hal_uart_write((const uint8_t *)s_line, p);
}

void flash_log_cmd_dump(void)
{
    if (s_online == 0 || s_mode != LOG_MODE_IDLE) {
        return;
    }
    s_dump_cur = 0u;
    s_dump_end = s_next_page;
    s_dump_recs = 0u;
    s_dump_bad_crc = 0u;
    s_mode = LOG_MODE_DUMP;

    size_t p = 0u;
    p = telem_append_str(s_line, LINE_CAP - 1u, p, "# dump_begin pages=");
    p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_dump_end);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, "\r\n");
    (void)hal_uart_write((const uint8_t *)s_line, p);
}

int flash_log_dump_step(void)
{
    if (s_mode != LOG_MODE_DUMP) {
        return 0;
    }
    if (s_dump_cur >= s_dump_end) {
        size_t p = 0u;
        p = telem_append_str(s_line, LINE_CAP - 1u, p, "# dump_end records=");
        p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_dump_recs);
        p = telem_append_str(s_line, LINE_CAP - 1u, p, " bad_crc=");
        p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_dump_bad_crc);
        p = telem_append_str(s_line, LINE_CAP - 1u, p, "\r\n");
        (void)hal_uart_write((const uint8_t *)s_line, p);
        s_mode = LOG_MODE_IDLE;
        return 1;
    }

    int busy = 0;
    if (w25q_is_busy(s_dev, &busy) != HAL_OK || busy != 0) {
        return 1;
    }
    if (w25q_read(s_dev, s_dump_cur * W25Q_PAGE_SIZE, s_io_page, W25Q_PAGE_SIZE) == HAL_OK) {
        uint16_t magic = get_u16(&s_io_page[0]);
        uint8_t  ver   = s_io_page[2];
        uint8_t  cnt   = s_io_page[3];
        uint16_t crc   = get_u16(&s_io_page[TRAILER_CRC_OFF]);
        if (magic == FLASH_LOG_MAGIC && ver == FLASH_LOG_VERSION &&
            cnt <= FLASH_LOG_RECS_PER_PG &&
            crc == flash_log_crc16(s_io_page, TRAILER_CRC_OFF)) {
            for (uint32_t r = 0u; r < (uint32_t)cnt; r++) {
                telem_sample_t rec;
                unpack_record(&s_io_page[HDR_SIZE + r * FLASH_LOG_REC_SIZE], s_dump_cur, &rec);
                s_line[0] = '#';
                s_line[1] = 'D';
                s_line[2] = ',';
                size_t n = telem_format_csv(&rec, &s_line[3], LINE_CAP - 3u);
                if (n > 0u) {
                    (void)hal_uart_write((const uint8_t *)s_line, n + 3u);
                    s_dump_recs++;
                }
            }
        } else {
            s_dump_bad_crc++;
        }
    }
    s_dump_cur++;
    return 1;
}

void flash_log_cmd_erase(void)
{
    if (s_online == 0 || s_mode != LOG_MODE_IDLE) {
        return;
    }
    /* Erase all sectors covering written pages (minimum 1 sector). */
    uint32_t pages_per_sec = W25Q_SECTOR_SIZE / W25Q_PAGE_SIZE;
    uint32_t secs = (s_next_page + pages_per_sec - 1u) / pages_per_sec;
    if (secs == 0u) {
        secs = 1u;
    }
    uint32_t max_secs = s_dev->capacity_bytes / W25Q_SECTOR_SIZE;
    if (secs > max_secs) {
        secs = max_secs;
    }
    s_erase_sec = 0u;
    s_erase_total = secs;
    s_mode = LOG_MODE_ERASE;

    size_t p = 0u;
    p = telem_append_str(s_line, LINE_CAP - 1u, p, "# erase_begin sectors=");
    p = telem_append_u32(s_line, LINE_CAP - 1u, p, s_erase_total);
    p = telem_append_str(s_line, LINE_CAP - 1u, p, "\r\n");
    (void)hal_uart_write((const uint8_t *)s_line, p);
}

int      flash_log_online(void)        { return s_online; }
int      flash_log_full(void)          { return (s_online != 0 && s_next_page >= s_dev->page_count); }
int      flash_log_busy_cmd(void)      { return (s_mode != LOG_MODE_IDLE); }
uint32_t flash_log_next_page(void)     { return s_next_page; }
uint32_t flash_log_total_pages(void)   { return (s_online != 0) ? s_dev->page_count : 0u; }
uint32_t flash_log_dropped_pages(void) { return s_dropped_pages; }
