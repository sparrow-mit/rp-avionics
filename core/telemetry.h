#pragma once
#include <stddef.h>
#include <stdint.h>

#define TELEM_FLAG_BARO_OK   (1u << 0)
#define TELEM_FLAG_IMU_OK    (1u << 1)
#define TELEM_FLAG_P0_LOCKED (1u << 2)
#define TELEM_FLAG_IMU_SAT   (1u << 3)
#define TELEM_FLAG_BARO_ERR  (1u << 4)
#define TELEM_FLAG_IMU_ERR   (1u << 5)
#define TELEM_FLAG_UART_DROP (1u << 6)
#define TELEM_FLAG_OVERRUN   (1u << 7)

typedef struct {
    uint32_t t_us;
    int16_t  ax_mg, ay_mg, az_mg;
    int16_t  peak_az_mg;
    uint32_t press_pa;
    int16_t  temp_c100;
    int32_t  rel_alt_cm;
    uint32_t flags;
} telem_sample_t;

/* Bounded text builders. Each returns the new position, never writes past cap. */
size_t telem_append_str(char *buf, size_t cap, size_t pos, const char *s);
size_t telem_append_u32(char *buf, size_t cap, size_t pos, uint32_t v);
size_t telem_append_i32(char *buf, size_t cap, size_t pos, int32_t v);
size_t telem_append_hex8(char *buf, size_t cap, size_t pos, uint8_t v);

#define TELEM_CSV_HEADER "t_us,ax_mg,ay_mg,az_mg,peak_az_mg,press_pa,temp_c100,alt_cm,flags"

/* One CSV line terminated by "\r\n". Returns length, 0 if it does not fit. */
size_t telem_format_csv(const telem_sample_t *s, char *buf, size_t cap);
