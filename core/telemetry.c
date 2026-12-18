#include "core/telemetry.h"

size_t telem_append_str(char *buf, size_t cap, size_t pos, const char *s)
{
    for (size_t i = 0u; i < 256u; i++) {
        if (s[i] == '\0' || pos >= cap) {
            break;
        }
        buf[pos] = s[i];
        pos++;
    }
    return pos;
}

size_t telem_append_u32(char *buf, size_t cap, size_t pos, uint32_t v)
{
    char tmp[10];
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < 10u; i++) {
        tmp[i] = (char)('0' + (v % 10u));
        n++;
        v /= 10u;
        if (v == 0u) {
            break;
        }
    }
    for (uint32_t i = 0u; i < n; i++) {
        if (pos >= cap) {
            break;
        }
        buf[pos] = tmp[n - 1u - i];
        pos++;
    }
    return pos;
}

size_t telem_append_i32(char *buf, size_t cap, size_t pos, int32_t v)
{
    uint32_t mag;
    if (v < 0) {
        pos = telem_append_str(buf, cap, pos, "-");
        mag = (uint32_t)(-(v + 1)) + 1u;     /* safe for INT32_MIN */
    } else {
        mag = (uint32_t)v;
    }
    return telem_append_u32(buf, cap, pos, mag);
}

size_t telem_append_hex8(char *buf, size_t cap, size_t pos, uint8_t v)
{
    static const char digits[] = "0123456789ABCDEF";
    char tmp[3];
    tmp[0] = digits[(v >> 4) & 0xFu];
    tmp[1] = digits[v & 0xFu];
    tmp[2] = '\0';
    return telem_append_str(buf, cap, pos, tmp);
}

size_t telem_format_csv(const telem_sample_t *s, char *buf, size_t cap)
{
    size_t p = 0u;
    p = telem_append_u32(buf, cap, p, s->t_us);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->ax_mg);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->ay_mg);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->az_mg);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->peak_az_mg);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->gx_dps10);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->gy_dps10);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->gz_dps10);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->lis_mg[2]);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->adxl_mg[2]);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->mag_mgauss[0]);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->mag_mgauss[1]);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->mag_mgauss[2]);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_u32(buf, cap, p, s->press_pa);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->temp_c100);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_i32(buf, cap, p, s->rel_alt_cm);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_u32(buf, cap, p, s->flash_pages);
    p = telem_append_str(buf, cap, p, ",");
    p = telem_append_u32(buf, cap, p, (uint32_t)s->flags);
    p = telem_append_str(buf, cap, p, "\r\n");
    if (p >= cap) {
        return 0u;                               /* truncated: caller drops the line */
    }
    return p;
}
