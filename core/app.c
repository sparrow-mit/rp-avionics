#include "core/app.h"
#include "core/snapshot.h"
#include "drivers/adxl345.h"
#include "drivers/bmp280.h"

#define LED_TOGGLE_FRAMES_OK    12u   /* ~2 Hz blink at 50 Hz frames */
#define LED_TOGGLE_FRAMES_FAULT 3u    /* ~8 Hz blink */
#define REPROBE_PERIOD_FRAMES   50u   /* 1.0 s auto-reprobe when a sensor is offline */
#define DIAG_PERIOD_FRAMES      100u  /* 2.0 s live # diag line while offline */
#define LINE_MAX                96u
#define BANNER_MAX              256u

static bmp280_dev_t  s_bmp;
static adxl345_dev_t s_adxl;
static snapshot_t    s_snap;
static telem_ring_t  s_ring;

static hal_status_t s_bmp_status  = HAL_ERR_NOT_READY;
static hal_status_t s_adxl_status = HAL_ERR_NOT_READY;
static int s_bmp_online;
static int s_adxl_online;
static int s_baro_last_ok;
static int s_imu_last_ok;
static int s_imu_sat;

/* IMU window */
static int32_t  s_win_sum[3];
static uint32_t s_win_n;
static int32_t  s_win_peak_az;
static int16_t  s_avg_mg[3];
static int16_t  s_peak_az_mg;
static int      s_have_window;

/* 200 Hz pair */
static int32_t  s_pair_sum[3];
static uint32_t s_pair_n;
static int16_t  s_pair_mg[3];
static int      s_have_pair;

/* Baro */
static uint32_t s_press_q24_8;
static uint32_t s_press_pa;
static int16_t  s_temp_c100;
static uint64_t s_p0_sum;
static uint32_t s_p0_n;
static uint32_t s_p0_q24_8;
static int      s_p0_locked;
static int32_t  s_rel_alt_cm;

/* Telemetry bookkeeping */
static uint32_t s_frames;
static uint32_t s_dropped;
static int      s_drop_pending;
static int      s_overrun_pending;
static uint32_t s_led_count;
static uint32_t s_reprobe_count;
static uint32_t s_diag_count;

static size_t append_sensor_line(char *b, size_t cap, size_t p,
                                 const char *name, hal_status_t st,
                                 uint8_t id, uint8_t extra, int with_extra)
{
    p = telem_append_str(b, cap, p, "# ");
    p = telem_append_str(b, cap, p, name);
    p = telem_append_str(b, cap, p, " status=");
    p = telem_append_u32(b, cap, p, (uint32_t)st);
    p = telem_append_str(b, cap, p, " id=0x");
    p = telem_append_hex8(b, cap, p, id);
    if (with_extra != 0) {
        p = telem_append_str(b, cap, p, " spl06_id=0x");
        p = telem_append_hex8(b, cap, p, extra);
    }
    p = telem_append_str(b, cap, p, "\r\n");
    return p;
}

static void update_banner(int emit_now)
{
    char banner[BANNER_MAX];
    size_t p = 0u;
    p = telem_append_str(banner, BANNER_MAX - 1u, p, "# boot ");
    p = telem_append_str(banner, BANNER_MAX - 1u, p, hal_target_name());
    p = telem_append_str(banner, BANNER_MAX - 1u, p, "\r\n");
    p = append_sensor_line(banner, BANNER_MAX - 1u, p, "bmp280", s_bmp_status,
                           s_bmp.chip_id, s_bmp.diag_spl06_id,
                           (s_bmp_status == HAL_ERR_DEVICE) ? 1 : 0);
    p = append_sensor_line(banner, BANNER_MAX - 1u, p, "adxl345", s_adxl_status,
                           s_adxl.dev_id, 0u, 0);
    p = telem_append_str(banner, BANNER_MAX - 1u, p, "# " TELEM_CSV_HEADER "\r\n");
    banner[p] = '\0';

    hal_uart_set_banner((const uint8_t *)banner, p);
    if (emit_now != 0) {
        if (hal_uart_write((const uint8_t *)banner, p) != HAL_OK) {
            s_dropped++;
        }
        hal_uart_pump();
    }
}

static void emit_diag_line(void)
{
    char line[LINE_MAX];
    size_t p = 0u;
    p = telem_append_str(line, LINE_MAX - 1u, p, "# diag ");
    p = telem_append_str(line, LINE_MAX - 1u, p, hal_target_name());
    p = telem_append_str(line, LINE_MAX - 1u, p, " bmp=");
    p = telem_append_u32(line, LINE_MAX - 1u, p, (uint32_t)s_bmp_status);
    p = telem_append_str(line, LINE_MAX - 1u, p, ":0x");
    p = telem_append_hex8(line, LINE_MAX - 1u, p, s_bmp.chip_id);
    if (s_bmp_status == HAL_ERR_DEVICE) {
        p = telem_append_str(line, LINE_MAX - 1u, p, "(spl=0x");
        p = telem_append_hex8(line, LINE_MAX - 1u, p, s_bmp.diag_spl06_id);
        p = telem_append_str(line, LINE_MAX - 1u, p, ")");
    }
    p = telem_append_str(line, LINE_MAX - 1u, p, " adxl=");
    p = telem_append_u32(line, LINE_MAX - 1u, p, (uint32_t)s_adxl_status);
    p = telem_append_str(line, LINE_MAX - 1u, p, ":0x");
    p = telem_append_hex8(line, LINE_MAX - 1u, p, s_adxl.dev_id);
    p = telem_append_str(line, LINE_MAX - 1u, p, "\r\n");
    (void)hal_uart_write((const uint8_t *)line, p);
}

hal_status_t avionics_init(void)
{
    hal_status_t st = hal_board_init();
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(50000u);                    /* sensor & breakout LDO settle time */

    s_bmp_status  = bmp280_init(&s_bmp);
    s_adxl_status = adxl345_init(&s_adxl);
    s_bmp_online  = (s_bmp_status == HAL_OK);
    s_adxl_online = (s_adxl_status == HAL_OK);
    s_reprobe_count = 0u;
    s_diag_count = 0u;

    update_banner(1);

    if (!s_bmp_online) {
        st = s_bmp_status;
    }
    if (!s_adxl_online) {
        st = s_adxl_status;
    }
    return st;
}

void avionics_step_io(void)
{
    hal_uart_pump();
}

void avionics_note_overrun(void)
{
    s_overrun_pending = 1;
}

void avionics_step_imu_400hz(void)
{
    if (!s_adxl_online) {
        s_imu_last_ok = 0;
        return;
    }
    adxl345_sample_t s;
    hal_status_t st = adxl345_read_sample(&s_adxl, &s);
    if (st != HAL_OK) {
        s_imu_last_ok = 0;
        return;
    }
    s_imu_last_ok = 1;
    if ((s.flags & ADXL345_FLAG_SATURATED) != 0u) {
        s_imu_sat = 1;
    }

    for (uint32_t a = 0u; a < 3u; a++) {
        s_win_sum[a]  += s.mg[a];
        s_pair_sum[a] += s.mg[a];
    }
    int32_t az = s.mg[2];
    int32_t abs_az = (az < 0) ? -az : az;
    int32_t abs_peak = (s_win_peak_az < 0) ? -s_win_peak_az : s_win_peak_az;
    if (s_win_n == 0u || abs_az > abs_peak) {
        s_win_peak_az = az;
    }
    s_win_n++;
    s_pair_n++;

    if (s_pair_n >= 2u) {
        for (uint32_t a = 0u; a < 3u; a++) {
            s_pair_mg[a] = (int16_t)(s_pair_sum[a] / 2);
            s_pair_sum[a] = 0;
        }
        s_pair_n = 0u;
        s_have_pair = 1;
    }
    if (s_win_n >= IMU_WINDOW_SAMPLES) {
        for (uint32_t a = 0u; a < 3u; a++) {
            s_avg_mg[a] = (int16_t)(s_win_sum[a] / (int32_t)IMU_WINDOW_SAMPLES);
            s_win_sum[a] = 0;
        }
        s_peak_az_mg = (int16_t)s_win_peak_az;
        s_win_n = 0u;
        s_win_peak_az = 0;
        s_have_window = 1;
    }
}

void avionics_step_baro_50hz(void)
{
    if (!s_bmp_online) {
        s_baro_last_ok = 0;
        return;
    }
    bmp280_sample_t s;
    hal_status_t st = bmp280_read_sample(&s_bmp, &s);
    if (st != HAL_OK) {
        s_baro_last_ok = 0;
        return;
    }
    s_baro_last_ok = 1;
    s_press_q24_8 = s.press_q24_8;
    s_press_pa = s.press_pa;
    s_temp_c100 = (int16_t)s.temp_c100;

    if (!s_p0_locked) {
        s_p0_sum += (uint64_t)s.press_q24_8;
        s_p0_n++;
        if (s_p0_n >= P0_SAMPLES) {
            s_p0_q24_8 = (uint32_t)(s_p0_sum / P0_SAMPLES);
            s_p0_locked = 1;
        }
        s_rel_alt_cm = 0;
    } else if (s_p0_q24_8 != 0u) {
        /* h ~ 8434 m * (P0 - P) / P0, in centimetres. First-order, fine near the ground. */
        int64_t dp = (int64_t)s_p0_q24_8 - (int64_t)s.press_q24_8;
        s_rel_alt_cm = (int32_t)(((int64_t)843400 * dp) / (int64_t)s_p0_q24_8);
    }
}

void avionics_step_telem_50hz(void)
{
    telem_sample_t t;
    t.t_us = (uint32_t)hal_time_now_us();
    t.ax_mg = s_avg_mg[0];
    t.ay_mg = s_avg_mg[1];
    t.az_mg = s_avg_mg[2];
    t.peak_az_mg = s_peak_az_mg;
    t.press_pa = s_press_pa;
    t.temp_c100 = s_temp_c100;
    t.rel_alt_cm = s_rel_alt_cm;

    uint32_t f = 0u;
    if (s_bmp_online && s_baro_last_ok) { f |= TELEM_FLAG_BARO_OK; } else { f |= TELEM_FLAG_BARO_ERR; }
    if (s_adxl_online && s_imu_last_ok) { f |= TELEM_FLAG_IMU_OK; } else { f |= TELEM_FLAG_IMU_ERR; }
    if (s_p0_locked)       { f |= TELEM_FLAG_P0_LOCKED; }
    if (s_imu_sat)         { f |= TELEM_FLAG_IMU_SAT; }
    if (s_drop_pending)    { f |= TELEM_FLAG_UART_DROP; }
    if (s_overrun_pending) { f |= TELEM_FLAG_OVERRUN; }
    t.flags = f;
    s_imu_sat = 0;
    s_drop_pending = 0;
    s_overrun_pending = 0;

    snapshot_write(&s_snap, &t);
    telem_sample_t out;
    if (snapshot_read(&s_snap, &out) == 0) {
        out = t;
    }
    telem_ring_push(&s_ring, &out);
    s_frames++;

    char line[LINE_MAX];
    size_t n = telem_format_csv(&out, line, sizeof line);
    if (n == 0u || hal_uart_write((const uint8_t *)line, n) != HAL_OK) {
        s_dropped++;
        s_drop_pending = 1;
    }

    if (!s_bmp_online || !s_adxl_online) {
        s_reprobe_count++;
        if (s_reprobe_count >= REPROBE_PERIOD_FRAMES) {
            s_reprobe_count = 0u;
            int changed = 0;
            if (!s_bmp_online) {
                s_bmp_status = bmp280_init(&s_bmp);
                if (s_bmp_status == HAL_OK) {
                    s_bmp_online = 1;
                    changed = 1;
                }
            }
            if (!s_adxl_online) {
                s_adxl_status = adxl345_init(&s_adxl);
                if (s_adxl_status == HAL_OK) {
                    s_adxl_online = 1;
                    changed = 1;
                }
            }
            if (changed != 0) {
                update_banner(1);
            }
        }
        s_diag_count++;
        if (s_diag_count >= DIAG_PERIOD_FRAMES) {
            s_diag_count = 0u;
            emit_diag_line();
        }
    }

    uint32_t period = (s_bmp_online && s_adxl_online) ? LED_TOGGLE_FRAMES_OK : LED_TOGGLE_FRAMES_FAULT;
    s_led_count++;
    if (s_led_count >= period) {
        s_led_count = 0u;
        hal_led_toggle();
    }
}

int avionics_bmp_online(void)  { return s_bmp_online; }
int avionics_adxl_online(void) { return s_adxl_online; }
int avionics_p0_locked(void)   { return s_p0_locked; }
uint32_t avionics_telem_frames(void)  { return s_frames; }
uint32_t avionics_telem_dropped(void) { return s_dropped; }
telem_ring_t *avionics_ring(void)     { return &s_ring; }

int avionics_get_accel_200hz(int16_t mg_out[3])
{
    if (!s_have_pair) {
        return 0;
    }
    for (uint32_t a = 0u; a < 3u; a++) {
        mg_out[a] = s_pair_mg[a];
    }
    return 1;
}
