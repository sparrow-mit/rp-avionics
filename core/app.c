#include "core/app.h"
#include "core/flash_log.h"
#include "core/snapshot.h"
#include "drivers/adxl345.h"
#include "drivers/bmp280.h"
#include "drivers/lis3dh.h"
#include "drivers/mmc56x3.h"
#include "drivers/mpu6500.h"
#include "drivers/w25qxx.h"

#define LED_TOGGLE_FRAMES_OK    12u   /* ~2 Hz blink at 50 Hz frames */
#define LED_TOGGLE_FRAMES_FAULT 3u    /* ~8 Hz blink */
#define REPROBE_PERIOD_FRAMES   50u   /* 1.0 s auto-reprobe when a sensor is offline */
#define DIAG_PERIOD_FRAMES      100u  /* 2.0 s live # diag line while offline */
#define ACCEL_MISMATCH_MG       500   /* 0.5 g cross-check threshold */
#define LINE_MAX                192u
#define BANNER_MAX              512u
#define CMD_MAX                 32u

static bmp280_dev_t  s_bmp;
static mpu6500_dev_t s_mpu;
static lis3dh_dev_t  s_lis;
static adxl345_dev_t s_adxl;
static mmc56x3_dev_t s_mmc;
static w25q_dev_t    s_flash;

static snapshot_t    s_snap;
static telem_ring_t  s_ring;

static hal_status_t s_bmp_status   = HAL_ERR_NOT_READY;
static hal_status_t s_mpu_status   = HAL_ERR_NOT_READY;
static hal_status_t s_lis_status   = HAL_ERR_NOT_READY;
static hal_status_t s_adxl_status  = HAL_ERR_NOT_READY;
static hal_status_t s_mmc_status   = HAL_ERR_NOT_READY;
static hal_status_t s_flash_status = HAL_ERR_NOT_READY;

static int s_bmp_online;
static int s_mpu_online;
static int s_lis_online;
static int s_adxl_online;
static int s_mmc_online;
static int s_flash_online;

static int s_baro_last_ok;
static int s_mpu_last_ok;
static int s_lis_last_ok;
static int s_adxl_last_ok;
static int s_mag_last_ok;
static int s_imu_sat;

/* Per-sensor 8-sample (50 Hz) accumulators */
static int32_t  s_mpu_a_sum[3];
static int32_t  s_mpu_g_sum[3];
static uint32_t s_mpu_n;
static int16_t  s_mpu_a_avg[3];
static int16_t  s_mpu_g_avg[3];

static int32_t  s_lis_sum[3];
static uint32_t s_lis_n;
static int16_t  s_lis_avg[3];

static int32_t  s_adxl_sum[3];
static uint32_t s_adxl_n;
static int16_t  s_adxl_avg[3];

/* Active primary accelerometer window (MPU -> LIS -> ADXL) */
static int32_t  s_prim_sum[3];
static uint32_t s_prim_n;
static int32_t  s_prim_peak_az;
static int16_t  s_prim_avg[3];
static int16_t  s_peak_az_mg;

/* 200 Hz pair for Phase 2 fusion */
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

/* Magnetometer */
static int16_t  s_mag_mgauss[3];

/* Telemetry & RX command state */
static uint32_t s_frames;
static uint32_t s_dropped;
static int      s_drop_pending;
static int      s_overrun_pending;
static uint32_t s_led_count;
static uint32_t s_reprobe_count;
static uint32_t s_diag_count;

static char     s_banner_buf[BANNER_MAX];
static char     s_line_buf[LINE_MAX];
static char     s_cmd_buf[CMD_MAX];
static size_t   s_cmd_len;

static int16_t clamp_i16(int32_t v)
{
    if (v > 32767) { return 32767; }
    if (v < -32768) { return -32768; }
    return (int16_t)v;
}

static int32_t abs_i32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static int str_eq(const char *a, const char *b)
{
    for (size_t i = 0u; i < CMD_MAX; i++) {
        if (a[i] != b[i]) {
            return 0;
        }
        if (a[i] == '\0') {
            return 1;
        }
    }
    return 1;
}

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
    size_t cap = BANNER_MAX - 1u;
    size_t p = 0u;
    p = telem_append_str(s_banner_buf, cap, p, "# boot ");
    p = telem_append_str(s_banner_buf, cap, p, hal_target_name());
    p = telem_append_str(s_banner_buf, cap, p, "\r\n");

    p = append_sensor_line(s_banner_buf, cap, p, "bmp280", s_bmp_status,
                           s_bmp.chip_id, s_bmp.diag_spl06_id,
                           (s_bmp_status == HAL_ERR_DEVICE) ? 1 : 0);
    p = append_sensor_line(s_banner_buf, cap, p, "mpu6500", s_mpu_status,
                           s_mpu.chip_id, 0u, 0);
    p = append_sensor_line(s_banner_buf, cap, p, "lis3dh", s_lis_status,
                           s_lis.chip_id, 0u, 0);
    p = append_sensor_line(s_banner_buf, cap, p, s_adxl.on_i2c ? "adxl345(i2c)" : "adxl345",
                           s_adxl_status, s_adxl.dev_id, 0u, 0);
    p = append_sensor_line(s_banner_buf, cap, p, "mmc56x3", s_mmc_status,
                           s_mmc.product_id, 0u, 0);

    p = telem_append_str(s_banner_buf, cap, p, "# w25qxx status=");
    p = telem_append_u32(s_banner_buf, cap, p, (uint32_t)s_flash_status);
    p = telem_append_str(s_banner_buf, cap, p, " jedec=0x");
    p = telem_append_hex8(s_banner_buf, cap, p, s_flash.mfg_id);
    p = telem_append_hex8(s_banner_buf, cap, p, s_flash.mem_type);
    p = telem_append_hex8(s_banner_buf, cap, p, s_flash.cap_code);
    p = telem_append_str(s_banner_buf, cap, p, " size_kb=");
    p = telem_append_u32(s_banner_buf, cap, p, s_flash.capacity_bytes >> 10);
    p = telem_append_str(s_banner_buf, cap, p, " next_page=");
    p = telem_append_u32(s_banner_buf, cap, p, flash_log_next_page());
    p = telem_append_str(s_banner_buf, cap, p, "\r\n# " TELEM_CSV_HEADER "\r\n");
    s_banner_buf[p] = '\0';

    hal_uart_set_banner((const uint8_t *)s_banner_buf, p);
    if (emit_now != 0) {
        if (hal_uart_write((const uint8_t *)s_banner_buf, p) != HAL_OK) {
            s_dropped++;
        }
        hal_uart_pump();
    }
}

static void emit_diag_line(void)
{
    size_t cap = LINE_MAX - 1u;
    size_t p = 0u;
    p = telem_append_str(s_line_buf, cap, p, "# diag ");
    p = telem_append_str(s_line_buf, cap, p, hal_target_name());
    p = telem_append_str(s_line_buf, cap, p, " bmp=");
    p = telem_append_u32(s_line_buf, cap, p, (uint32_t)s_bmp_status);
    p = telem_append_str(s_line_buf, cap, p, ":0x");
    p = telem_append_hex8(s_line_buf, cap, p, s_bmp.chip_id);
    p = telem_append_str(s_line_buf, cap, p, " mpu=");
    p = telem_append_u32(s_line_buf, cap, p, (uint32_t)s_mpu_status);
    p = telem_append_str(s_line_buf, cap, p, ":0x");
    p = telem_append_hex8(s_line_buf, cap, p, s_mpu.chip_id);
    p = telem_append_str(s_line_buf, cap, p, " lis=");
    p = telem_append_u32(s_line_buf, cap, p, (uint32_t)s_lis_status);
    p = telem_append_str(s_line_buf, cap, p, ":0x");
    p = telem_append_hex8(s_line_buf, cap, p, s_lis.chip_id);
    p = telem_append_str(s_line_buf, cap, p, " adxl=");
    p = telem_append_u32(s_line_buf, cap, p, (uint32_t)s_adxl_status);
    p = telem_append_str(s_line_buf, cap, p, ":0x");
    p = telem_append_hex8(s_line_buf, cap, p, s_adxl.dev_id);
    p = telem_append_str(s_line_buf, cap, p, " mag=");
    p = telem_append_u32(s_line_buf, cap, p, (uint32_t)s_mmc_status);
    p = telem_append_str(s_line_buf, cap, p, ":0x");
    p = telem_append_hex8(s_line_buf, cap, p, s_mmc.product_id);
    p = telem_append_str(s_line_buf, cap, p, " fl=");
    p = telem_append_u32(s_line_buf, cap, p, (uint32_t)s_flash_status);
    p = telem_append_str(s_line_buf, cap, p, "\r\n");
    (void)hal_uart_write((const uint8_t *)s_line_buf, p);
}

static void reset_state(void)
{
    s_baro_last_ok = 0;
    s_mpu_last_ok = 0;
    s_lis_last_ok = 0;
    s_adxl_last_ok = 0;
    s_mag_last_ok = 0;
    s_imu_sat = 0;

    for (uint32_t a = 0u; a < 3u; a++) {
        s_mpu_a_sum[a] = 0; s_mpu_g_sum[a] = 0;
        s_mpu_a_avg[a] = 0; s_mpu_g_avg[a] = 0;
        s_lis_sum[a]   = 0; s_lis_avg[a]   = 0;
        s_adxl_sum[a]  = 0; s_adxl_avg[a]  = 0;
        s_prim_sum[a]  = 0; s_prim_avg[a]  = 0;
        s_pair_sum[a]  = 0; s_pair_mg[a]   = 0;
        s_mag_mgauss[a] = 0;
    }
    s_mpu_n = 0u; s_lis_n = 0u; s_adxl_n = 0u;
    s_prim_n = 0u; s_prim_peak_az = 0; s_peak_az_mg = 0;
    s_pair_n = 0u; s_have_pair = 0;

    s_press_q24_8 = 0u; s_press_pa = 0u; s_temp_c100 = 0;
    s_p0_sum = 0u; s_p0_n = 0u; s_p0_q24_8 = 0u; s_p0_locked = 0; s_rel_alt_cm = 0;

    s_ring.head = 0u; s_ring.tail = 0u; s_ring.overwritten = 0u;
    s_snap.seq = 0u;
    s_frames = 0u; s_dropped = 0u;
    s_drop_pending = 0; s_overrun_pending = 0;
    s_led_count = 0u; s_reprobe_count = 0u; s_diag_count = 0u;
    s_cmd_len = 0u;
}

hal_status_t avionics_init(void)
{
    reset_state();

    hal_status_t st = hal_board_init();
    if (st != HAL_OK) {
        return st;
    }
    hal_delay_us(50000u);                    /* sensor & breakout LDO settle time */

    /* Mandatory SPI0 I2C-lockout order before general multi-device polling:
     * 1. MPU-6500/9250 (USER_CTRL.I2C_IF_DIS), 2. LIS3DH (reg 0x17 |= 0x80),
     * 3. BMP280 (first CSB edge latches SPI), 4. ADXL345 (SPI0 or I2C0@0x53). */
    s_mpu_status   = mpu6500_init(&s_mpu);
    s_lis_status   = lis3dh_init(&s_lis);
    s_bmp_status   = bmp280_init(&s_bmp);
    s_adxl_status  = adxl345_init(&s_adxl);
    s_mmc_status   = mmc56x3_init(&s_mmc);
    s_flash_status = w25q_init(&s_flash);

    s_mpu_online   = (s_mpu_status == HAL_OK);
    s_lis_online   = (s_lis_status == HAL_OK);
    s_bmp_online   = (s_bmp_status == HAL_OK);
    s_adxl_online  = (s_adxl_status == HAL_OK);
    s_mmc_online   = (s_mmc_status == HAL_OK);
    s_flash_online = (s_flash_status == HAL_OK);

    flash_log_init(s_flash_online ? &s_flash : NULL);
    update_banner(1);

    if (!s_bmp_online)   { st = s_bmp_status; }
    if (!s_mpu_online)   { st = s_mpu_status; }
    if (!s_lis_online)   { st = s_lis_status; }
    if (!s_adxl_online)  { st = s_adxl_status; }
    if (!s_mmc_online)   { st = s_mmc_status; }
    if (!s_flash_online) { st = s_flash_status; }
    return st;
}

static void emit_line_buf(size_t len)
{
    if (len > 0u) {
        (void)hal_uart_write((const uint8_t *)s_line_buf, len);
        hal_uart_pump();
    }
}

static int probe_offline_once(void)
{
    int changed = 0;
    if (!s_mpu_online) {
        s_mpu_status = mpu6500_init(&s_mpu);
        if (s_mpu_status == HAL_OK) { s_mpu_online = 1; changed = 1; }
    }
    if (!s_lis_online) {
        s_lis_status = lis3dh_init(&s_lis);
        if (s_lis_status == HAL_OK) { s_lis_online = 1; changed = 1; }
    }
    if (!s_bmp_online) {
        s_bmp_status = bmp280_init(&s_bmp);
        if (s_bmp_status == HAL_OK) { s_bmp_online = 1; changed = 1; }
    }
    if (!s_adxl_online) {
        s_adxl_status = adxl345_init(&s_adxl);
        if (s_adxl_status == HAL_OK) { s_adxl_online = 1; changed = 1; }
    }
    if (!s_mmc_online) {
        s_mmc_status = mmc56x3_init(&s_mmc);
        if (s_mmc_status == HAL_OK) { s_mmc_online = 1; changed = 1; }
    }
    if (!s_flash_online) {
        s_flash_status = w25q_init(&s_flash);
        if (s_flash_status == HAL_OK) {
            s_flash_online = 1;
            flash_log_init(&s_flash);
            changed = 1;
        }
    }
    return changed;
}

static void cmd_selftest(void)
{
    size_t cap = LINE_MAX - 1u;
    size_t p;
    uint32_t ok_count = 0u;

    if (probe_offline_once() != 0) {
        update_banner(0);
    }

    p = 0u;
    p = telem_append_str(s_line_buf, cap, p, "# selftest_begin target=");
    p = telem_append_str(s_line_buf, cap, p, hal_target_name());
    p = telem_append_str(s_line_buf, cap, p, "\r\n");
    emit_line_buf(p);

    /* BMP280 / BME280 */
    {
        bmp280_sample_t bs;
        hal_status_t st = s_bmp_status;
        uint32_t press = 0u;
        int32_t temp = 0;
        if (s_bmp_online) {
            st = bmp280_read_sample(&s_bmp, &bs);
            if (st == HAL_OK) {
                press = bs.press_pa;
                temp = bs.temp_c100;
                ok_count++;
            }
        }
        p = 0u;
        p = telem_append_str(s_line_buf, cap, p, "# st_bmp status=");
        p = telem_append_u32(s_line_buf, cap, p, (uint32_t)st);
        p = telem_append_str(s_line_buf, cap, p, " id=0x");
        p = telem_append_hex8(s_line_buf, cap, p, s_bmp.chip_id);
        if (st == HAL_ERR_DEVICE) {
            p = telem_append_str(s_line_buf, cap, p, " spl06_id=0x");
            p = telem_append_hex8(s_line_buf, cap, p, s_bmp.diag_spl06_id);
        }
        p = telem_append_str(s_line_buf, cap, p, " press_pa=");
        p = telem_append_u32(s_line_buf, cap, p, press);
        p = telem_append_str(s_line_buf, cap, p, " temp_c100=");
        p = telem_append_i32(s_line_buf, cap, p, temp);
        p = telem_append_str(s_line_buf, cap, p, " p0_locked=");
        p = telem_append_u32(s_line_buf, cap, p, (uint32_t)(s_p0_locked ? 1u : 0u));
        p = telem_append_str(s_line_buf, cap, p, "\r\n");
        emit_line_buf(p);
    }

    /* MPU-9250 / MPU-6500 */
    {
        mpu6500_sample_t ms;
        hal_status_t st = s_mpu_status;
        int32_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0, tc = 0;
        if (s_mpu_online) {
            st = mpu6500_read_sample(&s_mpu, &ms);
            if (st == HAL_OK) {
                ax = ms.accel_mg[0]; ay = ms.accel_mg[1]; az = ms.accel_mg[2];
                gx = ms.gyro_dps10[0]; gy = ms.gyro_dps10[1]; gz = ms.gyro_dps10[2];
                tc = ms.temp_c100;
                ok_count++;
            }
        }
        p = 0u;
        p = telem_append_str(s_line_buf, cap, p, "# st_mpu status=");
        p = telem_append_u32(s_line_buf, cap, p, (uint32_t)st);
        p = telem_append_str(s_line_buf, cap, p, " id=0x");
        p = telem_append_hex8(s_line_buf, cap, p, s_mpu.chip_id);
        p = telem_append_str(s_line_buf, cap, p, " ax=");
        p = telem_append_i32(s_line_buf, cap, p, ax);
        p = telem_append_str(s_line_buf, cap, p, " ay=");
        p = telem_append_i32(s_line_buf, cap, p, ay);
        p = telem_append_str(s_line_buf, cap, p, " az=");
        p = telem_append_i32(s_line_buf, cap, p, az);
        p = telem_append_str(s_line_buf, cap, p, " gx=");
        p = telem_append_i32(s_line_buf, cap, p, gx);
        p = telem_append_str(s_line_buf, cap, p, " gy=");
        p = telem_append_i32(s_line_buf, cap, p, gy);
        p = telem_append_str(s_line_buf, cap, p, " gz=");
        p = telem_append_i32(s_line_buf, cap, p, gz);
        p = telem_append_str(s_line_buf, cap, p, " temp_c100=");
        p = telem_append_i32(s_line_buf, cap, p, tc);
        p = telem_append_str(s_line_buf, cap, p, "\r\n");
        emit_line_buf(p);
    }

    /* LIS3DH */
    {
        lis3dh_sample_t ls;
        hal_status_t st = s_lis_status;
        int32_t ax = 0, ay = 0, az = 0;
        if (s_lis_online) {
            st = lis3dh_read_sample(&s_lis, &ls);
            if (st == HAL_OK) {
                ax = ls.mg[0]; ay = ls.mg[1]; az = ls.mg[2];
                ok_count++;
            }
        }
        p = 0u;
        p = telem_append_str(s_line_buf, cap, p, "# st_lis status=");
        p = telem_append_u32(s_line_buf, cap, p, (uint32_t)st);
        p = telem_append_str(s_line_buf, cap, p, " id=0x");
        p = telem_append_hex8(s_line_buf, cap, p, s_lis.chip_id);
        p = telem_append_str(s_line_buf, cap, p, " ax=");
        p = telem_append_i32(s_line_buf, cap, p, ax);
        p = telem_append_str(s_line_buf, cap, p, " ay=");
        p = telem_append_i32(s_line_buf, cap, p, ay);
        p = telem_append_str(s_line_buf, cap, p, " az=");
        p = telem_append_i32(s_line_buf, cap, p, az);
        p = telem_append_str(s_line_buf, cap, p, "\r\n");
        emit_line_buf(p);
    }

    /* ADXL345 */
    {
        adxl345_sample_t as;
        hal_status_t st = s_adxl_status;
        int32_t ax = 0, ay = 0, az = 0;
        if (s_adxl_online) {
            st = adxl345_read_sample(&s_adxl, &as);
            if (st == HAL_OK) {
                ax = as.mg[0]; ay = as.mg[1]; az = as.mg[2];
                ok_count++;
            }
        }
        p = 0u;
        p = telem_append_str(s_line_buf, cap, p, "# st_adxl status=");
        p = telem_append_u32(s_line_buf, cap, p, (uint32_t)st);
        p = telem_append_str(s_line_buf, cap, p, " id=0x");
        p = telem_append_hex8(s_line_buf, cap, p, s_adxl.dev_id);
        p = telem_append_str(s_line_buf, cap, p, s_adxl.on_i2c ? " bus=i2c ax=" : " bus=spi ax=");
        p = telem_append_i32(s_line_buf, cap, p, ax);
        p = telem_append_str(s_line_buf, cap, p, " ay=");
        p = telem_append_i32(s_line_buf, cap, p, ay);
        p = telem_append_str(s_line_buf, cap, p, " az=");
        p = telem_append_i32(s_line_buf, cap, p, az);
        p = telem_append_str(s_line_buf, cap, p, "\r\n");
        emit_line_buf(p);
    }

    /* MMC56x3 */
    {
        mmc56x3_sample_t mm;
        hal_status_t st = s_mmc_status;
        int32_t mx = 0, my = 0, mz = 0;
        if (s_mmc_online) {
            st = mmc56x3_read_sample(&s_mmc, &mm);
            if (st == HAL_OK) {
                mx = mm.mgauss[0]; my = mm.mgauss[1]; mz = mm.mgauss[2];
                ok_count++;
            }
        }
        p = 0u;
        p = telem_append_str(s_line_buf, cap, p, "# st_mmc status=");
        p = telem_append_u32(s_line_buf, cap, p, (uint32_t)st);
        p = telem_append_str(s_line_buf, cap, p, " id=0x");
        p = telem_append_hex8(s_line_buf, cap, p, s_mmc.product_id);
        p = telem_append_str(s_line_buf, cap, p, " mx=");
        p = telem_append_i32(s_line_buf, cap, p, mx);
        p = telem_append_str(s_line_buf, cap, p, " my=");
        p = telem_append_i32(s_line_buf, cap, p, my);
        p = telem_append_str(s_line_buf, cap, p, " mz=");
        p = telem_append_i32(s_line_buf, cap, p, mz);
        p = telem_append_str(s_line_buf, cap, p, "\r\n");
        emit_line_buf(p);
    }

    /* 7Semi W25Qxx NOR Flash */
    {
        hal_status_t st = s_flash_status;
        int busy = 0;
        if (s_flash_online) {
            st = w25q_is_busy(&s_flash, &busy);
            if (st == HAL_OK) {
                ok_count++;
            }
        }
        p = 0u;
        p = telem_append_str(s_line_buf, cap, p, "# st_flash status=");
        p = telem_append_u32(s_line_buf, cap, p, (uint32_t)st);
        p = telem_append_str(s_line_buf, cap, p, " jedec=0x");
        p = telem_append_hex8(s_line_buf, cap, p, s_flash.mfg_id);
        p = telem_append_hex8(s_line_buf, cap, p, s_flash.mem_type);
        p = telem_append_hex8(s_line_buf, cap, p, s_flash.cap_code);
        p = telem_append_str(s_line_buf, cap, p, " size_kb=");
        p = telem_append_u32(s_line_buf, cap, p, s_flash.capacity_bytes >> 10);
        p = telem_append_str(s_line_buf, cap, p, " used_pages=");
        p = telem_append_u32(s_line_buf, cap, p, flash_log_next_page());
        p = telem_append_str(s_line_buf, cap, p, " total_pages=");
        p = telem_append_u32(s_line_buf, cap, p, flash_log_total_pages());
        p = telem_append_str(s_line_buf, cap, p, "\r\n");
        emit_line_buf(p);
    }

    p = 0u;
    p = telem_append_str(s_line_buf, cap, p, "# selftest_end ok=");
    p = telem_append_u32(s_line_buf, cap, p, ok_count);
    p = telem_append_str(s_line_buf, cap, p, " total=6\r\n");
    emit_line_buf(p);
}

static void handle_rx_cmd(const char *cmd)
{
    if (str_eq(cmd, "#INFO")) {
        flash_log_cmd_info();
    } else if (str_eq(cmd, "#DUMP")) {
        flash_log_cmd_dump();
    } else if (str_eq(cmd, "#ERASE")) {
        flash_log_cmd_erase();
    } else if (str_eq(cmd, "#STATUS")) {
        update_banner(1);
    } else if (str_eq(cmd, "#SELFTEST")) {
        cmd_selftest();
    }
}

void avionics_step_io(void)
{
    hal_uart_pump();
    for (uint32_t i = 0u; i < 16u; i++) {
        uint8_t b = 0u;
        if (hal_uart_read_byte(&b) == 0) {
            break;
        }
        if (b == '\r' || b == '\n') {
            if (s_cmd_len > 0u) {
                s_cmd_buf[s_cmd_len] = '\0';
                handle_rx_cmd(s_cmd_buf);
                s_cmd_len = 0u;
            }
        } else if (s_cmd_len + 1u < CMD_MAX) {
            s_cmd_buf[s_cmd_len] = (char)b;
            s_cmd_len++;
        } else {
            s_cmd_len = 0u;                  /* overrun command line: discard */
        }
    }
}

void avionics_note_overrun(void)
{
    s_overrun_pending = 1;
}

static void feed_primary_accel(const int16_t mg[3])
{
    for (uint32_t a = 0u; a < 3u; a++) {
        s_prim_sum[a] += mg[a];
        s_pair_sum[a] += mg[a];
    }
    int32_t az = mg[2];
    if (s_prim_n == 0u || abs_i32(az) > abs_i32(s_prim_peak_az)) {
        s_prim_peak_az = az;
    }
    s_prim_n++;
    s_pair_n++;

    if (s_pair_n >= 2u) {
        for (uint32_t a = 0u; a < 3u; a++) {
            s_pair_mg[a] = (int16_t)(s_pair_sum[a] / 2);
            s_pair_sum[a] = 0;
        }
        s_pair_n = 0u;
        s_have_pair = 1;
    }
    if (s_prim_n >= IMU_WINDOW_SAMPLES) {
        for (uint32_t a = 0u; a < 3u; a++) {
            s_prim_avg[a] = (int16_t)(s_prim_sum[a] / (int32_t)IMU_WINDOW_SAMPLES);
            s_prim_sum[a] = 0;
        }
        s_peak_az_mg = (int16_t)s_prim_peak_az;
        s_prim_n = 0u;
        s_prim_peak_az = 0;
    }
}

void avionics_step_imu_400hz(void)
{
    int have_primary = 0;
    int16_t primary_mg[3] = { 0, 0, 0 };

    if (s_mpu_online) {
        mpu6500_sample_t ms;
        if (mpu6500_read_sample(&s_mpu, &ms) == HAL_OK) {
            s_mpu_last_ok = 1;
            if (ms.flags != 0u) { s_imu_sat = 1; }
            for (uint32_t a = 0u; a < 3u; a++) {
                s_mpu_a_sum[a] += ms.accel_mg[a];
                s_mpu_g_sum[a] += ms.gyro_dps10[a];
                primary_mg[a] = ms.accel_mg[a];
            }
            have_primary = 1;
            s_mpu_n++;
            if (s_mpu_n >= IMU_WINDOW_SAMPLES) {
                for (uint32_t a = 0u; a < 3u; a++) {
                    s_mpu_a_avg[a] = (int16_t)(s_mpu_a_sum[a] / (int32_t)IMU_WINDOW_SAMPLES);
                    s_mpu_g_avg[a] = (int16_t)(s_mpu_g_sum[a] / (int32_t)IMU_WINDOW_SAMPLES);
                    s_mpu_a_sum[a] = 0;
                    s_mpu_g_sum[a] = 0;
                }
                s_mpu_n = 0u;
            }
        } else {
            s_mpu_last_ok = 0;
        }
    } else {
        s_mpu_last_ok = 0;
    }

    if (s_lis_online) {
        lis3dh_sample_t ls;
        if (lis3dh_read_sample(&s_lis, &ls) == HAL_OK) {
            s_lis_last_ok = 1;
            if ((ls.flags & LIS3DH_FLAG_SATURATED) != 0u) { s_imu_sat = 1; }
            for (uint32_t a = 0u; a < 3u; a++) {
                s_lis_sum[a] += ls.mg[a];
                if (!have_primary) { primary_mg[a] = ls.mg[a]; }
            }
            if (!have_primary) { have_primary = 1; }
            s_lis_n++;
            if (s_lis_n >= IMU_WINDOW_SAMPLES) {
                for (uint32_t a = 0u; a < 3u; a++) {
                    s_lis_avg[a] = (int16_t)(s_lis_sum[a] / (int32_t)IMU_WINDOW_SAMPLES);
                    s_lis_sum[a] = 0;
                }
                s_lis_n = 0u;
            }
        } else {
            s_lis_last_ok = 0;
        }
    } else {
        s_lis_last_ok = 0;
    }

    if (s_adxl_online) {
        adxl345_sample_t as;
        if (adxl345_read_sample(&s_adxl, &as) == HAL_OK) {
            s_adxl_last_ok = 1;
            if ((as.flags & ADXL345_FLAG_SATURATED) != 0u) { s_imu_sat = 1; }
            for (uint32_t a = 0u; a < 3u; a++) {
                s_adxl_sum[a] += as.mg[a];
                if (!have_primary) { primary_mg[a] = as.mg[a]; }
            }
            if (!have_primary) { have_primary = 1; }
            s_adxl_n++;
            if (s_adxl_n >= IMU_WINDOW_SAMPLES) {
                for (uint32_t a = 0u; a < 3u; a++) {
                    s_adxl_avg[a] = (int16_t)(s_adxl_sum[a] / (int32_t)IMU_WINDOW_SAMPLES);
                    s_adxl_sum[a] = 0;
                }
                s_adxl_n = 0u;
            }
        } else {
            s_adxl_last_ok = 0;
        }
    } else {
        s_adxl_last_ok = 0;
    }

    if (have_primary) {
        feed_primary_accel(primary_mg);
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

void avionics_step_mag_50hz(void)
{
    if (!s_mmc_online) {
        s_mag_last_ok = 0;
        return;
    }
    mmc56x3_sample_t ms;
    if (mmc56x3_read_sample(&s_mmc, &ms) != HAL_OK) {
        s_mag_last_ok = 0;
        return;
    }
    s_mag_last_ok = 1;
    for (uint32_t a = 0u; a < 3u; a++) {
        s_mag_mgauss[a] = clamp_i16(ms.mgauss[a]);
    }
}

void avionics_step_flash_50hz(void)
{
    flash_log_step();
}

static int check_accel_mismatch(void)
{
    int16_t z[3];
    uint32_t n = 0u;
    if (s_mpu_online && s_mpu_last_ok)   { z[n++] = s_mpu_a_avg[2]; }
    if (s_lis_online && s_lis_last_ok)   { z[n++] = s_lis_avg[2]; }
    if (s_adxl_online && s_adxl_last_ok) { z[n++] = s_adxl_avg[2]; }
    for (uint32_t i = 0u; i < n; i++) {
        for (uint32_t j = i + 1u; j < n; j++) {
            if (abs_i32((int32_t)z[i] - (int32_t)z[j]) > ACCEL_MISMATCH_MG) {
                return 1;
            }
        }
    }
    return 0;
}

static void reprobe_offline_devices(void)
{
    int all_ok = s_bmp_online && s_mpu_online && s_lis_online &&
                 s_adxl_online && s_mmc_online && s_flash_online;
    if (all_ok) {
        return;
    }
    s_reprobe_count++;
    if (s_reprobe_count >= REPROBE_PERIOD_FRAMES) {
        s_reprobe_count = 0u;
        if (probe_offline_once() != 0) {
            update_banner(1);
        }
    }
    s_diag_count++;
    if (s_diag_count >= DIAG_PERIOD_FRAMES) {
        s_diag_count = 0u;
        emit_diag_line();
    }
}

void avionics_step_telem_50hz(void)
{
    telem_sample_t t;
    t.t_us       = (uint32_t)hal_time_now_us();
    t.ax_mg      = s_prim_avg[0];
    t.ay_mg      = s_prim_avg[1];
    t.az_mg      = s_prim_avg[2];
    t.peak_az_mg = s_peak_az_mg;
    t.gx_dps10   = s_mpu_g_avg[0];
    t.gy_dps10   = s_mpu_g_avg[1];
    t.gz_dps10   = s_mpu_g_avg[2];
    for (uint32_t a = 0u; a < 3u; a++) {
        t.mpu_mg[a]     = s_mpu_a_avg[a];
        t.lis_mg[a]     = s_lis_avg[a];
        t.adxl_mg[a]    = s_adxl_avg[a];
        t.mag_mgauss[a] = s_mag_mgauss[a];
    }
    t.press_pa    = s_press_pa;
    t.temp_c100   = s_temp_c100;
    t.rel_alt_cm  = s_rel_alt_cm;
    t.flash_pages = flash_log_next_page();

    uint16_t f = 0u;
    if (s_bmp_online && s_baro_last_ok)  { f |= TELEM_FLAG_BARO_OK; }
    if (s_mpu_online && s_mpu_last_ok)   { f |= TELEM_FLAG_MPU_OK; }
    if (s_lis_online && s_lis_last_ok)   { f |= TELEM_FLAG_LIS_OK; }
    if (s_adxl_online && s_adxl_last_ok) { f |= TELEM_FLAG_ADXL_OK; }
    if (s_mmc_online && s_mag_last_ok)   { f |= TELEM_FLAG_MAG_OK; }
    if (s_flash_online)                  { f |= TELEM_FLAG_FLASH_OK; }
    if (s_p0_locked)                     { f |= TELEM_FLAG_P0_LOCKED; }
    if (s_imu_sat)                       { f |= TELEM_FLAG_IMU_SAT; }
    if (check_accel_mismatch())          { f |= TELEM_FLAG_ACCEL_MISMATCH; }
    if (flash_log_full())                { f |= TELEM_FLAG_FLASH_FULL; }
    if (s_drop_pending)                  { f |= TELEM_FLAG_UART_DROP; }
    if (s_overrun_pending)               { f |= TELEM_FLAG_OVERRUN; }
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
    flash_log_append(&out);
    s_frames++;

    /* While #DUMP is streaming stored pages, pause live CSV output so lines do not interleave. */
    if (flash_log_dump_step() == 0) {
        size_t n = telem_format_csv(&out, s_line_buf, sizeof s_line_buf);
        if (n == 0u || hal_uart_write((const uint8_t *)s_line_buf, n) != HAL_OK) {
            s_dropped++;
            s_drop_pending = 1;
        }
        reprobe_offline_devices();
    }

    int all_ok = s_bmp_online && s_mpu_online && s_lis_online &&
                 s_adxl_online && s_mmc_online && s_flash_online;
    uint32_t period = all_ok ? LED_TOGGLE_FRAMES_OK : LED_TOGGLE_FRAMES_FAULT;
    s_led_count++;
    if (s_led_count >= period) {
        s_led_count = 0u;
        hal_led_toggle();
    }
}

int      avionics_bmp_online(void)    { return s_bmp_online; }
int      avionics_mpu_online(void)    { return s_mpu_online; }
int      avionics_lis_online(void)    { return s_lis_online; }
int      avionics_adxl_online(void)   { return s_adxl_online; }
int      avionics_mmc_online(void)    { return s_mmc_online; }
int      avionics_flash_online(void)  { return s_flash_online; }
int      avionics_p0_locked(void)     { return s_p0_locked; }
uint32_t avionics_telem_frames(void)  { return s_frames; }
uint32_t avionics_telem_dropped(void) { return s_dropped; }
uint32_t avionics_flash_pages(void)   { return flash_log_next_page(); }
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
