#include <stdio.h>
#include <string.h>
#include "core/app.h"
#include "core/flash_log.h"
#include "core/ringbuf.h"
#include "core/telemetry.h"
#include "drivers/adxl345.h"
#include "drivers/bmp280.h"
#include "drivers/lis3dh.h"
#include "drivers/mmc56x3.h"
#include "drivers/mpu6500.h"
#include "drivers/w25qxx.h"
#include "hal_sim.h"

static int g_suite_checks;
static int g_suite_fail;
static int g_total_checks;
static int g_total_fail;

#define CHECK(cond) do { \
    g_suite_checks++; \
    g_total_checks++; \
    if (!(cond)) { \
        printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        g_suite_fail++; \
        g_total_fail++; \
    } \
} while (0)

/* Bosch BMP280 datasheet example calibration (section 3.12) */
static void put16(uint8_t *p, int32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static void load_bosch_cal(void)
{
    uint8_t c[24];
    put16(&c[0], 27504);  put16(&c[2], 26435);  put16(&c[4], -1000);
    put16(&c[6], 36477);  put16(&c[8], -10685); put16(&c[10], 3024);
    put16(&c[12], 2855);  put16(&c[14], 140);   put16(&c[16], -7);
    put16(&c[18], 15500); put16(&c[20], -14600); put16(&c[22], 6000);
    sim_bmp_set_calib(c);
}

static void setup_nominal_pad(void)
{
    sim_reset();
    load_bosch_cal();
    sim_bmp_set_adc(415148, 519888);
    sim_mpu_set_raw(16, -24, 2048, 0, 164, -328, 82);
    sim_lis_set_raw12(1, -2, 83);
    sim_adxl_set_raw(2, -3, 256);
    sim_mmc_set_mgauss(210, -140, 415);
}

static void run_ticks(uint32_t first, uint32_t count)
{
    for (uint32_t tick = first; tick < first + count; tick++) {
        sim_advance_us(2500u);
        avionics_step_io();
        avionics_step_imu_400hz();
        uint32_t slot = tick & 7u;
        if (slot == 0u) {
            avionics_step_baro_50hz();
        } else if (slot == 2u) {
            avionics_step_mag_50hz();
        } else if (slot == 4u) {
            avionics_step_telem_50hz();
        } else if (slot == 6u) {
            avionics_step_flash_50hz();
        }
    }
}

/* 1. BMP280 / BME280 compensation, IDs, skipped/stale flags, SPL06 clone diag */
static void test_bmp280(void)
{
    bmp280_dev_t d;
    bmp280_sample_t s;

    sim_reset();
    load_bosch_cal();
    sim_bmp_set_adc(415148, 519888);
    CHECK(bmp280_init(&d) == HAL_OK);
    CHECK(d.chip_id == 0x58u);
    CHECK(bmp280_read_sample(&d, &s) == HAL_OK);
    CHECK(s.temp_c100 == 2508);
    CHECK(s.press_pa == 100653u);
    CHECK((s.flags & BMP280_FLAG_STALE) == 0u);

    /* Identical raw read sets BMP280_FLAG_STALE */
    CHECK(bmp280_read_sample(&d, &s) == HAL_OK);
    CHECK((s.flags & BMP280_FLAG_STALE) != 0u);

    /* Skipped ADC (0x80000) returns HAL_ERR_NOT_READY */
    sim_bmp_set_adc(0x80000, 519888);
    CHECK(bmp280_read_sample(&d, &s) == HAL_ERR_NOT_READY);
    CHECK((s.flags & BMP280_FLAG_SKIPPED) != 0u);

    /* BME280 (0x60) accepted */
    sim_reset(); load_bosch_cal();
    sim_bmp_set_id(0x60u);
    CHECK(bmp280_init(&d) == HAL_OK);
    CHECK(d.chip_id == 0x60u);

    /* Goertek SPL06-001 clone diagnostic */
    sim_reset(); load_bosch_cal();
    sim_bmp_set_id(0x10u);
    sim_bmp_set_spl06_id(0x10u);
    CHECK(bmp280_init(&d) == HAL_ERR_DEVICE);
    CHECK(d.diag_spl06_id == 0x10u);

    /* Disconnected bus */
    sim_reset(); load_bosch_cal();
    sim_bmp_present(0);
    CHECK(bmp280_init(&d) != HAL_OK);
}

/* 2. MPU-9250 / MPU-6500 / MPU-9255 IDs, I2C_IF_DIS lockout, scaling & saturation */
static void test_mpu6500(void)
{
    mpu6500_dev_t d;
    mpu6500_sample_t s;
    CHECK(mpu6500_raw_to_mg(2048) == 1000);
    CHECK(mpu6500_raw_to_mg(-2048) == -1000);
    CHECK(mpu6500_raw_to_mg(0) == 0);
    CHECK(mpu6500_raw_to_dps10(1640) == 1000);
    CHECK(mpu6500_raw_to_dps10(-1640) == -1000);
    CHECK(mpu6500_raw_to_dps10(0) == 0);

    static const uint8_t ids[3] = { 0x70u, 0x71u, 0x73u };
    for (uint32_t i = 0u; i < 3u; i++) {
        sim_reset();
        sim_mpu_set_id(ids[i]);
        CHECK(mpu6500_init(&d) == HAL_OK);
        CHECK(d.chip_id == ids[i]);
        CHECK(sim_mpu_i2c_disabled() == 1);
    }

    sim_mpu_set_raw(2048, -2048, 32767, 0, 1640, -1640, 32767);
    CHECK(mpu6500_read_sample(&d, &s) == HAL_OK);
    CHECK(s.accel_mg[0] == 1000);
    CHECK(s.accel_mg[1] == -1000);
    CHECK(s.gyro_dps10[0] == 1000);
    CHECK(s.gyro_dps10[1] == -1000);
    CHECK(s.temp_c100 == 2100);
    CHECK((s.flags & MPU6500_FLAG_ACCEL_SAT) != 0u);
    CHECK((s.flags & MPU6500_FLAG_GYRO_SAT) != 0u);

    sim_mpu_present(0);
    CHECK(mpu6500_init(&d) == HAL_ERR_DEVICE);
}

/* 3. 7Semi LIS3DH ID, 0x17 I2C lockout + trim preservation, 12 mg/digit HR scaling */
static void test_lis3dh(void)
{
    lis3dh_dev_t d;
    lis3dh_sample_t s;
    CHECK(lis3dh_raw16_to_mg((uint16_t)(83 << 4)) == 996);
    CHECK(lis3dh_raw16_to_mg((uint16_t)((uint16_t)(-83) << 4)) == -996);
    CHECK(lis3dh_raw16_to_mg(0u) == 0);

    sim_reset();
    CHECK(lis3dh_init(&d) == HAL_OK);
    CHECK(d.chip_id == 0x33u);
    CHECK(sim_lis_reg17() == 0x84u);     /* bit 7 set + factory trim 0x04 preserved */

    sim_lis_set_raw12(83, -83, 2047);
    CHECK(lis3dh_read_sample(&d, &s) == HAL_OK);
    CHECK(s.mg[0] == 996);
    CHECK(s.mg[1] == -996);
    CHECK((s.flags & LIS3DH_FLAG_SATURATED) != 0u);

    sim_lis_set_raw12(10, -20, 83);
    CHECK(lis3dh_read_sample(&d, &s) == HAL_OK);
    CHECK(s.mg[0] == 120);
    CHECK(s.mg[1] == -240);
    CHECK((s.flags & LIS3DH_FLAG_SATURATED) == 0u);

    sim_lis_present(0);
    CHECK(lis3dh_init(&d) == HAL_ERR_DEVICE);
}

/* 4. ADXL345 primary SPI0 GP8 and automatic I2C0 @ 0x53 fallback */
static void test_adxl345(void)
{
    adxl345_dev_t d;
    adxl345_sample_t s;
    CHECK(adxl345_raw_to_mg(256) == 1000);
    CHECK(adxl345_raw_to_mg(-256) == -1000);
    CHECK(adxl345_raw_to_mg(0) == 0);

    sim_reset();
    sim_adxl_set_raw(256, -256, 4095);
    CHECK(adxl345_init(&d) == HAL_OK);
    CHECK(d.on_i2c == 0u);
    CHECK(adxl345_read_sample(&d, &s) == HAL_OK);
    CHECK(s.mg[0] == 1000);
    CHECK(s.mg[1] == -1000);
    CHECK((s.flags & ADXL345_FLAG_SATURATED) != 0u);

    sim_reset();
    sim_adxl_use_i2c(1);
    sim_adxl_set_raw(128, -128, 256);
    CHECK(adxl345_init(&d) == HAL_OK);
    CHECK(d.on_i2c == 1u);
    CHECK(adxl345_read_sample(&d, &s) == HAL_OK);
    CHECK(s.mg[0] == 500);
    CHECK(s.mg[1] == -500);
    CHECK(s.mg[2] == 1000);
    CHECK((s.flags & ADXL345_FLAG_SATURATED) == 0u);

    sim_adxl_present(0);
    CHECK(adxl345_init(&d) == HAL_ERR_DEVICE);
}

/* 5. MMC56x3 I2C0 @ 0x30 20-bit null-field centering & mG scaling */
static void test_mmc56x3(void)
{
    mmc56x3_dev_t d;
    mmc56x3_sample_t s;
    CHECK(mmc56x3_raw20_to_mgauss(524288u) == 0);
    CHECK(mmc56x3_raw20_to_mgauss(524288u + 16000u) == 1000);
    CHECK(mmc56x3_raw20_to_mgauss(524288u - 16000u) == -1000);
    CHECK(mmc56x3_raw20_to_mgauss(524288u + 480000u) == 30000);
    CHECK(mmc56x3_raw20_to_mgauss(524288u - 480000u) == -30000);

    sim_reset();
    sim_mmc_set_mgauss(250, -500, 1000);
    CHECK(mmc56x3_init(&d) == HAL_OK);
    CHECK(d.product_id == 0x10u);
    CHECK(mmc56x3_read_sample(&d, &s) == HAL_OK);
    CHECK(s.mgauss[0] == 250);
    CHECK(s.mgauss[1] == -500);
    CHECK(s.mgauss[2] == 1000);

    sim_mmc_present(0);
    CHECK(mmc56x3_init(&d) == HAL_ERR_DEVICE);
}

/* 6. 7Semi W25Qxx NOR flash JEDEC sizing, binary search, async CRC-16 log/dump/erase */
static void test_w25q_flash_log(void)
{
    w25q_dev_t w;
    sim_reset();
    sim_flash_prefill_pages(3u);
    CHECK(w25q_init(&w) == HAL_OK);
    CHECK(w.mfg_id == 0xEFu);
    CHECK(w.capacity_bytes == SIM_FLASH_SIZE);
    CHECK(w.page_count == 256u);

    flash_log_init(&w);
    CHECK(flash_log_next_page() == 3u);

    setup_nominal_pad();
    CHECK(avionics_init() == HAL_OK);
    CHECK(avionics_flash_online());
    CHECK(avionics_flash_pages() == 0u);

    run_ticks(0u, 14u * 8u);
    CHECK(avionics_flash_pages() == 2u);

    sim_uart_clear();
    sim_uart_inject_rx("#INFO\n");
    avionics_step_io();
    CHECK(strstr(sim_uart_buf(), "# flash mfg=0xEF") != NULL);
    CHECK(strstr(sim_uart_buf(), "used_pages=2") != NULL);

    sim_uart_clear();
    sim_uart_inject_rx("#DUMP\n");
    run_ticks(14u * 8u, 10u * 8u);
    CHECK(strstr(sim_uart_buf(), "# dump_begin pages=2") != NULL);
    CHECK(strstr(sim_uart_buf(), "#D,") != NULL);
    CHECK(strstr(sim_uart_buf(), "# dump_end records=10 bad_crc=0") != NULL);

    sim_uart_clear();
    sim_uart_inject_rx("#ERASE\n");
    run_ticks(24u * 8u, 10u * 8u);
    CHECK(strstr(sim_uart_buf(), "# erase_begin sectors=1") != NULL);
    CHECK(strstr(sim_uart_buf(), "# erase_done sectors=1") != NULL);
    CHECK(avionics_flash_pages() == 0u);
    CHECK(sim_flash_raw_mem()[0] == 0xFFu);
}

/* 7. Primary IMU failover (MPU -> LIS -> ADXL) & 1 Hz hot-plug recovery */
static void test_failover_hotplug(void)
{
    telem_sample_t s;

    /* MPU offline -> LIS3DH becomes primary accelerometer */
    setup_nominal_pad();
    sim_mpu_present(0);
    sim_mmc_present(0);
    sim_lis_set_raw12(5, -5, 100);       /* 60, -60, 1200 mg */
    CHECK(avionics_init() != HAL_OK);
    CHECK(!avionics_mpu_online() && avionics_lis_online() && avionics_adxl_online());
    run_ticks(0u, 16u);
    int saw_lis_primary = 0;
    while (telem_ring_pop(avionics_ring(), &s)) {
        if (s.az_mg == 1200 && s.ax_mg == 60) { saw_lis_primary = 1; }
    }
    CHECK(saw_lis_primary);

    /* Hot-plug MPU and MMC56x3 mid-run -> 1 Hz (50 frames) auto-reprobe recovers both */
    sim_uart_clear();
    sim_mpu_present(1);
    sim_mmc_present(1);
    sim_mpu_set_raw(0, 0, 2048, 0, 0, 0, 0);
    run_ticks(16u, 60u * 8u);
    CHECK(avionics_mpu_online());
    CHECK(avionics_mmc_online());
    CHECK(strstr(sim_uart_buf(), "# boot host") != NULL);

    /* Both MPU & LIS offline -> ADXL345 becomes primary accelerometer */
    setup_nominal_pad();
    sim_mpu_present(0);
    sim_lis_present(0);
    sim_adxl_set_raw(64, -64, 384);      /* 250, -250, 1500 mg */
    CHECK(avionics_init() != HAL_OK);
    CHECK(!avionics_mpu_online() && !avionics_lis_online() && avionics_adxl_online());
    run_ticks(0u, 16u);
    int saw_adxl_primary = 0;
    while (telem_ring_pop(avionics_ring(), &s)) {
        if (s.az_mg == 1500 && s.ax_mg == 250) { saw_adxl_primary = 1; }
    }
    CHECK(saw_adxl_primary);
}

/* 8. #STATUS and #SELFTEST live commands (including ADXL I2C reporting & instant reprobe) */
static void test_selftest_cmds(void)
{
    setup_nominal_pad();
    sim_adxl_use_i2c(1);
    sim_mmc_present(0);                  /* absent at boot */
    CHECK(avionics_init() != HAL_OK);
    CHECK(!avionics_mmc_online());

    /* #STATUS replays boot banner */
    sim_uart_clear();
    sim_uart_inject_rx("#STATUS\n");
    avionics_step_io();
    CHECK(strstr(sim_uart_buf(), "# boot host") != NULL);
    CHECK(strstr(sim_uart_buf(), "# adxl345(i2c) status=0 id=0xE5") != NULL);

    /* Plug in MMC56x3 and run #SELFTEST -> instant recovery without waiting 1 s */
    sim_mmc_present(1);
    sim_mmc_set_mgauss(150, -250, 350);
    sim_uart_clear();
    sim_uart_inject_rx("#SELFTEST\n");
    avionics_step_io();
    CHECK(avionics_mmc_online());
    CHECK(strstr(sim_uart_buf(), "# selftest_begin target=host") != NULL);
    CHECK(strstr(sim_uart_buf(), "# st_bmp status=0 id=0x58") != NULL);
    CHECK(strstr(sim_uart_buf(), "# st_mpu status=0 id=0x70") != NULL);
    CHECK(strstr(sim_uart_buf(), "# st_lis status=0 id=0x33") != NULL);
    CHECK(strstr(sim_uart_buf(), "# st_adxl status=0 id=0xE5 bus=i2c") != NULL);
    CHECK(strstr(sim_uart_buf(), "# st_mmc status=0 id=0x10 mx=150 my=-250 mz=350") != NULL);
    CHECK(strstr(sim_uart_buf(), "# st_flash status=0 jedec=0xEF4010") != NULL);
    CHECK(strstr(sim_uart_buf(), "# selftest_end ok=6 total=6") != NULL);
}

/* 9. Closed-loop 400 Hz synthetic rocket flight (pad -> 6g boost -> sat -> apogee -> flash CRC) */
static void test_flight_sim(void)
{
    setup_nominal_pad();
    CHECK(avionics_init() == HAL_OK);

    /* Phase 1: Pad idle (640 ticks = 1.6 s) -> P0 locks, alt == 0 */
    run_ticks(0u, 640u);
    CHECK(avionics_p0_locked());

    /* Phase 2: 6g Boost (160 ticks = 0.4 s) with 180 deg/s roll and dropping pressure */
    sim_mpu_set_raw(16, -24, 12288, 0, 0, 0, 2952);  /* +6000 mg, gz = 1800 (180.0 dps) */
    sim_lis_set_raw12(1, -2, 500);                   /* +6000 mg */
    sim_adxl_set_raw(2, -3, 1536);                   /* +6000 mg */
    uint32_t tick = 640u;
    for (uint32_t k = 0u; k < 20u; k++) {
        sim_bmp_set_adc(415148 + (int32_t)((k + 1u) * 800u), 519888);
        run_ticks(tick, 8u);
        tick += 8u;
    }

    /* Phase 3: Single-tick +16g saturation spike + LIS3DH divergence check */
    sim_mpu_set_raw(16, -24, 32767, 0, 0, 0, 2952);
    run_ticks(tick, 1u);
    tick += 1u;
    sim_mpu_set_raw(16, -24, 2048, 0, 0, 0, 0);
    sim_lis_set_raw12(1, -2, 200);                   /* 2400 mg vs 1000 mg -> mismatch */
    sim_adxl_set_raw(2, -3, 256);
    sim_bmp_set_adc(415148 + 30000, 519888);         /* high apogee altitude */
    run_ticks(tick, 23u);
    tick += 23u;

    telem_sample_t s;
    int saw_6g_boost = 0, saw_roll = 0, saw_sat = 0, saw_mismatch = 0, max_alt_cm = 0;
    while (telem_ring_pop(avionics_ring(), &s)) {
        if (s.az_mg == 6000 && s.lis_mg[2] == 6000 && s.adxl_mg[2] == 6000 &&
            (s.flags & TELEM_FLAG_ACCEL_MISMATCH) == 0u) {
            saw_6g_boost = 1;
        }
        if (s.gz_dps10 >= 1790 && s.gz_dps10 <= 1810) { saw_roll = 1; }
        if ((s.flags & TELEM_FLAG_IMU_SAT) != 0u) { saw_sat = 1; }
        if ((s.flags & TELEM_FLAG_ACCEL_MISMATCH) != 0u) { saw_mismatch = 1; }
        if (s.rel_alt_cm > max_alt_cm) { max_alt_cm = s.rel_alt_cm; }
    }
    CHECK(saw_6g_boost);
    CHECK(saw_roll);
    CHECK(saw_sat);
    CHECK(saw_mismatch);
    CHECK(max_alt_cm > 10000);                       /* > 100 m simulated climb */
    CHECK(avionics_flash_pages() >= 18u);

    int16_t a200[3];
    CHECK(avionics_get_accel_200hz(a200) == 1);

    /* Verify all logged flash pages pass CRC-16 via #DUMP */
    sim_uart_clear();
    sim_uart_inject_rx("#DUMP\n");
    run_ticks(tick, 40u * 8u);
    CHECK(strstr(sim_uart_buf(), "# dump_begin") != NULL);
    CHECK(strstr(sim_uart_buf(), "bad_crc=0") != NULL);

    /* Exact 18-column CSV formatting check */
    char line[192];
    telem_sample_t t;
    memset(&t, 0, sizeof t);
    t.t_us = 123456u;
    t.ax_mg = 1; t.ay_mg = -2; t.az_mg = 1000; t.peak_az_mg = 1500;
    t.gx_dps10 = 10; t.gy_dps10 = -20; t.gz_dps10 = 30;
    t.lis_mg[2] = 996; t.adxl_mg[2] = 1004;
    t.mag_mgauss[0] = 210; t.mag_mgauss[1] = -140; t.mag_mgauss[2] = 415;
    t.press_pa = 100653u; t.temp_c100 = 2508; t.rel_alt_cm = -42;
    t.flash_pages = 7u; t.flags = 127u;
    size_t len = telem_format_csv(&t, line, sizeof line);
    CHECK(len > 0u);
    line[len] = '\0';
    CHECK(strcmp(line, "123456,1,-2,1000,1500,10,-20,30,996,1004,210,-140,415,100653,2508,-42,7,127\r\n") == 0);
}

/* 10. All 6 devices absent: graceful boot, 2 Hz # diag, zero crash/hang */
static void test_missing_faults(void)
{
    sim_reset();
    sim_bmp_present(0);
    sim_mpu_present(0);
    sim_lis_present(0);
    sim_adxl_present(0);
    sim_mmc_present(0);
    sim_flash_present(0);
    CHECK(avionics_init() != HAL_OK);
    CHECK(!avionics_bmp_online() && !avionics_mpu_online() && !avionics_lis_online() &&
          !avionics_adxl_online() && !avionics_mmc_online() && !avionics_flash_online());
    CHECK(strstr(sim_uart_buf(), "# bmp280 status=") != NULL);
    run_ticks(0u, 100u * 8u);
    CHECK(strstr(sim_uart_buf(), "# diag host") != NULL);
}

typedef struct {
    const char *name;
    const char *desc;
    void (*fn)(void);
} test_suite_t;

int main(int argc, char **argv)
{
    static const test_suite_t suites[] = {
        { "bmp280",          "Bosch comp, BME280 0x60, stale/skip, SPL06 diag",     test_bmp280 },
        { "mpu6500",         "0x70/71/73 IDs, I2C_IF_DIS, +/-16g & +/-2000dps",     test_mpu6500 },
        { "lis3dh",          "0x33 ID, 0x17 I2C off + trim, 12 mg/LSB HR, sat",     test_lis3dh },
        { "adxl345",         "SPI0 GP8 & automatic I2C0@0x53 fallback, sat",        test_adxl345 },
        { "mmc56x3",         "I2C0@0x30 0x10 ID, 20-bit null & +/-30G mG scale",    test_mmc56x3 },
        { "w25q_flash_log",  "JEDEC size, binary search, async CRC-16 dump/erase",  test_w25q_flash_log },
        { "failover_hotplug","Primary IMU failover & 1 Hz hot-plug auto-recovery",  test_failover_hotplug },
        { "selftest_cmds",   "#STATUS replay & #SELFTEST live 6-device report",     test_selftest_cmds },
        { "flight_sim",      "400 Hz pad -> 6g boost -> sat -> apogee -> CRC dump", test_flight_sim },
        { "missing_faults",  "All 6 absent: graceful boot & 2 Hz # diag",           test_missing_faults },
    };
    const size_t n_suites = sizeof(suites) / sizeof(suites[0]);

    if (argc > 1 && strcmp(argv[1], "--list") == 0) {
        for (size_t i = 0u; i < n_suites; i++) {
            printf("%-18s %s\n", suites[i].name, suites[i].desc);
        }
        return 0;
    }

    const char *filter = (argc > 1) ? argv[1] : NULL;
    size_t ran = 0u;
    for (size_t i = 0u; i < n_suites; i++) {
        if (filter != NULL && strstr(suites[i].name, filter) == NULL) {
            continue;
        }
        g_suite_checks = 0;
        g_suite_fail = 0;
        suites[i].fn();
        ran++;
        printf("[%s] %-16s (%2d checks) - %s\n",
               (g_suite_fail == 0) ? "PASS" : "FAIL",
               suites[i].name, g_suite_checks, suites[i].desc);
    }

    if (ran == 0u) {
        printf("No test suites matched '%s' (use --list)\n", filter);
        return 1;
    }
    printf("------------------------------------------------------------------------\n");
    if (g_total_fail == 0) {
        printf("ALL TESTS PASSED (%u suites, %d checks)\n", (unsigned)ran, g_total_checks);
        return 0;
    }
    printf("%d check(s) failed across %u suites\n", g_total_fail, (unsigned)ran);
    return 1;
}
