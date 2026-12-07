#include <stdio.h>
#include <string.h>
#include "core/app.h"
#include "core/ringbuf.h"
#include "core/telemetry.h"
#include "drivers/adxl345.h"
#include "drivers/bmp280.h"
#include "hal_sim.h"

static int g_fail;
#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); g_fail++; } \
} while (0)

/* Bosch BMP280 datasheet example calibration (section 3.12) */
static void put16(uint8_t *p, int32_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF); }
static void load_bosch_cal(void)
{
    uint8_t c[24];
    put16(&c[0], 27504);  put16(&c[2], 26435);  put16(&c[4], -1000);
    put16(&c[6], 36477);  put16(&c[8], -10685); put16(&c[10], 3024);
    put16(&c[12], 2855);  put16(&c[14], 140);   put16(&c[16], -7);
    put16(&c[18], 15500); put16(&c[20], -14600); put16(&c[22], 6000);
    sim_bmp_set_calib(c);
}

static void test_bmp_compensation(void)
{
    sim_reset();
    load_bosch_cal();
    sim_bmp_set_adc(415148, 519888);
    bmp280_dev_t d;
    bmp280_sample_t s;
    CHECK(bmp280_init(&d) == HAL_OK);
    CHECK(bmp280_read_sample(&d, &s) == HAL_OK);
    CHECK(s.temp_c100 == 2508);
    CHECK(s.press_pa == 100653u);
    CHECK(d.chip_id == 0x58u);
}

static void test_bmp_ids(void)
{
    bmp280_dev_t d;
    sim_reset(); load_bosch_cal();
    sim_bmp_set_id(0x60);
    CHECK(bmp280_init(&d) == HAL_OK);
    CHECK(d.chip_id == 0x60u);

    sim_reset(); load_bosch_cal();
    sim_bmp_set_id(0x10);
    sim_bmp_set_spl06_id(0x10);
    CHECK(bmp280_init(&d) == HAL_ERR_DEVICE);
    CHECK(d.diag_spl06_id == 0x10u);

    sim_reset(); load_bosch_cal();
    sim_bmp_present(0);
    CHECK(bmp280_init(&d) != HAL_OK);
}

static void test_adxl(void)
{
    adxl345_dev_t d;
    adxl345_sample_t s;
    CHECK(adxl345_raw_to_mg(256) == 1000);
    CHECK(adxl345_raw_to_mg(-256) == -1000);
    CHECK(adxl345_raw_to_mg(0) == 0);

    sim_reset();
    sim_adxl_set_raw(256, -256, 4095);
    CHECK(adxl345_init(&d) == HAL_OK);
    CHECK(adxl345_read_sample(&d, &s) == HAL_OK);
    CHECK(s.mg[0] == 1000);
    CHECK(s.mg[1] == -1000);
    CHECK((s.flags & ADXL345_FLAG_SATURATED) != 0u);

    sim_adxl_set_raw(1, 2, 3);
    CHECK(adxl345_read_sample(&d, &s) == HAL_OK);
    CHECK((s.flags & ADXL345_FLAG_SATURATED) == 0u);

    sim_adxl_present(0);
    CHECK(adxl345_init(&d) == HAL_ERR_DEVICE);
}

static void run_ticks(uint32_t first, uint32_t count)
{
    for (uint32_t tick = first; tick < first + count; tick++) {
        sim_advance_us(2500u);
        avionics_step_io();
        avionics_step_imu_400hz();
        if ((tick & 7u) == 0u) { avionics_step_baro_50hz(); }
        if ((tick & 7u) == 4u) { avionics_step_telem_50hz(); }
    }
}

static void test_full_run(void)
{
    sim_reset();
    load_bosch_cal();
    sim_bmp_set_adc(415148, 519888);
    sim_adxl_set_raw(2, -3, 256);

    CHECK(avionics_init() == HAL_OK);
    CHECK(avionics_bmp_online() && avionics_adxl_online());
    CHECK(strstr(sim_uart_buf(), "# boot host") != NULL);
    CHECK(strstr(sim_uart_buf(), "id=0x58") != NULL);
    CHECK(strstr(sim_uart_buf(), "id=0xE5") != NULL);

    run_ticks(0u, 592u);                 /* 0..591 */
    CHECK(avionics_p0_locked());

    /* One-sample impulse inside a window: 8*74 = 592 would start the next; use tick 597 */
    sim_adxl_set_raw(2, -3, 1024);
    run_ticks(592u, 1u);                 /* tick 592 only */
    sim_adxl_set_raw(2, -3, 256);
    run_ticks(593u, 207u);               /* up to tick 799 */

    CHECK(avionics_telem_frames() == 100u);

    telem_ring_t *r = avionics_ring();
    telem_sample_t s;
    int saw_peak = 0, saw_avg = 0;
    uint32_t n = 0u;
    telem_sample_t last;
    memset(&last, 0, sizeof last);
    while (telem_ring_pop(r, &s)) {
        n++;
        if (s.peak_az_mg == 4000) { saw_peak = 1; if (s.az_mg == 1375) { saw_avg = 1; } }
        last = s;
    }
    CHECK(n == 100u);
    CHECK(saw_peak);
    CHECK(saw_avg);
    CHECK((last.flags & TELEM_FLAG_P0_LOCKED) != 0u);
    CHECK((last.flags & TELEM_FLAG_BARO_OK) != 0u);
    CHECK((last.flags & TELEM_FLAG_IMU_OK) != 0u);
    CHECK(last.rel_alt_cm == 0);
    CHECK(last.temp_c100 == 2508);
    CHECK(last.press_pa == 100653u);

    int16_t a200[3];
    CHECK(avionics_get_accel_200hz(a200) == 1);
    CHECK(a200[2] == 1000);

    /* Pressure drops (higher adc_p) -> positive altitude */
    sim_bmp_set_adc(415148 + 3000, 519888);
    run_ticks(800u, 16u);
    CHECK(avionics_ring()->head > 100u);
    int popped_pos = 0;
    while (telem_ring_pop(avionics_ring(), &s)) {
        if (s.rel_alt_cm > 0) { popped_pos = 1; }
    }
    CHECK(popped_pos);

    /* CSV formatter, exact output */
    char line[128];
    telem_sample_t t = { 123456u, 1, -2, 1000, 1500, 100653u, 2508, -42, 5u };
    size_t len = telem_format_csv(&t, line, sizeof line);
    CHECK(len > 0u);
    line[len] = '\0';
    CHECK(strcmp(line, "123456,1,-2,1000,1500,100653,2508,-42,5\r\n") == 0);
}

static void test_missing_sensors(void)
{
    sim_reset();
    sim_bmp_present(0);
    sim_adxl_present(0);
    CHECK(avionics_init() != HAL_OK);
    CHECK(!avionics_bmp_online() && !avionics_adxl_online());
    CHECK(strstr(sim_uart_buf(), "# bmp280 status=") != NULL);
    run_ticks(0u, 40u);                  /* must not hang or crash */
}

int main(void)
{
    test_bmp_compensation();
    test_bmp_ids();
    test_adxl();
    test_full_run();
    test_missing_sensors();
    if (g_fail == 0) {
        printf("ALL TESTS PASSED\n");
        return 0;
    }
    printf("%d check(s) failed\n", g_fail);
    return 1;
}
