/* Console parser and chunked output on the host. com_uart / sys_* are stubbed below. */
#include <stdio.h>
#include <string.h>

#include "console.h"
#include "sys_fault.h"
#include "sys_time.h"
#include "test.h"

static char   g_out[2][8192];
static size_t g_out_n[2];
static size_t g_free = 4096;

size_t com_write(com_port_t p, const uint8_t *d, size_t n)
{
    if (g_out_n[p] + n < sizeof g_out[p]) { memcpy(&g_out[p][g_out_n[p]], d, n); g_out_n[p] += n; g_out[p][g_out_n[p]] = '\0'; }
    return n;
}
size_t   com_tx_free(com_port_t p) { (void)p; return g_free; }
static com_mode_t g_mode[2];
com_mode_t com_mode(com_port_t p) { return g_mode[p]; }
int con_info_line(uint32_t i, char *buf, size_t n)
{
    return (i < 5U) ? snprintf(buf, n, "info line %u .....................................................", (unsigned)i) : -1;
}
uint32_t sys_ms(void) { return 1234U; }
bool     sys_event_at(uint32_t i, sys_event_rec_t *o) { (void)i; (void)o; return false; }
uint32_t sys_fault_mask(void) { return 0U; }
uint16_t sys_fault_first(void) { return 0U; }

/* Snapshots the application would supply (app_cmd.c). */
static con_imu_t g_imu;
static con_ekf_t g_ekf;
void con_imu_snapshot(con_imu_t *s) { *s = g_imu; }
void con_ekf_snapshot(con_ekf_t *s) { *s = g_ekf; }
static con_vl_t g_vl[2];
bool con_vl_snapshot(uint32_t i, con_vl_t *s) { if (i >= 2U) { return false; } *s = g_vl[i]; return true; }

static void feed(com_port_t p, const char *s) { while (*s != '\0') { con_rx_byte(p, (uint8_t)*s++); } }
static void clear_out(void) { memset(g_out_n, 0, sizeof g_out_n); g_out[0][0] = g_out[1][0] = '\0'; }

/* Sends one line to the USB port; returns the parsed command type (CMD_NONE if rejected). */
static con_cmd_t line(const char *s)
{
    con_cmd_t c = { 0 };
    clear_out();
    feed(COM_USB, s);
    feed(COM_USB, "\r");
    if (!con_poll(&c)) { c.type = CMD_NONE; }
    return c;
}

static bool says(const char *needle) { return strstr(g_out[COM_USB], needle) != NULL; }

void t_con(void)
{
    REQ("REQ-CON-05: legacy commands keep syntax and meaning (converted to SI)");
    (void)par_init();
    con_cmd_t c;
    c = line("D1000");   CHECK(c.type == CMD_MOVE);  CHECK_NEAR(c.f[0], 1.0, 1e-6);  CHECK(says("> D1000\r\n"));
    c = line("D-500");   CHECK(c.type == CMD_MOVE);  CHECK_NEAR(c.f[0], -0.5, 1e-6);
    c = line("d300");    CHECK(c.type == CMD_MOVE);  CHECK_NEAR(c.f[0], 0.3, 1e-6);
    c = line("V300");    CHECK(c.type == CMD_SPEED); CHECK_NEAR(c.f[0], 0.3, 1e-6);
    c = line("T1000");   CHECK(c.type == CMD_RAMP);  CHECK_NEAR(c.f[0], 1.0, 1e-6); CHECK_NEAR(c.f[1], 1.0, 1e-6);
    c = line("T1000 1500"); CHECK(c.type == CMD_RAMP); CHECK_NEAR(c.f[1], 1.5, 1e-6);
    c = line("F9.8 0.1275"); CHECK(c.type == CMD_FF && c.which == 0U);
    CHECK_NEAR(c.f[0], 0.098, 1e-6); CHECK_NEAR(c.f[1], 1.275, 1e-5);
    c = line("FL4.1 0.1361"); CHECK(c.type == CMD_FF && c.which == 1U);
    c = line("FR4.1 0.1361"); CHECK(c.type == CMD_FF && c.which == 2U);
    c = line("G0.045 0.898"); CHECK(c.type == CMD_GAIN); CHECK_NEAR(c.f[0], 0.45, 1e-6); CHECK_NEAR(c.f[1], 8.98, 1e-5);
    c = line("Y3");      CHECK(c.type == CMD_SYNC);  CHECK_NEAR(c.f[0], 3.0, 1e-6);
    c = line("-100");    CHECK(c.type == CMD_DUTY);  CHECK_NEAR(c.f[0], -1.0, 1e-6);
    c = line("+50");     CHECK(c.type == CMD_DUTY);  CHECK_NEAR(c.f[0], 0.5, 1e-6);
    c = line("0");       CHECK(c.type == CMD_DUTY);  CHECK(c.f[0] == 0.0f);
    c = line("s");       CHECK(c.type == CMD_STOP);
    c = line("r");       CHECK(c.type == CMD_RESET);
    c = line("p");       CHECK(c.type == CMD_PRINT);
    c = line("a");       CHECK(c.type == CMD_AUTOPRINT);
    c = line("?");       CHECK(c.type == CMD_HELP);
    c = line("k");       CHECK(c.type == CMD_PARAMS);

    REQ("spec 9: new commands");
    c = line("STOP");    CHECK(c.type == CMD_STOP);
    c = line("CLEAR");   CHECK(c.type == CMD_CLEAR);
    c = line("W90");     CHECK(c.type == CMD_TURN);  CHECK_NEAR(c.f[0], 1.5707963, 1e-5);
    c = line("PWM 50 -50"); CHECK(c.type == CMD_PWM); CHECK_NEAR(c.f[0], 0.5, 1e-6); CHECK_NEAR(c.f[1], -0.5, 1e-6);
    c = line("MODE IDLE");  CHECK(c.type == CMD_MODE && c.which == 0U);
    c = line("MODE BENCH"); CHECK(c.type == CMD_MODE && c.which == 1U);
    c = line("MODE MANUAL"); CHECK(c.type == CMD_MODE && c.which == 2U);          /* D-87 */
    c = line("MODE AUTO");  CHECK(c.type == CMD_MODE && c.which == 3U);
    c = line("RUN");        CHECK(c.type == CMD_MODE && c.which == 3U);
    c = line("M 100 350");  CHECK(c.type == CMD_DRIVE);                          /* mm/s, mrad/s -> SI */
    CHECK_NEAR(c.f[0], 0.1, 1e-6); CHECK_NEAR(c.f[1], 0.35, 1e-6);
    c = line("M -250 -1500"); CHECK(c.type == CMD_DRIVE && c.f[0] < -0.249f && c.f[1] < -1.499f);
    c = line("M 0 0");      CHECK(c.type == CMD_DRIVE && c.f[0] == 0.0f && c.f[1] == 0.0f);
    c = line("M 100");      CHECK(c.type == CMD_NONE);                           /* syntax: both numbers */
    c = line("M");          CHECK(c.type == CMD_NONE);
    c = line("M 601 0");    CHECK(c.type == CMD_NONE);                           /* range */
    c = line("M 0 3001");   CHECK(c.type == CMD_NONE);
    c = line("S");       CHECK(c.type == CMD_STATUS);
    c = line("I");       CHECK(c.type == CMD_INFO);
    c = line("L");       CHECK(c.type == CMD_DUMP);
    c = line("EV");      CHECK(c.type == CMD_EVLOG);
    c = line("FAULTS");  CHECK(c.type == CMD_FAULTS);
    c = line("FAULTINJ 4"); CHECK(c.type == CMD_FAULTINJ); CHECK(c.f[0] == 4.0f);
    c = line("P113=3.5");   CHECK(c.type == CMD_PSET && c.par->id == 113U); CHECK_NEAR(c.f[0], 3.5, 1e-6);
    c = line("Pwhl_kp_x=3"); CHECK(c.type == CMD_PSET && c.par->id == 113U);
    c = line("P113?");      CHECK(c.type == CMD_PGET && c.par->id == 113U);
    c = line("Pwhl_kp_x?"); CHECK(c.type == CMD_PGET);

    REQ("spec 9: IMU and EKF print SI values in legacy units (deg, deg/s, mm)");
    c = line("IMU");     CHECK(c.type == CMD_IMU);
    c = line("EKF");     CHECK(c.type == CMD_EKF);
    c = line("VL");      CHECK(c.type == CMD_VL);
    c = line("LATCAL");  CHECK(c.type == CMD_LATCAL);
    c = line("VLS");     CHECK(c.type == CMD_VLS && c.txt[0] == '\0');
    c = line("VLS d15"); CHECK(c.type == CMD_VLS && strcmp(c.txt, "d15") == 0);
    c = line("VLS a b"); CHECK(c.type == CMD_NONE);
    c = line("VLS 12345678901234567"); CHECK(c.type == CMD_NONE);
    clear_out();
    con_print_vls(COM_USB, 123456U, 7U, 0.2704f, 0U, 1234.4f, 56.0f, 0.06998f, "PATH");
    CHECK(says("VLS 123456 7 270 0 1234 56 700 PATH"));
    con_print_latcal(COM_USB, 0.2705f, 50U, 15.05f * DEG2RAD_F, 0.262f, -0.2f * DEG2RAD_F);
    CHECK(says("LATCAL S2 r 270.5 mm n 50 tilt 15.05 deg (lat_tilt 15.01, roll -0.20)"));
    con_print_latcal(COM_USB, NAN, 0U, NAN, 0.262f, 0.0f);
    CHECK(says("LATCAL S2: no valid sample (n 0)"));
    g_vl[0] = (con_vl_t){ .name = "G1", .cls = "", .state = (int)ST_NODEV };
    g_vl[1] = (con_vl_t){ .name = "S2", .cls = "PATH", .state = 0, .range_m = 0.2154f, .signal_kcps = 1234.0f,
                          .ambient_kcps = 56.0f, .age_s = 0.012f, .status = 0U, .seen = true };
    clear_out();
    con_job(COM_USB, CON_JOB_VL);
    for (int i = 0; i < 4; i++) { (void)con_poll(&c); }
    CHECK(says("G1 absent"));
    CHECK(says("S2 215 mm st 0 sig 1234 amb 56 age 12 ms PATH"));
    c = line("IMUS");    CHECK(c.type == CMD_IMUS);
    clear_out();
    { const float w[3] = { 0.001f, -0.0423f, 0.5f * DEG2RAD_F };
      con_print_imus(COM_USB, 4000000001U, 123456U, w, 31.247f); }
    CHECK(says("IMUS 4000000001 123456 57 -2424 500 3125"));   /* H7 stream: mdps, 0.01 C */
    g_imu = (con_imu_t){ .present = true, .alive = true, .w_radps = { 0.0f, 0.0f, 0.5f * DEG2RAD_F },
                         .temp_c = 31.24f, .roll_rad = 1.0f * DEG2RAD_F, .pitch_rad = -2.0f * DEG2RAD_F,
                         .bg_radps = 0.02f * DEG2RAD_F, .n_samples = 99U, .n_drop = 1U, .n_glitch = 2U, .n_temp_rej = 3U, .spi_div = 16U };
    clear_out();
    con_job(COM_USB, CON_JOB_IMU);
    for (int i = 0; i < 4; i++) { (void)con_poll(&c); }
    CHECK(says("IMU alive  w 0.00 0.00 0.50 deg/s  T 31.2"));
    CHECK(says("roll 1.00 pitch -2.00 deg  bg 0.020 deg/s  n 99 drop 1 sat 0 glitch 2/3 spi 16"));
    g_imu.present = false;
    clear_out();
    con_job(COM_USB, CON_JOB_IMU);
    for (int i = 0; i < 4; i++) { (void)con_poll(&c); }
    CHECK(says("IMU absent"));
    g_ekf = (con_ekf_t){ .x_m = 1.2345f, .y_m = -0.5f, .th_rad = 90.0f * DEG2RAD_F, .s = 1.0003f,
                         .sig_x_m = 0.002f, .still = true, .n_acc = { 12U }, .nis_mean = { 1.02f } };
    clear_out();
    con_job(COM_USB, CON_JOB_EKF);
    for (int i = 0; i < 8; i++) { (void)con_poll(&c); }
    CHECK(says("EKF x 1234.5 y -500.0 mm th 90.00 deg bg 0.000 deg/s s 1.0003 STILL"));
    CHECK(says("sigma x 2.0 y 0.0 mm"));
    CHECK(says("ZUPT acc 12 rej 0 nis 1.02") && says("point acc 0 rej 0 nis 0.00"));
    clear_out();
    con_print_pose(COM_USB, 123456U);
    CHECK(says("POSE t 123456 x 1235 y -500 th 90.00"));                  /* D-92, autoprint */
    clear_out();
    con_print_vl(COM_USB);
    CHECK(says("VL S2 215/0 PATH") && !says("G1"));                      /* D-99: absent sensors left out */
    g_vl[1].seen = false;
    clear_out();
    con_print_vl(COM_USB);
    CHECK(says("VL S2 -"));
    g_vl[1].seen = true;

    REQ("REQ-CON-04: unknown, range and syntax errors");
    c = line("IMUX");    CHECK(c.type == CMD_NONE && says("ERR unknown, ? for help"));
    c = line("x1");      CHECK(c.type == CMD_NONE && says("ERR unknown"));
    c = line("D3");      CHECK(c.type == CMD_NONE && says("ERR range 5..20000"));
    c = line("D20001");  CHECK(c.type == CMD_NONE && says("ERR range"));
    c = line("Dabc");    CHECK(c.type == CMD_NONE && says("ERR syntax"));
    c = line("V500");    CHECK(c.type == CMD_NONE && says("ERR range 20..450"));
    c = line("T50");     CHECK(c.type == CMD_NONE && says("ERR range 100..5000"));
    c = line("101");     CHECK(c.type == CMD_NONE && says("ERR range -100..100"));
    c = line("PWM 200 0"); CHECK(c.type == CMD_NONE && says("ERR range"));
    c = line("P999=1");  CHECK(c.type == CMD_NONE && says("ERR unknown parameter"));
    c = line("FAULTINJ 99"); CHECK(c.type == CMD_NONE && says("ERR range"));
    c = line("MODE FOO"); CHECK(c.type == CMD_NONE && says("ERR syntax"));

    REQ("REQ-CON-02: each port has its own line buffer");
    clear_out();
    feed(COM_USB, "D10");                       /* unfinished on USB ... */
    feed(COM_RADIO, "s\r");                     /* ... complete on the radio */
    CHECK(con_poll(&c) && c.type == CMD_STOP && c.port == COM_RADIO);
    feed(COM_USB, "00\r");
    CHECK(con_poll(&c) && c.type == CMD_MOVE && c.port == COM_USB);
    CHECK_NEAR(c.f[0], 1.0, 1e-6);                /* "D10" + "00" = D1000 */

    REQ("REQ-CON-02: two lines in one burst (before con_poll) both run, in order");
    clear_out();
    feed(COM_USB, "STOP\r\nD1000\r\n");
    CHECK(con_poll(&c) && c.type == CMD_STOP);
    CHECK(con_poll(&c) && c.type == CMD_MOVE);
    CHECK_NEAR(c.f[0], 1.0, 1e-6);

    REQ("line length limit 48: the rest is dropped, the line still runs");
    c = line("D1000                                                  junk");
    CHECK(c.type == CMD_MOVE);

    REQ("REQ-CON-03: every byte is a sign of life");
    feed(COM_RADIO, "x");
    CHECK(con_last_rx_ms(COM_RADIO) == 1234U);

    REQ("REQ-CON-01: long output in chunks of <= 200 bytes per pass");
    clear_out();
    con_job(COM_USB, CON_JOB_DUMP);
    size_t total = 0, passes = 0, worst = 0;
    while (passes < 200) {
        const size_t before = g_out_n[COM_USB];
        (void)con_poll(&c);
        const size_t n = g_out_n[COM_USB] - before;
        if (n == 0) { break; }
        total += n; passes++;
        if (n > worst) { worst = n; }
    }
    CHECK(worst <= 200U + 96U);                 /* budget is checked per line: last line may cross it */
    CHECK(passes > 1U);
    size_t lines = 0;
    for (const char *s = g_out[COM_USB]; (s = strstr(s, "#define PAR_")) != NULL; s++) { lines++; }
    CHECK(lines == par_count());
    (void)total;

    REQ("a full TX buffer postpones the job instead of dropping lines");
    clear_out();
    g_free = 10;
    con_job(COM_USB, CON_JOB_HELP);
    (void)con_poll(&c);
    CHECK(g_out_n[COM_USB] == 0U);
    g_free = 4096;
    for (int i = 0; i < 5; i++) { (void)con_poll(&c); }
    CHECK(says("D<mm> drive") && says("MODE IDLE|BENCH"));

    REQ("REQ-CON-01: I is a chunked job, so it fits a small radio buffer");
    clear_out();
    con_job(COM_RADIO, CON_JOB_INFO);
    size_t worst_i = 0, passes_i = 0;
    while (passes_i < 20) {
        const size_t before = g_out_n[COM_RADIO];
        (void)con_poll(&c);
        const size_t n = g_out_n[COM_RADIO] - before;
        if (n == 0) { break; }
        passes_i++;
        if (n > worst_i) { worst_i = n; }
    }
    CHECK(passes_i > 1U);                       /* 5 lines > 200 bytes: more than one pass */
    CHECK(worst_i <= 200U + 96U);
    for (unsigned k = 0; k < 5; k++) {
        char key[16];
        snprintf(key, sizeof key, "info line %u", k);
        CHECK(strstr(g_out[COM_RADIO], key) != NULL);
    }

    REQ("REQ-COM-06, §9: BIN switches the port; CAP <set> <decim> <s> with range checks");
    c = line("BIN");          CHECK(c.type == CMD_BIN && c.port == COM_USB);
    c = line("CAP 1 2 30");   CHECK(c.type == CMD_CAP && c.which == 1U); CHECK_NEAR(c.f[0], 2.0, 0); CHECK_NEAR(c.f[1], 30.0, 0);
    c = line("CAP 4 1 1");    CHECK(c.type == CMD_NONE && says("ERR range 0..3"));
    c = line("CAP 0 0 1");    CHECK(c.type == CMD_NONE && says("ERR range 1..255"));
    c = line("CAP 0 1");      CHECK(c.type == CMD_NONE && says("ERR syntax"));
    c = line("BINX");         CHECK(c.type == CMD_NONE);

    REQ("REQ-COM-06: no text goes to a port in BINARY mode");
    clear_out();
    g_mode[COM_RADIO] = COM_BINARY;
    con_printf(COM_RADIO, "FAULT\r\n");
    con_printf(COM_USB, "x\r\n");
    CHECK(g_out_n[COM_RADIO] == 0U && g_out_n[COM_USB] == 3U);
    g_mode[COM_RADIO] = COM_TEXT;
}
