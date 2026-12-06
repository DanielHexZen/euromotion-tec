/* app.c — spec §5.4, §5.8, §7.26 (REQ-EXE-14, REQ-FLT-03, REQ-APP-01). msn owns the mode (D-87):
 * S_CTRL runs ekf -> edge updates -> gnd_step -> fwd_step -> msn_step -> drv_step (§5.3). */
#include "app.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_config.h"
#include "app_priv.h"
#include "bat.h"
#include "enc.h"
#if FEAT_IMU
#include "imu.h"
#endif
#if FEAT_VL
#include "vl.h"
#endif
#include "mot.h"
#include "par.h"
#include "sys_fault.h"
#include "sys_irq.h"
#include "sys_sched.h"
#include "sys_time.h"
#include "tlm.h"

#if __has_include("build_info.h")
#include "build_info.h"
#endif
#ifndef BUILD_GIT
#define BUILD_GIT "nogit"
#endif

#define CLOCK_CHECK_MS     100U
#define CLOCK_CHECK_TOL_US 100U      /* §5.8 step 6 */
#define FAULT_STOP_MAX_MS  1500U     /* give the drive this long to reach rest before EN goes low */
#define REST_V_MPS         0.010f
#define TICK_HZ_TOL_X10    10U       /* 0.1 % of 1000.0 Hz, REQ-SCH-02 */
#define LED_FAULT_DIV      1U
#define LED_IDLE_DIV       5U
#define TURN_TOL_RAD       (1.0f * DEG2RAD_F)   /* W: residual not corrected any more; >= drive resolution:
                                                  * drv_pos_tol 2 mm on half the wheelbase = 1.05 deg (D-68) */
#define TURN_FIX_MAX       2U                   /* W: correction turns after the encoder turn  [DECIDE] */
#define TURN_FIX_T_ACC_S   0.3f                 /* W: ramp of a correction turn; the main turn uses drv_t_acc (D-68) */
#define STACK_PAINT        0xC5C5C5C5UL
#define STACK_MARGIN_W     32U                  /* words below the SP at paint time left alone */

app_state_t g_app;

static uint32_t s_slow_t_us, s_slow_ticks, s_slow_overrun;
static bool     s_slow_primed;

/* Stack high-water mark for TELEM_SLOW (§8.4 stack_free): the free RAM between the heap reserve
 * and the stack is painted at boot; S_SLOW counts the words still untouched from the bottom. */
extern uint8_t _end[];               /* linker: end of .bss, the heap starts here */
extern uint8_t _Min_Heap_Size[];     /* linker: its address is the heap reserve   */
static uint32_t *s_stack_lo, *s_stack_hi;

static void stack_paint(void)
{
    s_stack_lo = (uint32_t *)(void *)(_end + (uintptr_t)_Min_Heap_Size);   /* _end is 8-aligned */
    s_stack_hi = (uint32_t *)__get_MSP() - STACK_MARGIN_W;
    for (uint32_t *w = s_stack_lo; w < s_stack_hi; w++) { *w = STACK_PAINT; }
}

static uint32_t stack_free_bytes(void)
{
    const uint32_t *w = s_stack_lo;
    while (w < s_stack_hi && *w == STACK_PAINT) { w++; }
    return (uint32_t)(w - s_stack_lo) * 4U;
}

const char *app_mode_name(void)
{
    switch (msn_mode(&g_app.msn)) {
    case MSN_IDLE:   return "IDLE";
    case MSN_BENCH:  return "BENCH";
    case MSN_MANUAL: return "MANUAL";
    case MSN_AUTO:   return "AUTO";
    case MSN_FAULT:  return "FAULT";
    default:         return "?";
    }
}

static void bcast_printf_fault(const char *what, uint32_t first)
{
    for (uint32_t i = 0U; i < (uint32_t)COM_N; i++) {
        con_printf((com_port_t)i, "%s 0x%02lX\r\n", what, (unsigned long)first);
    }
}

/* msn went to FAULT (REQ-FLT-03): the stop or brake came with its command; R4 also switches the drive off. */
static void fault_entered(void)
{
    g_app.stopping = false;
    g_app.fault_t0_ms = sys_ms();
    tlm_cap_stop(tlm_capture());                         /* §7.25: the run-up to the fault is kept */
    if (sys_fault_reaction() >= R4) { drv_disable(&g_app.drv); }
    bcast_printf_fault("FAULT, motors stopped. first fault", sys_fault_first());
}

bool app_clear_faults(void)
{
    if (bat_low()) { return false; }                     /* cause still present */
    const bool ekf_lost = sys_fault_active(F_EKF);
    sys_fault_clear();
    if (sys_fault_reaction() >= R2) { return false; }    /* F_CLOCK / F_PARAM stay */
    if (msn_mode(&g_app.msn) == MSN_FAULT) {
        msn_request(&g_app.msn, MSN_REQ_CLEAR);           /* IDLE at the next S_CTRL */
        drv_disable(&g_app.drv);
    }
    if (ekf_lost) { ekf_init(&g_app.ekf); g_app.ekf_primed = false; }   /* §11 F_EKF: re-initialised in IDLE */
    return true;
}

/* ---- msn ------------------------------------------------------------------------------ */
static long mm(float m) { return isfinite(m) ? lroundf(m * 1000.0f) : -1L; }

static const char *refuse_text(int32_t why)
{
    switch ((msn_refuse_t)why) {
    case MSN_REF_COURSE:  return "course invalid";
    case MSN_REF_FAULT:   return "fault active";
    case MSN_REF_BATTERY: return "battery";
    case MSN_REF_IMU:     return "IMU not alive";
    case MSN_REF_SENSORS: return "F1/F2/S2 not fresh";
    case MSN_REF_MOVING:  return "vehicle moving";
    case MSN_START_OK:
    default:              return "?";
    }
}

static void bcast(const char *fmt, long a, long b, long c)
{
    for (uint32_t i = 0U; i < (uint32_t)COM_N; i++) { con_printf((com_port_t)i, fmt, a, b, c); }
}

static void msn_event(const msn_event_t *e)
{
    switch (e->code) {
    case MSN_EV_MODE:
        sys_event(EV_MODE, e->b);
        if (e->b == (int32_t)MSN_FAULT) { fault_entered(); }
        if (g_app.mode_wait && (e->b == (int32_t)MSN_MANUAL || e->b == (int32_t)MSN_AUTO)) {
            con_printf(g_app.mode_port, "OK %s\r\n", (e->b == (int32_t)MSN_AUTO) ? "AUTO" : "MANUAL");
            g_app.mode_wait = false;
        }
        break;
    case MSN_EV_STATE:         sys_event(EV_STATE, (e->a << 8) | e->b); break;
    case MSN_EV_WP_ARRIVED:
        sys_event(EV_WP_ARRIVED, e->a);
        bcast("WP %ld x=%ld y=%ld mm\r\n", e->a, mm(e->x), mm(e->y));
        break;
    case MSN_EV_WP_DONE:       sys_event(EV_WP_DONE, e->a); break;
    case MSN_EV_FINISHED:
        sys_event(EV_FINISHED, (int32_t)e->x);
        bcast("AUTO finished in %ld s\r\n", lroundf(e->x), 0L, 0L);
        break;
    case MSN_EV_MAN_TIMEOUT:   sys_event(EV_MAN_TIMEOUT, 0); break;
    case MSN_EV_OBSTACLE:
        sys_event(EV_OBSTACLE, 0);
        bcast("OBSTACLE, stopped\r\n", 0L, 0L, 0L);
        break;
    case MSN_EV_OBST_WAIT:     bcast("OBSTACLE, waiting %ld s\r\n", e->a, 0L, 0L); break;
    case MSN_EV_START_REFUSED:
        sys_event(EV_START_REFUSED, e->a);
        if (g_app.mode_wait) {
            con_printf(g_app.mode_port, "ERR AUTO refused: %s\r\n", refuse_text(e->a));
            g_app.mode_wait = false;
        }
        break;
    case MSN_EV_FINAL_DONE:
        for (uint32_t i = 0U; i < (uint32_t)COM_N; i++) {
            con_printf((com_port_t)i, "FINAL %s, EKF miss %ld mm\r\n", (e->a == (int32_t)DRV_EV_TIMEOUT) ? "timeout" : "done",
                       mm(e->x));
        }
        break;
    case MSN_EV_BENCH_REFLEX:
        sys_event(EV_REFLEX, (int32_t)mm(e->y));
        bcast("REFLEX v=%ld mm/s r=%ld mm d_stop=%ld mm\r\n", lroundf(e->x * 1000.0f), mm(e->y), mm(e->z));
        break;
    case MSN_EV_BENCH_REFLEX_STOP:
        bcast("REFLEX STOP r0=%ld mm r=%ld mm\r\n", mm(e->x), mm(e->y), 0L);
        break;
    default:
        break;
    }
}

/* One msn tick: step, apply the command to drv, act on the events. Used by S_CTRL and, with a bare input,
 * by app_init when the boot ended in a fault (the scheduler may not run then). */
static void msn_run(const msn_in_t *in)
{
    msn_out_t o;
    msn_step(&g_app.msn, in, &o);
    if (o.reset_pose) { ekf_reset_pose(&g_app.ekf, o.pose[0], o.pose[1], o.pose[2]); }
    if (o.fault != F_NONE) { sys_fault_raise(o.fault, 0); }
    if (g_app.bench_motion) {                              /* a console move asked for BENCH in this tick */
        g_app.bench_motion = false;
        const drv_status_t s = drv_status(&g_app.drv);
        if (o.cmd == MC_HOLD && (s.phase != DRV_PH_IDLE || s.mode == DRV_OPEN)) { o.cmd = MC_NONE; }
    }
    (void)msn_apply(&o, &g_app.drv);
    g_app.y_off = o.y_off;                                 /* capture set 2 */
    for (uint8_t i = 0U; i < o.n_ev; i++) { msn_event(&o.ev[i]); }
    if (g_app.man_pending) {                               /* M in IDLE: msn has handled the MANUAL request now */
        g_app.man_pending = false;
        if (msn_mode(&g_app.msn) == MSN_MANUAL) { msn_manual(&g_app.msn, g_app.man_v, g_app.man_w, sys_ms()); }
    }
}

/* ---- init ----------------------------------------------------------------------------- */
/* Platform-configuration mismatches (TIM1 ARR, TIM6, clock) all raise F_CLOCK: the catalogue has
 * no better code and the reaction (R4, boot stops in FAULT) is the one wanted. */
static void step(uint32_t n, const char *name, st_t s, fault_t on_fail)
{
    if (s == ST_OK) {
        con_printf(COM_USB, "%2lu %-8s OK\r\n", (unsigned long)n, name);
    } else if (s == ST_NODEV) {
        con_printf(COM_USB, "%2lu %-8s absent\r\n", (unsigned long)n, name);
    } else {
        con_printf(COM_USB, "%2lu %-8s FAIL %d\r\n", (unsigned long)n, name, (int)s);
        g_app.boot_status |= (1UL << n);
        if (on_fail != F_NONE) { sys_fault_raise(on_fail, (int32_t)s); }
    }
    com_flush(100U);
}

/* BUILD_GIT is "<hash>" or "<hash>-dirty" (tools/gen_build_info.sh). */
static void hello_frame(uint8_t rc, uint32_t fault_code, uint32_t fault_pc)
{
    proto_hello_t h = { .proto_ver = 1U, .fw_major = APP_FW_MAJOR, .fw_minor = APP_FW_MINOR, .reset_cause = rc,
                        .git_hash = (uint32_t)strtoul(BUILD_GIT, NULL, 16), .dirty = strstr(BUILD_GIT, "-dirty") != NULL,
                        .features = (uint8_t)((FEAT_IMU ? 1U : 0U) | (1U << 2) | (FEAT_CAPTURE ? (1U << 3) : 0U)),
                        .last_fault_code = fault_code, .last_fault_pc = fault_pc };
    tlm_set_hello(&h);                   /* course[] stays empty until map exists (phase 3, D-80) */
}

static void hello(void)
{
    const uint8_t rc = sys_reset_cause();
    for (uint32_t i = 0U; i < (uint32_t)COM_N; i++) {
        con_printf((com_port_t)i, "\r\nHELLO MR2006B fw %s %s %s reset=0x%02X calib=%d\r\n", APP_VERSION, BUILD_GIT,
#ifdef DEBUG
                   "Debug",
#else
                   "Release",
#endif
                   (unsigned)rc, APP_CALIB);
    }
    if ((rc & SYS_RST_IWDG) != 0U) { sys_fault_raise(F_WDG_RESET, 0); con_printf(COM_USB, "reset by watchdog\r\n"); }
    uint32_t code, msp, w[SYS_HARD_WORDS];
    const bool hard = sys_fault_take_hard_record(&code, &msp, w);
    hello_frame(rc, hard ? code : 0U, hard ? w[6] : 0U);     /* exception frame on MSP: w[6] = stacked PC */
    if (hard) {
        con_printf(COM_USB, "last hard fault: code 0x%02lX msp 0x%08lX\r\n", (unsigned long)code, (unsigned long)msp);
        for (uint32_t i = 0U; i < SYS_HARD_WORDS; i += 4U) {
            con_printf(COM_USB, "  %08lX %08lX %08lX %08lX\r\n", (unsigned long)w[i], (unsigned long)w[i + 1U],
                       (unsigned long)w[i + 2U], (unsigned long)w[i + 3U]);
        }
    }
}

/* TIM2 microseconds across 100 SysTick milliseconds (§5.8 step 6). Init only. */
static st_t clock_check(void)
{
    uint32_t m = HAL_GetTick();
    while (HAL_GetTick() == m) { }                       /* align to a SysTick edge */
    m = HAL_GetTick();
    const uint32_t t0 = sys_time_us();
    while (HAL_GetTick() - m < CLOCK_CHECK_MS) { }
    const uint32_t dt = sys_time_us() - t0;
    const uint32_t want = CLOCK_CHECK_MS * 1000U;
    return (dt + CLOCK_CHECK_TOL_US >= want && dt <= want + CLOCK_CHECK_TOL_US) ? ST_OK : ST_RANGE;
}

void app_init(const app_hw_t *hw)
{
    stack_paint();
    const st_t r4 = par_init();                          /* first: msn_init validates the course against drv_v_max */
    drv_init(&g_app.drv);
    att_init(&g_app.att);
    msn_init(&g_app.msn);

    /* Steps 1-4 run before the console exists (step 5); their results are printed afterwards. */
    const st_t r1 = sys_time_init(hw->tim2);
    const st_t r2 = mot_init(hw->tim1);
    const st_t r3 = enc_init(hw->tim3, hw->tim8);
    com_uart_init(hw->uart2, hw->uart1);
    tlm_init(hw->uart1->Init.BaudRate);                  /* radio mode from com1_mode before any text (§8.1) */
    hello();
    step(1, "sys_time", r1, F_CLOCK);
    step(2, "mot", r2, F_CLOCK);
    step(3, "enc", r3, F_ASSERT);
    step(4, "par", r4, F_PARAM);
    step(6, "clock", clock_check(), F_CLOCK);
    step(7, "bat", bat_init(hw->adc1), F_NONE);
#if FEAT_IMU
    step(8, "imu", imu_init(hw->spi1, hw->tim2), F_NONE);
#endif
    ekf_init(&g_app.ekf);
#if FEAT_VL
    gnd_init(&g_app.gnd);
    lat_init(&g_app.lat);
    lat_bind_gnd(&g_app.lat, &g_app.gnd);
    fwd_init(&g_app.fwd);
    (void)vl_init(hw->i2c2);                       /* step 9: one line per sensor = wiring check */
    for (uint8_t i = 0U; i < VL_N; i++) { step(9, vl_name(i), vl_state(i), F_NONE); }
#endif
    step(11, "ekf", ST_OK, F_ASSERT);
    sys_event(EV_BOOT, (int32_t)g_app.boot_status);

    g_app.sched_ok = (sys_sched_start(hw->tim6) == ST_OK);
    step(12, "sched", g_app.sched_ok ? ST_OK : ST_RANGE, F_CLOCK);

    if (sys_fault_reaction() >= R2) {
        const msn_in_t boot = { .fault_reaction = sys_fault_reaction(), .fault_mask = sys_fault_mask(), .v_limit = INFINITY };
        msn_run(&boot);                                    /* S_CTRL may never run (boot failure): enter FAULT here */
    } else { con_printf(COM_USB, "ready, ? for help\r\n"); }
    com_flush(200U);
    if (g_app.sched_ok) { sys_wdg_start(hw->iwdg); }       /* step 14, last: no blocking call after this (D-49) */
}

/* ---- slots ---------------------------------------------------------------------------- */
#if FEAT_VL && FEAT_CAPTURE
/* Capture set 3 (§7.25), once per new result of any sensor. h is r·sin(lat_tilt + roll) for S2, 0 for the
 * horizontal sensors (D-89). */
static void capture_vl(uint8_t id, const vl_meas_t *m)
{
    tlm_cap_t *c = tlm_capture();
    if (!tlm_cap_want(c, TLM_SET_VL, sys_ms())) { return; }
    tlm_rec_vl_t r = { .t_us = m->t_us, .id = id, .status = m->status, .range = m->range_m,
                       .signal_kcps = m->signal_kcps, .ambient_kcps = m->ambient_kcps };
    if (id == VL_S2) {
        r.h = m->range_m * sinf(par()->lat_tilt + att_roll(&g_app.att));
        r.cls = (uint8_t)gnd_class(&g_app.gnd, VL_S2);
    }
    uint8_t rec[16];
    (void)tlm_rec_vl_pack(&r, rec);
    tlm_cap_put(c, rec);
}
#endif

#if FEAT_VL
/* VLS stream and LATCAL on every new S2 result (D-79, REQ-VL-10). */
static void vl_s2_tools(const vl_meas_t *m)
{
    static const char *const CLS[] = { "UNKNOWN", "PATH", "GRASS", "EDGE_UP", "DROP" };
    const par_t *q = par();
    const float roll = att_roll(&g_app.att);
    if (g_app.vls) {
        con_print_vls(COM_USB, m->t_us, m->seq, m->range_m, m->status, m->signal_kcps, m->ambient_kcps,
                      m->range_m * sinf(q->lat_tilt + roll), CLS[gnd_class(&g_app.gnd, VL_S2)]);
    }
    if (!g_app.latcal.on) { return; }
    if (m->status == VL_ST_VALID && g_app.latcal.n < 64U) { g_app.latcal.r[g_app.latcal.n++] = m->range_m; }
    if ((uint32_t)(sys_time_us() - g_app.latcal.t0_us) >= 1000000U) {   /* not m->t_us: it lies before the start */
        const uint8_t n = g_app.latcal.n;
        const float r = gnd_median(g_app.latcal.r, n);
        const float x = q->lat_h / r;
        con_print_latcal(g_app.latcal.port, r, n, (x > 0.0f && x <= 1.0f) ? asinf(x) : NAN, q->lat_tilt, roll);
        g_app.latcal.on = false;
    }
}
#endif

static void app_fast(void)
{
    enc_update();
    com_uart_poll();
    tlm_poll();
#if FEAT_IMU
    imu_drain(&g_app.att);
#endif
#if FEAT_VL
    vl_service();
    for (uint8_t id = 0U; id < VL_N; id++) {
        const vl_meas_t *m = vl_get(id);
        if (m->seq == g_app.vl_seq[id]) { continue; }
        g_app.vl_seq[id] = m->seq;
        if (id == VL_S2) {                                   /* REQ-LAT-07 via gnd (D-70) */
            if (!lat_near_window(&g_app.lat, par()->lat_gnd_mask))   /* a bin face reads EDGE_UP (D-90); false with lat_en 0 */
            { gnd_on_meas(&g_app.gnd, VL_S2, m, att_roll(&g_app.att), att_pitch(&g_app.att)); }
            vl_s2_tools(m);
        } else if (id == VL_F1 || id == VL_F2) {             /* REQ-FWD-01 */
            fwd_on_meas(&g_app.fwd, id, m, m->zone);
        }
#if FEAT_CAPTURE
        capture_vl(id, m);
#endif
    }
#endif
    bat_service();
}

static void report_event(drv_event_t ev)
{
    const drv_status_t s = drv_status(&g_app.drv);
    sys_event(ev == DRV_EV_DONE ? EV_DRV_DONE : EV_DRV_TIMEOUT, (int32_t)(s.sync_max_m * 1.0e6f));
    for (uint32_t i = 0U; i < (uint32_t)COM_N; i++) {
        con_print_done((com_port_t)i, ev == DRV_EV_TIMEOUT, s.d_m, s.sync_max_m, s.t_s);
    }
}

/* EKF step, first work of S_CTRL (D-30, REQ-EXE-03): encoder count differences over the period and
 * the yaw integral between the two encoder timestamps, both read after this tick's imu_drain.
 * NAN yaw (no IMU, dead IMU, or a timestamp outside the ring) runs this step in encoder mode. */
static void ekf_step(const enc_reading_t *r)
{
    static int32_t c0[2];
    static uint32_t t0;
    static ekf_bl_t bl[2];                      /* REQ-ENC-04: odometry only, the wheel loops see the raw counts */
    const par_t *q = par();
    if (g_app.ekf_primed && r->t_us != t0) {
        const drv_mode_t dm = drv_status(&g_app.drv).mode;
        ekf_odo_t u = { .ds_l = (float)ekf_backlash(&bl[0], r->cnt[0] - c0[0], (uint32_t)q->odo_backlash_l)
                                * q->odo_m_per_cnt * q->odo_scale_l,
                        .ds_r = (float)ekf_backlash(&bl[1], r->cnt[1] - c0[1], (uint32_t)q->odo_backlash_r)
                                * q->odo_m_per_cnt * q->odo_scale_r,
                        .dpsi = NAN, .dt = (float)(uint32_t)(r->t_us - t0) * 1.0e-6f, .t_us = r->t_us,
                        .still = (dm == DRV_HOLD || dm == DRV_DISABLED) };
#if FEAT_IMU
        float p0, p1;
        if (imu_alive() && imu_yaw_integral_at(t0, &p0) == ST_OK && imu_yaw_integral_at(r->t_us, &p1) == ST_OK) {
            u.dpsi = p1 - p0;
            g_app.turn_acc_rad += u.dpsi - g_app.ekf.x[3] * u.dt;   /* minus the EKF gyro bias (ZUPT) */
        }
#endif
        g_app.ekf_ds[0] = u.ds_l;
        g_app.ekf_ds[1] = u.ds_r;
        g_app.ekf_dpsi = u.dpsi;
        const uint32_t c = sys_cycles();
        ekf_predict(&g_app.ekf, &u);
        const uint32_t used = sys_cycles() - c;
        if (used > g_app.ekf_cyc_max) { g_app.ekf_cyc_max = used; }
        if (g_app.ekf.degraded && !sys_fault_active(F_EKF)) { sys_fault_raise(F_EKF, 0); }
    }
    c0[0] = r->cnt[0];
    c0[1] = r->cnt[1];
    t0 = r->t_us;
    g_app.ekf_primed = true;
}

/* W with an IMU: the encoder turn ends first, then the yaw integral decides whether the residual
 * is turned again. True if a correction turn was started (the DONE is then not reported). */
static bool turn_correct(drv_event_t ev, drv_mode_t mode)
{
    if (!g_app.turn_gyro || mode != DRV_TURN_ENC || ev != DRV_EV_DONE) { return false; }
    const float res = g_app.turn_target_rad - g_app.turn_acc_rad;
    if (fabsf(res) >= TURN_TOL_RAD && g_app.turn_fix < TURN_FIX_MAX) {
        const par_t *q = par();
        if (drv_turn_enc(&g_app.drv, res, app_turn_w(q), TURN_FIX_T_ACC_S) == ST_OK) { g_app.turn_fix++; return true; }
    }
    g_app.turn_gyro = false;
    for (uint32_t i = 0U; i < (uint32_t)COM_N; i++) {
        con_print_turn((com_port_t)i, g_app.turn_acc_rad, g_app.turn_target_rad);
    }
    return false;
}

#if FEAT_CAPTURE
/* Capture sets 0-2 (§7.25), one call per S_CTRL after drv_step; set 3 in capture_vl. */
static void capture(uint32_t t_us, const drv_out_t *out)
{
    tlm_cap_t *c = tlm_capture();
    const uint32_t now = sys_ms();
    uint8_t rec[24];
    if (tlm_cap_want(c, TLM_SET_WHEEL, now)) {
        const drv_t *d = &g_app.drv;
        tlm_rec_wheel_t w = { .t_us = t_us };
        for (uint32_t i = 0U; i < 2U; i++) {
            w.v_ref[i] = d->v_ref[i];
            w.v[i] = d->v_hat[i];
            w.e_x[i] = d->x_ref[i] - d->x_m[i];
            w.duty[i] = out->duty_d[i];
            w.integ[i] = d->whl[i].integ_d;
        }
        (void)tlm_rec_wheel_pack(&w, rec);
        tlm_cap_put(c, rec);
    }
    if (tlm_cap_want(c, TLM_SET_EST, now)) {
        ekf_out_t o;
        ekf_get(&g_app.ekf, &o);
        const tlm_rec_est_t e = { .t_us = t_us, .x = o.x[0], .y = o.x[1], .th = o.x[2], .bg = o.x[3],
                                  .ds = { g_app.ekf_ds[0], g_app.ekf_ds[1] }, .dpsi = g_app.ekf_dpsi, .flags = o.flags };
        (void)tlm_rec_est_pack(&e, rec);
        tlm_cap_put(c, rec);
    }
    if (tlm_cap_want(c, TLM_SET_NAV, now)) {                 /* nav's last values; state says whether they are live */
        const nav_dbg_t *n = nav_debug(&g_app.msn.nav);
        tlm_rec_nav_t r = { .t_us = t_us, .s = n->s, .e_y = n->e_y, .e_psi = n->e_psi, .v_ref = n->v_ref,
                            .w_ref = n->w_ref, .y_off = g_app.y_off,
                            .seg = (uint8_t)((g_app.msn.seg > 255U) ? 255U : g_app.msn.seg),
                            .state = (uint8_t)msn_state(&g_app.msn) };
#if FEAT_VL
        r.cls[0] = (uint8_t)gnd_class(&g_app.gnd, VL_S2);    /* D-89: nibble 0 = S2 */
#endif
        (void)tlm_rec_nav_pack(&r, rec);
        tlm_cap_put(c, rec);
    }
}
#endif

#if FEAT_VL
static bool vl_fresh(uint8_t id, uint32_t now_us)
{
    const vl_meas_t *m = vl_get(id);
    return m->seq != 0U && (uint32_t)(now_us - m->t_us) < (uint32_t)(par()->vl_timeout * 1.0e6f);
}
#endif

/* Mean wheel travel from the counts, zero at the last counter reset: msn, nav and lat only use differences. */
static float s_enc_of(const enc_reading_t *r)
{
    const par_t *q = par();
    return 0.5f * q->odo_m_per_cnt * ((float)r->cnt[0] * q->odo_scale_l + (float)r->cnt[1] * q->odo_scale_r);
}

/* msn_in_t once per S_CTRL tick (§7.21.1). */
static void msn_inputs(msn_in_t *in, const enc_reading_t *r, const drv_status_t *ds)
{
    *in = (msn_in_t){ .t_ms = sys_ms(), .v_limit = INFINITY, .drv_ev = g_app.drv_ev_prev,
                      .u_bat_v = bat_v(), .fault_reaction = sys_fault_reaction(), .fault_mask = sys_fault_mask(),
                      .drv_mode = ds->mode, .v_whl = { ds->v_mps[0], ds->v_mps[1] },
                      .fwd_r_m = NAN, .feat_imu = (FEAT_IMU != 0), .feat_vl = (FEAT_VL != 0) };
    ekf_get(&g_app.ekf, &in->est);
    in->sig_perp = msn_sig_perp(&g_app.msn, &in->est);
    in->s_enc = s_enc_of(r);
#if FEAT_IMU
    in->imu_alive = imu_alive();
#endif
#if FEAT_VL
    in->gnd_l = gnd_side(&g_app.gnd, GND_LEFT);
    in->gnd_r = gnd_side(&g_app.gnd, GND_RIGHT);
    in->interlock = gnd_interlock(&g_app.gnd);
    in->reflex = fwd_reflex(&g_app.fwd);
    in->fwd_stale = fwd_stale(&g_app.fwd);
    in->v_limit = fwd_v_limit(&g_app.fwd);
    in->fwd_r_m = fminf(fwd_range(&g_app.fwd, 0U), fwd_range(&g_app.fwd, 1U));
    in->fwd_d_stop_m = g_app.fwd.d_stop;
    in->n_obst = fwd_obstacles(&g_app.fwd, in->obst, FWD_PTS_MAX);
    in->sensors_fresh = vl_fresh(VL_F1, r->t_us) && vl_fresh(VL_F2, r->t_us) && vl_fresh(VL_S2, r->t_us);
#endif
}

static void app_ctrl(void)
{
    const enc_reading_t r = enc_read();
    ekf_step(&r);
#if FEAT_VL
    (void)msn_aid_edges(&g_app.msn, &g_app.gnd, &g_app.ekf);       /* queued S2 edge events (D-85) */
    const vl_meas_t *l1 = vl_get(VL_L1);                           /* D-90: bin faces, after the edge updates (§5.3) */
    static uint16_t l1_seq;                                        /* own copy: S_FAST consumes vl_seq for capture */
    if (l1->seq != l1_seq) {
        l1_seq = l1->seq;
        lat_on_meas(&g_app.lat, VL_L1, l1, s_enc_of(&r), att_roll(&g_app.att));
    }
    (void)msn_aid_landmarks(&g_app.msn, &g_app.lat, &g_app.ekf);     /* no-op with lat_en 0 (D-93) */
    gnd_step(&g_app.gnd, r.t_us);
#endif
    const drv_meas_t m = { .cnt = { r.cnt[0], r.cnt[1] }, .t_us = r.t_us, .u_bat_v = bat_v() };

    const drv_status_t before = drv_status(&g_app.drv);
    const bool at_rest = fabsf(before.v_mps[0]) < REST_V_MPS && fabsf(before.v_mps[1]) < REST_V_MPS;
#if FEAT_VL
    fwd_step(&g_app.fwd, 0.5f * (before.v_mps[0] + before.v_mps[1]), r.t_us);   /* after gnd (§5.2) */
#endif
    msn_in_t in;
    msn_inputs(&in, &r, &before);
    msn_run(&in);                                                  /* REQ-FLT-03: faults first, inside msn */
    const msn_mode_t mode = msn_mode(&g_app.msn);
    if (mode == MSN_BENCH && g_app.stopping && before.mode == DRV_HOLD) {
        drv_disable(&g_app.drv);                                   /* BENCH -> IDLE, EN low */
        msn_request(&g_app.msn, MSN_REQ_IDLE);
        g_app.stopping = false;
    } else if (mode == MSN_FAULT && before.mode != DRV_DISABLED
               && ((before.mode == DRV_HOLD && at_rest) || sys_ms() - g_app.fault_t0_ms > FAULT_STOP_MAX_MS)) {
        drv_disable(&g_app.drv);
    }
    par_set_stationary((before.mode == DRV_HOLD || before.mode == DRV_DISABLED) && at_rest);

    if (before.mode == DRV_OPEN
        && sys_ms() - con_last_rx_ms(g_app.ol_port) > (uint32_t)(par()->con_deadman_s * 1000.0f)) {
        drv_brake(&g_app.drv);                                     /* REQ-CON-03 */
        g_app.stopping = true;
        sys_event(EV_DEADMAN, 0);
        con_printf(g_app.ol_port, "DEADMAN: no input for %ld s, motors stopped\r\n", lroundf(par()->con_deadman_s));
    }

    drv_out_t out;
    drv_step(&g_app.drv, &m, &out);
    if (out.fault != F_NONE) { sys_fault_raise(out.fault, 0); }    /* R4 stops the bridge inside */
    g_app.drv_ev_prev = out.event;                                 /* msn sees it in the next tick */
    if (out.event != DRV_EV_NONE && !turn_correct(out.event, before.mode)) {
        report_event(out.event);
        if (mode == MSN_BENCH) { g_app.stopping = true; }
    }

    mot_set(WHL_L, out.duty_d[WHL_L]);
    mot_set(WHL_R, out.duty_d[WHL_R]);
    g_app.duty[WHL_L] = out.enable ? out.duty_d[WHL_L] : 0.0f;
    g_app.duty[WHL_R] = out.enable ? out.duty_d[WHL_R] : 0.0f;
#if FEAT_CAPTURE
    capture(r.t_us, &out);
#endif
    if (out.enable) { mot_apply(); mot_enable(true); }             /* duty first, then EN */
    else { mot_enable(false); mot_apply(); }
#if FEAT_IMU
    if (g_app.imus) {
        float w[3];
        uint32_t t_us, n;
        if (imu_take_mean(w, &t_us, &n) > 0U) { con_print_imus(COM_USB, t_us, n, w, imu_temp_c()); }
    }
#endif
    sys_wdg_ctrl_done();
}

static void app_tlm(void)
{
    static uint32_t n, t_print[COM_N];
    const uint32_t div = (msn_mode(&g_app.msn) == MSN_FAULT) ? LED_FAULT_DIV : LED_IDLE_DIV;
    if (++n % div == 0U) { HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin); }
    for (uint32_t i = 0U; i < (uint32_t)COM_N; i++) {
        if (con_autoprint((com_port_t)i) && sys_ms() - t_print[i] >= 250U) {
            t_print[i] = sys_ms();
            app_print_status((com_port_t)i);
            con_print_pose((com_port_t)i, t_print[i]);
            con_print_vl((com_port_t)i);
        }
    }
}

static void app_slow(void)
{
    sys_sched_stats_t st;
    sys_sched_stats(&st);
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < (uint32_t)SLOT_N; i++) { sum += st.sum_cycles[i]; }
    g_app.cpu_permille = sum / (SystemCoreClock / 1000U);

    const uint32_t now = sys_time_us();
    if (s_slow_primed) {
        const uint32_t dus = now - s_slow_t_us;
        g_app.tick_hz_x10 = (uint32_t)((uint64_t)(st.ticks - s_slow_ticks) * 10000000ULL / dus);
        if (g_app.tick_hz_x10 + TICK_HZ_TOL_X10 < TICK_HZ * 10U || g_app.tick_hz_x10 > TICK_HZ * 10U + TICK_HZ_TOL_X10) {
            con_printf(COM_USB, "WARN tick rate %lu.%lu Hz, TIM6 misconfigured?\r\n",
                       (unsigned long)(g_app.tick_hz_x10 / 10U), (unsigned long)(g_app.tick_hz_x10 % 10U));
        }
    }
    s_slow_primed = true;
    s_slow_t_us = now;
    s_slow_ticks = st.ticks;

    const uint32_t over = st.overrun[SLOT_CTRL] - s_slow_overrun;      /* REQ-EXE-12 */
    s_slow_overrun = st.overrun[SLOT_CTRL];
    if (over > 10U) { sys_fault_raise_as(F_OVERRUN, (int32_t)over, R2); }
    else if (over > 0U) { sys_fault_raise(F_OVERRUN, (int32_t)over); }
    g_app.stack_free = stack_free_bytes();
}

void app_loop(void)
{
    uint32_t p = sys_sched_take();
    if (!g_app.sched_ok) { p |= S_FAST; }                  /* keep the console alive after a boot failure */
    if ((p & S_FAST) != 0U) { sys_slot_begin(SLOT_FAST); app_fast(); sys_slot_end(SLOT_FAST); }
    if ((p & S_CTRL) != 0U) { sys_slot_begin(SLOT_CTRL); app_ctrl(); sys_slot_end(SLOT_CTRL); }
    if ((p & S_TLM) != 0U)  { sys_slot_begin(SLOT_TLM);  app_tlm();  sys_slot_end(SLOT_TLM); }
    if ((p & S_SLOW) != 0U) { sys_slot_begin(SLOT_SLOW); app_slow(); sys_slot_end(SLOT_SLOW); }

    con_cmd_t c;
    if (con_poll(&c)) { app_cmd_exec(&c); }
    sys_wdg_service();

    /* Race-free sleep (REQ-NFR-05). A tick that fired after sys_sched_take() has set a pending
     * bit: do not sleep on it. With interrupts masked the check and the WFI cannot be separated
     * by the tick; WFI still wakes on a pending interrupt, which is taken at the restore.
     * UART bytes need no check: they are drained in S_FAST, at most 1 ms later. Without a
     * scheduler (boot failure) nothing is ever pending and SysTick wakes the loop every 1 ms. */
    const uint32_t pm = sys_irq_save();
    if (!sys_sched_pending()) { __WFI(); }
    sys_irq_restore(pm);
}
