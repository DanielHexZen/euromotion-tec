#include <string.h>

#include "msn.h"
#include "par.h"
#include "proto.h"
#include "test.h"

#define DT_MS 20U

/* ---- harness: scripted msn_in_t, a world that applies the commands, and checks that run every tick ---- */
typedef struct {
    msn_t m;
    msn_in_t in;
    msn_out_t out;
    uint32_t evm, cmdm, stm;       /* events, commands and AUTO states seen since clr() */
    uint32_t n_ev[16];
    int t_wait;
} h_t;

static void h_init(h_t *h)
{
    memset(h, 0, sizeof *h);
    (void)par_init();
    par_set_stationary(true);
    (void)par_set(800U, 3.0f);                                   /* short INIT for the unit tests; vehicle values D-100 */
    (void)par_set(801U, 30.0f);
    (void)par_set(516U, 3.5e-4f);
    msn_init(&h->m);
    h->in.u_bat_v = 12.0f;
    h->in.est.flags = EKF_STILL;
    h->in.est.P_diag[3] = 1.0e-8f;
    h->in.v_limit = INFINITY;
    h->in.feat_imu = h->in.imu_alive = h->in.feat_vl = h->in.sensors_fresh = true;
    h->in.t_ms = 1000U;
}

static void clr(h_t *h) { h->evm = h->cmdm = h->stm = 0U; memset(h->n_ev, 0, sizeof h->n_ev); }
static bool ev(const h_t *h, msn_ev_t e) { return ((h->evm >> (unsigned)e) & 1U) != 0U; }
static bool cmd(const h_t *h, msn_cmd_t c) { return ((h->cmdm >> (unsigned)c) & 1U) != 0U; }
static bool seen(const h_t *h, msn_state_t s) { return ((h->stm >> (unsigned)s) & 1U) != 0U; }

static void step(h_t *h)
{
    const msn_state_t s0 = msn_state(&h->m);
    h->in.t_ms += DT_MS;
    msn_step(&h->m, &h->in, &h->out);
    h->cmdm |= 1U << (unsigned)h->out.cmd;
    int first_a = -1, last_b = -1;
    for (uint8_t i = 0U; i < h->out.n_ev; i++) {
        h->evm |= 1U << (unsigned)h->out.ev[i].code;
        h->n_ev[h->out.ev[i].code]++;
        if (h->out.ev[i].code == MSN_EV_STATE) {
            if (first_a < 0) { first_a = h->out.ev[i].a; }
            last_b = h->out.ev[i].b;
        }
    }
    const msn_state_t s1 = msn_state(&h->m);
    for (uint8_t i = 0U; i < h->out.n_ev; i++) {
        if (h->out.ev[i].code == MSN_EV_STATE) { h->stm |= 1U << (unsigned)h->out.ev[i].b; }
    }
    if (s0 != s1) {                                              /* REQ-MSN-06 */
        CHECK(first_a == (int)s0);
        CHECK(last_b == (int)s1);
    }
}

static void steps(h_t *h, int n) { for (int i = 0; i < n; i++) { step(h); } }

/* ---- world: the vehicle does what the last command said ---- */
static void place_end(h_t *h, const seg_t *sg)
{
    h->in.est.x[0] = sg->g.line.x1;
    h->in.est.x[1] = sg->g.line.y1;
    h->in.est.x[2] = atan2f(sg->g.line.y1 - sg->g.line.y0, sg->g.line.x1 - sg->g.line.x0);
}

static void world(h_t *h)
{
    msn_in_t *in = &h->in;
    const float dt = 0.02f;
    const seg_t *sg = &h->m.course->seg[h->m.seg];
    in->drv_ev = DRV_EV_NONE;
    in->est.w_meas_radps = 0.0f;
    in->est.flags = EKF_STILL;
    switch (msn_state(&h->m)) {
    case MSN_AUTO_DRIVE:
    case MSN_AUTO_EVADE:
        if (h->out.cmd == MC_VEL) {
            in->est.x[0] += h->out.v * cosf(in->est.x[2]) * dt;
            in->est.x[1] += h->out.v * sinf(in->est.x[2]) * dt;
            in->est.x[2] = wrap_pi(in->est.x[2] + h->out.w * dt);
            in->s_enc += h->out.v * dt;
            in->est.flags = 0U;
        }
        break;
    case MSN_AUTO_FINAL:                                         /* drv finishes 0.5 s after the command */
        in->est.flags = 0U;
        if (++h->t_wait >= 25) {
            h->t_wait = 0;
            place_end(h, sg);
            in->drv_ev = DRV_EV_DONE;
        }
        break;
    case MSN_AUTO_TURN:
        h->t_wait++;
        if (h->m.turn_enc) {
            in->est.flags = 0U;
            if (h->t_wait >= 25) {
                in->est.x[2] = sg->g.turn.theta;
                in->drv_ev = DRV_EV_DONE;
                h->t_wait = 0;
            }
        } else if (h->out.cmd == MC_VEL) {
            in->est.x[2] = wrap_pi(in->est.x[2] + h->out.w * dt);
            in->est.w_meas_radps = h->out.w;
            in->est.flags = 0U;
        }
        break;
    default:
        h->t_wait = 0;
        break;
    }
}

static bool run_until(h_t *h, msn_state_t s, int max_ticks)
{
    for (int i = 0; i < max_ticks; i++) {
        world(h);
        step(h);
        if (msn_state(&h->m) == s) { return true; }
    }
    return false;
}

static void steps_w(h_t *h, int n) { for (int i = 0; i < n; i++) { world(h); step(h); } }

static void to_auto(h_t *h)
{
    msn_request(&h->m, MSN_REQ_AUTO);
    step(h);
}

static void to_drive(h_t *h)
{
    to_auto(h);
    CHECK(run_until(h, MSN_AUTO_DRIVE, 400));
}

/* ---- tests ---- */
static void modes_and_stop(void)
{
    h_t h;
    h_init(&h);
    CHECK(msn_mode(&h.m) == MSN_IDLE && msn_state(&h.m) == MSN_AUTO_NONE);
    msn_request(&h.m, MSN_REQ_BENCH);                            /* IDLE -> BENCH: drv_hold */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_BENCH && h.out.cmd == MC_HOLD);
    msn_request(&h.m, MSN_REQ_STOP);                             /* any: STOP, same mode */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_BENCH && h.out.cmd == MC_STOP);
    msn_request(&h.m, MSN_REQ_AUTO);                             /* only from IDLE */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_BENCH);
    clr(&h);
    msn_request(&h.m, MSN_REQ_IDLE);                             /* -> IDLE: stop, then EN low once standing */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_IDLE && h.out.cmd == MC_STOP);
    steps(&h, 3);
    CHECK(h.n_ev[MSN_EV_MODE] == 1U && cmd(&h, MC_DISABLE));
    clr(&h);
    steps(&h, 5);
    CHECK(!cmd(&h, MC_DISABLE));                                 /* once only */

    msn_request(&h.m, MSN_REQ_MANUAL);                           /* IDLE -> MANUAL: drv_hold */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_MANUAL && h.out.cmd == MC_HOLD);
    msn_request(&h.m, MSN_REQ_STOP);
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_MANUAL && h.out.cmd == MC_STOP);
    msn_request(&h.m, MSN_REQ_IDLE);
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_IDLE);

    /* fault reaction >= R2: any mode -> FAULT; R2 stops, R3 brakes, EN low once standing */
    h.in.fault_reaction = R2;
    h.in.fault_mask = 1U << 0x0A;
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.cmd == MC_STOP);
    clr(&h);
    step(&h);
    CHECK(cmd(&h, MC_DISABLE));
    msn_request(&h.m, MSN_REQ_CLEAR);                            /* fault still active: refused */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT);
    msn_request(&h.m, MSN_REQ_BENCH);
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT);
    h.in.fault_reaction = R0;
    h.in.fault_mask = 0U;
    msn_request(&h.m, MSN_REQ_CLEAR);
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_IDLE);

    h_init(&h);
    msn_request(&h.m, MSN_REQ_BENCH);
    step(&h);
    h.in.fault_reaction = R3;
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.cmd == MC_BRAKE);
}

static void start_conditions(void)
{
    h_t h;
    h_init(&h);
    h.m.course_ok = false;                                       /* first unmet condition is reported */
    h.in.fault_mask = 1U;
    h.in.u_bat_v = 2.0f;
    to_auto(&h);
    CHECK(msn_mode(&h.m) == MSN_IDLE && h.out.refused == MSN_REF_COURSE && ev(&h, MSN_EV_START_REFUSED));
    CHECK(!h.out.reset_pose);
    h.m.course_ok = true;
    to_auto(&h);
    CHECK(h.out.refused == MSN_REF_FAULT);
    h.in.fault_mask = 0U;
    to_auto(&h);
    CHECK(h.out.refused == MSN_REF_BATTERY);                     /* absent pack */
    h.in.u_bat_v = 10.0f;                                        /* below bat_warn_v */
    to_auto(&h);
    CHECK(h.out.refused == MSN_REF_BATTERY);
    CHECK(par_set(813, 1.0f) == ST_OK);                          /* msn_allow_bench_supply */
    h.in.u_bat_v = 2.0f;
    h.in.imu_alive = false;
    to_auto(&h);
    CHECK(h.out.refused == MSN_REF_IMU);
    h.in.imu_alive = true;
    h.in.sensors_fresh = false;
    to_auto(&h);
    CHECK(h.out.refused == MSN_REF_SENSORS);
    CHECK(par_set(812, 1.0f) == ST_OK);                          /* msn_allow_nosensors */
    h.in.est.flags = 0U;
    to_auto(&h);
    CHECK(h.out.refused == MSN_REF_MOVING);
    CHECK(msn_mode(&h.m) == MSN_IDLE);
    h.in.feat_imu = h.in.feat_vl = false;                        /* features compiled out */
    h.in.imu_alive = h.in.sensors_fresh = false;
    h.in.est.flags = EKF_STILL;
    to_auto(&h);
    CHECK(msn_mode(&h.m) == MSN_AUTO && msn_state(&h.m) == MSN_AUTO_INIT);
    CHECK(h.out.refused == MSN_START_OK && h.out.reset_pose && h.out.cmd == MC_HOLD);
    CHECK(h.out.pose[0] == 0.0f && h.out.pose[1] == 0.0f && h.out.pose[2] == 0.0f);
    h_init(&h);                                                  /* defaults: 12 V pack, all fresh */
    to_auto(&h);
    CHECK(msn_mode(&h.m) == MSN_AUTO);
}

static void init_state(void)
{
    h_t h;
    h_init(&h);
    h.in.est.P_diag[3] = 1.0e-6f;                                /* sigma_bg 1e-3 > ekf_bg_conv: not converged */
    to_auto(&h);
    steps(&h, 400);                                              /* 8 s */
    CHECK(msn_state(&h.m) == MSN_AUTO_INIT);
    h.in.est.P_diag[3] = 1.0e-8f;
    h.in.est.flags = 0U;                                         /* converged but moving: no standstill */
    steps(&h, 200);
    CHECK(msn_state(&h.m) == MSN_AUTO_INIT);
    h.in.est.flags = EKF_STILL;
    steps(&h, 140);                                              /* 2.8 s still */
    CHECK(msn_state(&h.m) == MSN_AUTO_INIT);
    steps(&h, 20);                                               /* msn_init_min_s = 3 s */
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);

    h_init(&h);                                                  /* never converges: F_INIT after 30 s */
    h.in.est.P_diag[3] = 1.0e-6f;
    to_auto(&h);
    clr(&h);
    steps(&h, 1450);
    CHECK(msn_mode(&h.m) == MSN_AUTO);
    while (msn_mode(&h.m) == MSN_AUTO) { step(&h); }
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.cmd == MC_STOP);
    CHECK(msn_state(&h.m) == MSN_AUTO_NONE);
    h_init(&h);
    h.in.est.P_diag[3] = 1.0e-6f;
    to_auto(&h);
    for (int i = 0; i < 1600 && h.out.fault == F_NONE; i++) { step(&h); }
    CHECK(h.out.fault == F_INIT);
}

static void full_mission(void)
{
    h_t h;
    h_init(&h);
    to_auto(&h);
    CHECK(run_until(&h, MSN_AUTO_DRIVE, 400));
    CHECK(h.m.seg == 0U);
    clr(&h);
    CHECK(run_until(&h, MSN_AUTO_FINAL, 3000));                  /* LINE: follow, then the final stop */
    CHECK(cmd(&h, MC_VEL) && h.out.cmd == MC_MOVE_FROM);
    CHECK(h.out.D > 0.05f && h.out.D <= 0.31f && h.out.v0 > 0.2f && h.out.v >= h.out.v0);
    CHECK_NEAR(h.out.a_acc, 0.3, 1e-6);
    CHECK(run_until(&h, MSN_AUTO_HOLD, 100));                    /* DRV_EV_DONE -> next segment: WAYPOINT */
    CHECK(h.m.seg == 1U && h.out.cmd == MC_HOLD);
    CHECK(ev(&h, MSN_EV_FINAL_DONE) && ev(&h, MSN_EV_WP_ARRIVED));
    CHECK(h.out.ev[h.out.n_ev - 1U].code == MSN_EV_WP_ARRIVED || ev(&h, MSN_EV_WP_ARRIVED));
    clr(&h);
    steps_w(&h, 500);                                              /* 10.0 s */
    CHECK(msn_state(&h.m) == MSN_AUTO_HOLD && !ev(&h, MSN_EV_WP_DONE));
    CHECK(run_until(&h, MSN_AUTO_TURN, 40));                     /* 10.5 s hold; the standstill already lasts > 1 s */
    CHECK(ev(&h, MSN_EV_WP_DONE) && h.m.seg == 2U && seen(&h, MSN_AUTO_PRETURN));
    CHECK(run_until(&h, MSN_AUTO_DRIVE, 600));                   /* nav_turn done -> next LINE */
    CHECK(h.m.seg == 3U);
    CHECK_NEAR(h.in.est.x[2], 1.5708, 0.01);
    clr(&h);
    CHECK(run_until(&h, MSN_AUTO_FINISHED, 40000));              /* the rest of rect10 */
    CHECK(h.m.seg == 10U);
    CHECK(h.n_ev[MSN_EV_WP_ARRIVED] == 2U && h.n_ev[MSN_EV_WP_DONE] == 2U && h.n_ev[MSN_EV_FINISHED] == 1U);
    CHECK(seen(&h, MSN_AUTO_PRETURN) && seen(&h, MSN_AUTO_TURN) && seen(&h, MSN_AUTO_FINAL));
    float total = 0.0f;
    for (uint8_t i = 0U; i < h.out.n_ev; i++) { if (h.out.ev[i].code == MSN_EV_FINISHED) { total = h.out.ev[i].x; } }
    CHECK(total > 100.0f && total < 400.0f);
    printf("    rect10 in the ideal world: finished after %.0f s\n", (double)total);
    CHECK(h.out.cmd == MC_HOLD);
    steps_w(&h, 99);
    CHECK(msn_mode(&h.m) == MSN_AUTO);
    clr(&h);
    steps_w(&h, 3);                                                /* 2 s after FINISHED -> IDLE, EN low */
    CHECK(msn_mode(&h.m) == MSN_IDLE && cmd(&h, MC_DISABLE));
}

static void interlock_recover(void)
{
    h_t h;
    h_init(&h);
    to_drive(&h);
    steps(&h, 150);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
    h.in.interlock = true;
    h.in.gnd_r = GND_TOO_CLOSE;
    clr(&h);
    world(&h);
    step(&h);                                                    /* REQ-MSN-05: before the segment logic */
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER && h.out.cmd == MC_BRAKE);
    steps(&h, 3);
    CHECK(!cmd(&h, MC_MOVE));                                    /* waits for standstill */
    h.in.est.flags = EKF_STILL;
    step(&h);
    CHECK(h.out.cmd == MC_MOVE && h.out.D < -0.099f && h.out.D > -0.101f);
    steps(&h, 5);
    h.in.interlock = false;
    h.in.drv_ev = DRV_EV_DONE;
    step(&h);
    h.in.drv_ev = DRV_EV_NONE;
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
    steps(&h, 2);
    CHECK_NEAR(h.out.y_off, 0.05, 1e-6);                         /* away from the tripped right side: left */
    for (int i = 0; i < 400; i++) { world(&h); step(&h); }       /* held for 2 m ... */
    CHECK(h.in.s_enc > 2.0f && h.out.y_off > 0.0f && h.out.y_off <= 0.05f);
    for (int i = 0; i < 400; i++) { world(&h); step(&h); }       /* ... faded over the next 2 m (D-101) */
    CHECK(h.in.s_enc > 4.0f);
    CHECK(h.out.y_off == 0.0f);

    /* interlock persists after backing -> F_GND_INTERLOCK, brake */
    h.in.interlock = true;
    h.in.gnd_l = GND_TOO_CLOSE; h.in.gnd_r = GND_FAR;
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
    h.in.est.flags = EKF_STILL;
    steps(&h, 2);
    h.in.drv_ev = DRV_EV_DONE;
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.fault == F_GND_INTERLOCK && h.out.cmd == MC_BRAKE);

    /* the 4th recovery on one segment is a fault; the left side tripped biases to the right */
    h_init(&h);
    to_drive(&h);
    for (int k = 1; k <= 4; k++) {
        steps(&h, 5);
        h.in.interlock = true;
        h.in.gnd_l = GND_TOO_CLOSE;
        world(&h);
        step(&h);
        if (k == 4) { break; }
        CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
        h.in.est.flags = EKF_STILL;
        step(&h);
        h.in.interlock = false;
        h.in.drv_ev = DRV_EV_DONE;
        step(&h);
        h.in.drv_ev = DRV_EV_NONE;
        CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
        step(&h);
        CHECK_NEAR(h.out.y_off, -0.05, 1e-6);
    }
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.fault == F_GND_INTERLOCK);

    /* FINAL and TURN react to the interlock too */
    h_init(&h);
    to_auto(&h);
    CHECK(run_until(&h, MSN_AUTO_FINAL, 3000));
    h.in.interlock = true;
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
    h_init(&h);
    to_auto(&h);
    CHECK(run_until(&h, MSN_AUTO_TURN, 8000));
    h.in.interlock = true;
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
}

/* D-84: the left side is blind, the EKF cross-track limit gnd_ey_max stands in for it (and backs up the right) */
static void ey_limit(void)
{
    h_t h;
    const float lim = par()->gnd_ey_max;
    h_init(&h);
    to_drive(&h);
    steps_w(&h, 100);
    h.in.est.x[1] = lim - 0.01f;                                 /* inside the limit: no reaction */
    steps_w(&h, 3);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE && !seen(&h, MSN_AUTO_RECOVER));
    h.in.est.x[1] = lim + 0.01f;                                 /* left of the path line (leg 1 heads +x) */
    clr(&h);
    world(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER && h.out.cmd == MC_BRAKE);
    h.in.est.flags = EKF_STILL;
    step(&h);
    CHECK(h.out.cmd == MC_MOVE);
    h.in.est.x[1] = 0.10f;                                       /* back inside after the move */
    h.in.drv_ev = DRV_EV_DONE;
    step(&h);
    h.in.drv_ev = DRV_EV_NONE;
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
    steps(&h, 2);
    CHECK_NEAR(h.out.y_off, -0.05, 1e-6);                        /* away from the tripped left side: right */

    h_init(&h);                                                  /* right of the path line: bias to the left */
    to_drive(&h);
    steps_w(&h, 100);
    h.in.est.x[1] = -(lim + 0.01f);
    world(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
    h.in.est.flags = EKF_STILL;
    step(&h);
    h.in.est.x[1] = -0.10f;
    h.in.drv_ev = DRV_EV_DONE;
    step(&h);
    h.in.drv_ev = DRV_EV_NONE;
    steps(&h, 2);
    CHECK_NEAR(h.out.y_off, 0.05, 1e-6);

    h_init(&h);                                                  /* still outside after backing: F_GND_INTERLOCK */
    to_drive(&h);
    steps_w(&h, 100);
    h.in.est.x[1] = lim + 0.05f;
    world(&h);
    step(&h);
    h.in.est.flags = EKF_STILL;
    step(&h);
    h.in.drv_ev = DRV_EV_DONE;
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.fault == F_GND_INTERLOCK);

    h_init(&h);                                                  /* only while driving a LINE/ARC in AUTO */
    msn_request(&h.m, MSN_REQ_MANUAL);
    step(&h);
    h.in.est.x[1] = lim + 0.1f;
    clr(&h);
    steps(&h, 3);
    CHECK(msn_mode(&h.m) == MSN_MANUAL && !cmd(&h, MC_BRAKE));
}

/* msn_apply is the one mapping of msn_out_t to drv calls (app and SIL); msn_sig_perp feeds msn_in_t.sig_perp */
static void apply_and_sig(void)
{
    drv_t d;
    msn_out_t o;
    const drv_meas_t m0 = { .t_us = 20000U, .u_bat_v = 12.0f };
    drv_out_t dout;
    drv_init(&d);
    drv_step(&d, &m0, &dout);                                    /* drv wants a first sample before a move */
    memset(&o, 0, sizeof o);
    o.cmd = MC_HOLD;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_HOLD);
    o.cmd = MC_VEL; o.v = 0.2f; o.w = 0.1f;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_VEL);
    o.cmd = MC_BRAKE;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_HOLD);
    o.cmd = MC_MOVE; o.D = -0.1f; o.v = 0.3f; o.t_acc = 1.0f; o.t_dec = 1.0f;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_MOVE);
    CHECK(msn_apply(&o, &d) == ST_STATE);                        /* busy: reported, not an error of the caller */
    o.cmd = MC_STOP;
    CHECK(msn_apply(&o, &d) == ST_OK);
    drv_init(&d);
    drv_step(&d, &m0, &dout);
    o.cmd = MC_HOLD;
    (void)msn_apply(&o, &d);
    o.cmd = MC_MOVE_FROM; o.D = 1.0f; o.v0 = 0.0f; o.v = 0.3f; o.a_acc = 0.3f; o.a_dec = 0.3f;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_MOVE);
    drv_init(&d);
    drv_step(&d, &m0, &dout);
    o.cmd = MC_HOLD;
    (void)msn_apply(&o, &d);
    o.cmd = MC_TURN_ENC; o.D = 1.0f; o.w = 0.8f; o.t_acc = 0.4f;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_TURN_ENC);
    o.cmd = MC_DISABLE;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_DISABLED);
    o.cmd = MC_NONE;
    CHECK(msn_apply(&o, &d) == ST_OK && drv_status(&d).mode == DRV_DISABLED);

    h_t h;
    h_init(&h);
    ekf_out_t e;
    memset(&e, 0, sizeof e);
    e.P_diag[0] = 0.0009f;
    e.P_diag[1] = 0.0004f;
    CHECK(msn_sig_perp(&h.m, &e) == 0.0f);                       /* not in AUTO */
    to_drive(&h);
    CHECK_NEAR(msn_sig_perp(&h.m, &e), 0.02, 1e-6);              /* leg 1 heads +x: the normal is y */
    e.x[2] = 1.57079633f;
    CHECK_NEAR(msn_sig_perp(&h.m, &e), 0.02, 1e-6);              /* the frame is the segment's, not the vehicle's */
}

/* D-83: the BENCH reflex rule, now in msn */
static void bench_reflex_rule(void)
{
    h_t h;
    h_init(&h);
    msn_request(&h.m, MSN_REQ_BENCH);
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_BENCH);
    h.in.reflex = true;
    h.in.drv_mode = DRV_MOVE;
    h.in.v_whl[0] = h.in.v_whl[1] = 0.3f;
    h.in.fwd_r_m = 0.25f;
    h.in.fwd_d_stop_m = 0.27f;
    h.in.est.flags = 0U;
    clr(&h);
    step(&h);
    CHECK(h.out.cmd != MC_BRAKE && msn_mode(&h.m) == MSN_BENCH);     /* fwd_reflex_bench = 0: BENCH as specified */
    CHECK(par_set(637U, 1.0f) == ST_OK);
    step(&h);
    CHECK(h.out.cmd == MC_BRAKE && ev(&h, MSN_EV_BENCH_REFLEX));
    CHECK_NEAR(h.out.ev[0].x, 0.3, 1e-6);
    CHECK_NEAR(h.out.ev[0].y, 0.25, 1e-6);
    CHECK_NEAR(h.out.ev[0].z, 0.27, 1e-6);
    h.in.drv_mode = DRV_HOLD;                                    /* braked, still rolling: no second report */
    clr(&h);
    step(&h);
    CHECK(!ev(&h, MSN_EV_BENCH_REFLEX_STOP) && msn_mode(&h.m) == MSN_BENCH);
    h.in.v_whl[0] = h.in.v_whl[1] = 0.0f;
    h.in.fwd_r_m = 0.22f;
    step(&h);
    CHECK(ev(&h, MSN_EV_BENCH_REFLEX_STOP) && msn_mode(&h.m) == MSN_IDLE);
    CHECK_NEAR(h.out.ev[0].x, 0.25, 1e-6);                       /* r0 at the brake, r at rest */
    CHECK_NEAR(h.out.ev[0].y, 0.22, 1e-6);
    h.in.est.flags = EKF_STILL;
    steps(&h, 2);
    CHECK(cmd(&h, MC_DISABLE));

    h_init(&h);                                                  /* not for HOLD, reversing, slow, or a different mode */
    CHECK(par_set(637U, 1.0f) == ST_OK);
    msn_request(&h.m, MSN_REQ_BENCH);
    step(&h);
    h.in.reflex = true;
    h.in.v_whl[0] = h.in.v_whl[1] = 0.3f;
    h.in.drv_mode = DRV_HOLD;
    clr(&h);
    step(&h);
    CHECK(!cmd(&h, MC_BRAKE));
    h.in.drv_mode = DRV_MOVE;
    h.in.v_whl[0] = h.in.v_whl[1] = -0.3f;
    step(&h);
    CHECK(!cmd(&h, MC_BRAKE));
    h.in.v_whl[0] = h.in.v_whl[1] = 0.005f;
    step(&h);
    CHECK(!cmd(&h, MC_BRAKE) && !ev(&h, MSN_EV_BENCH_REFLEX));
    h_init(&h);
    msn_request(&h.m, MSN_REQ_MANUAL);
    step(&h);
    h.in.reflex = true;
    h.in.drv_mode = DRV_MOVE;
    h.in.v_whl[0] = h.in.v_whl[1] = 0.3f;
    clr(&h);
    step(&h);
    CHECK(!ev(&h, MSN_EV_BENCH_REFLEX));
}

static void reflex(void)
{
    h_t h;
    h_init(&h);
    to_drive(&h);
    steps(&h, 100);
    h.in.reflex = true;
    h.in.v_limit = 0.25f;
    clr(&h);
    world(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_STOP && h.out.cmd == MC_BRAKE && ev(&h, MSN_EV_OBSTACLE));
    h.in.est.flags = 0U;
    steps(&h, 5);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_STOP);                /* waits for standstill */
    h.in.est.flags = EKF_STILL;
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT);
    clr(&h);
    steps(&h, 500);                                              /* 10 s: an event, no state change */
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && ev(&h, MSN_EV_OBST_WAIT));
    h.in.reflex = false;
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
    world(&h);
    steps(&h, 100);
    CHECK(h.out.cmd == MC_VEL && h.out.v <= 0.25f + 1e-6f);      /* fwd_v_limit respected */

    /* in FINAL: stop, wait, resume re-plans the final stop with the new remaining distance */
    h_init(&h);
    to_auto(&h);
    CHECK(run_until(&h, MSN_AUTO_FINAL, 3000));
    h.in.reflex = true;
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_STOP && h.out.cmd == MC_BRAKE);
    h.in.est.x[0] = 9.8f;                                        /* braked 0.1 m further than planned */
    steps_w(&h, 3);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT);
    h.in.reflex = false;
    clr(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_FINAL && cmd(&h, MC_MOVE_FROM));
    CHECK_NEAR(h.out.D, 0.2, 0.01);
    CHECK(h.out.v0 < 0.05f);                                     /* restarts from rest */
}

static void stop_resume(void)
{
    h_t h;
    h_init(&h);
    to_drive(&h);
    steps(&h, 50);
    msn_request(&h.m, MSN_REQ_STOP);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_STOPPED && h.out.cmd == MC_STOP);
    steps(&h, 20);
    CHECK(msn_state(&h.m) == MSN_AUTO_STOPPED);
    msn_request(&h.m, MSN_REQ_AUTO);                             /* resume the interrupted state */
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE && h.out.cmd == MC_VEL);
    CHECK(h.out.v < 0.05f);                                      /* from rest */
    msn_request(&h.m, MSN_REQ_STOP);
    step(&h);
    msn_request(&h.m, MSN_REQ_IDLE);
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_IDLE && msn_state(&h.m) == MSN_AUTO_NONE && h.out.cmd == MC_STOP);

    h_init(&h);                                                  /* during INIT, and in a waypoint hold */
    to_auto(&h);
    steps(&h, 10);
    msn_request(&h.m, MSN_REQ_STOP);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_STOPPED);
    msn_request(&h.m, MSN_REQ_AUTO);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_INIT);
    h_init(&h);
    to_auto(&h);
    CHECK(run_until(&h, MSN_AUTO_HOLD, 4000));
    steps(&h, 100);
    msn_request(&h.m, MSN_REQ_STOP);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_STOPPED);
    msn_request(&h.m, MSN_REQ_AUTO);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_HOLD);
}

static void pause_and_nonstop(void)
{
    static const seg_t C2[4] = {
        { SEG_LINE, { .line = { 0.0f, 0.0f, 2.0f, 0.0f } }, 0.3f, 0.6f, 0.6f, BND_NONE, BND_NONE, 0, 0, 0, 0 },
        { SEG_LINE, { .line = { 2.0f, 0.0f, 4.0f, 0.0f } }, 0.3f, 0.6f, 0.6f, BND_NONE, BND_NONE, 0, SEG_F_STOP_AT_END, 0, 0 },
        { SEG_PAUSE, { .pause = { 1.0f } }, 0.0f, 0.0f, 0.0f, BND_NONE, BND_NONE, 0, 0, 0, 0 },
        { SEG_FINISH, { .turn = { 0.0f } }, 0.0f, 0.0f, 0.0f, BND_NONE, BND_NONE, 0, 0, 0, 0 },
    };
    static const course_t c2 = { "t_msn", "", 0.0f, 0.0f, 0.0f, C2, 4U, NULL, 0U };
    h_t h;
    h_init(&h);
    h.m.course = &c2;
    h.m.course_ok = true;
    to_drive(&h);
    clr(&h);
    float v_at_join = 0.0f;
    for (int i = 0; i < 2000 && h.m.seg == 0U; i++) { world(&h); step(&h); v_at_join = h.out.v; }
    CHECK(h.m.seg == 1U && msn_state(&h.m) == MSN_AUTO_DRIVE);
    CHECK(!seen(&h, MSN_AUTO_FINAL) && !seen(&h, MSN_AUTO_HOLD));  /* no stop in between */
    CHECK(v_at_join > 0.25f && h.out.v > 0.25f);                   /* speed carried over */
    CHECK(run_until(&h, MSN_AUTO_PAUSE, 2000));
    CHECK(h.m.seg == 2U && h.out.cmd == MC_HOLD);
    steps(&h, 49);
    CHECK(msn_state(&h.m) == MSN_AUTO_PAUSE);
    CHECK(run_until(&h, MSN_AUTO_FINISHED, 3));
    CHECK(h.m.seg == 3U && ev(&h, MSN_EV_FINISHED));
    clr(&h);
    steps(&h, 105);
    CHECK(msn_mode(&h.m) == MSN_IDLE && cmd(&h, MC_DISABLE));
}

static void preturn_wait(void)
{
    static const seg_t C3[4] = {
        { SEG_LINE, { .line = { 0.0f, 0.0f, 2.0f, 0.0f } }, 0.3f, 0.6f, 0.6f, BND_NONE, BND_NONE, 0, SEG_F_STOP_AT_END, 0, 0 },
        { SEG_TURN, { .turn = { 1.57079633f } }, 0.0f, 0.0f, 0.0f, BND_NONE, BND_NONE, 0, 0, 0, 0 },
        { SEG_LINE, { .line = { 2.0f, 0.0f, 2.0f, 2.0f } }, 0.3f, 0.6f, 0.6f, BND_NONE, BND_NONE, 0, SEG_F_STOP_AT_END, 0, 0 },
        { SEG_FINISH, { .turn = { 0.0f } }, 0.0f, 0.0f, 0.0f, BND_NONE, BND_NONE, 0, 0, 0, 0 },
    };
    static const course_t c3 = { "t_msn3", "", 0.0f, 0.0f, 0.0f, C3, 4U, NULL, 0U };
    h_t h;
    h_init(&h);
    h.m.course = &c3;
    h.m.course_ok = true;
    to_auto(&h);
    CHECK(run_until(&h, MSN_AUTO_PRETURN, 3000));                /* straight from the final stop */
    CHECK(h.out.cmd == MC_HOLD);
    int n = 0;
    while (msn_state(&h.m) == MSN_AUTO_PRETURN && n < 200) { world(&h); step(&h); n++; }
    CHECK(msn_state(&h.m) == MSN_AUTO_TURN);
    CHECK(n >= 50 && n <= 53);                                   /* msn_preturn_s = 1 s of standstill */
    h.in.est.flags = 0U;                                         /* moving: no turn */
    h.m.st = MSN_AUTO_PRETURN;
    steps(&h, 100);
    CHECK(msn_state(&h.m) == MSN_AUTO_PRETURN);
}

static void turn_without_imu(void)
{
    h_t h;
    h_init(&h);
    h.in.feat_imu = false;
    to_auto(&h);
    clr(&h);
    CHECK(run_until(&h, MSN_AUTO_TURN, 8000));
    CHECK(h.out.cmd == MC_TURN_ENC);
    CHECK_NEAR(h.out.D, 1.5708, 0.01);
    CHECK_NEAR(h.out.w, par()->nav_turn_w, 1e-6);
    CHECK_NEAR(h.out.t_acc, par()->nav_turn_ta, 1e-6);
    CHECK(run_until(&h, MSN_AUTO_DRIVE, 200));                   /* DRV_EV_DONE ends the turn */
    CHECK(h.m.seg == 3U);
}

static void degraded_by(int kind)
{
    h_t h;
    h_init(&h);
    CHECK(par_set(808U, 0.20f) == ST_OK);                        /* the mechanism; the vehicle default is 0.30 (D-98) */
    to_drive(&h);
    steps(&h, 100);
    CHECK(h.out.v > 0.25f);
    h.in.s_enc += 31.0f;                                         /* 30 m without a reference ... */
    h.in.sig_perp = 0.1f;
    step(&h);
    CHECK(h.out.v > 0.25f);                                      /* ... but sigma still small: no change */
    h.in.sig_perp = 0.4f;                                        /* ... and sigma large: REQ-MSN-04 */
    step(&h);
    CHECK_NEAR(h.out.v, par()->msn_v_degraded, 1e-6);
    steps(&h, 50);
    CHECK(h.out.v <= par()->msn_v_degraded + 1e-6f);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);                    /* no state change */
    h.in.est.n_acc[kind]++;                                      /* the next accepted reference (edge, face, heading, point) clears it */
    world(&h);
    steps(&h, 60);
    CHECK(h.out.v > 0.25f);
}

static void degraded(void)
{
    static const int KIND[4] = { EKF_U_EDGE, EKF_U_FACE, EKF_U_HEADING, EKF_U_POINT };
    for (int i = 0; i < 4; i++) { degraded_by(KIND[i]); }
}

static void faults_in_auto(void)
{
    h_t h;
    h_init(&h);
    to_drive(&h);
    h.in.fwd_stale = true;                                       /* F_FWD_STALE: controlled stop */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.fault == F_FWD_STALE && h.out.cmd == MC_STOP);
    h_init(&h);
    to_drive(&h);
    h.in.imu_alive = false;                                      /* §11 F_IMU_TIMEOUT: R3 in AUTO (brake) */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.fault == F_IMU_TIMEOUT && h.out.cmd == MC_BRAKE);
    h_init(&h);
    to_drive(&h);
    h.in.feat_imu = false;                                       /* FEAT_IMU 0: no IMU, no fault */
    h.in.imu_alive = false;
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_AUTO);
    h_init(&h);
    to_drive(&h);
    h.in.fault_reaction = R3;                                    /* R3: brake */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.cmd == MC_BRAKE && h.out.fault == F_NONE);
    h_init(&h);
    to_drive(&h);
    h.in.fault_reaction = R2;
    h.in.reflex = true;                                          /* the fault wins over the reflex */
    step(&h);
    CHECK(msn_mode(&h.m) == MSN_FAULT && h.out.cmd == MC_STOP);
}

static void manual_and_bench(void)
{
    h_t h;
    h_init(&h);
    msn_request(&h.m, MSN_REQ_MANUAL);
    step(&h);
    msn_manual(&h.m, 1.0f, 5.0f, h.in.t_ms);                     /* clamped to msn_man_v_max / w_max */
    step(&h);
    CHECK(h.out.cmd == MC_VEL);
    CHECK_NEAR(h.out.v, 0.40, 1e-6); CHECK_NEAR(h.out.w, 1.5, 1e-6);
    msn_manual(&h.m, -1.0f, -5.0f, h.in.t_ms);
    step(&h);
    CHECK_NEAR(h.out.v, -0.40, 1e-6); CHECK_NEAR(h.out.w, -1.5, 1e-6);

    h.in.reflex = true;                                          /* blocks forward only */
    msn_manual(&h.m, 0.3f, 1.0f, h.in.t_ms);
    step(&h);
    CHECK(h.out.v == 0.0f && h.out.w == 1.0f);
    msn_manual(&h.m, -0.3f, -1.0f, h.in.t_ms);
    step(&h);
    CHECK_NEAR(h.out.v, -0.3, 1e-6); CHECK_NEAR(h.out.w, -1.0, 1e-6);
    h.in.reflex = false;
    h.in.fwd_stale = true;                                       /* F_FWD_STALE in MANUAL: R1, 0.15 m/s */
    msn_manual(&h.m, 0.3f, 0.0f, h.in.t_ms);
    step(&h);
    CHECK_NEAR(h.out.v, 0.15, 1e-6);
    CHECK(msn_mode(&h.m) == MSN_MANUAL);
    h.in.fwd_stale = false;

    h.in.interlock = true;                                       /* brake, then only motion away */
    h.in.gnd_r = GND_TOO_CLOSE;
    msn_manual(&h.m, 0.3f, -1.0f, h.in.t_ms);
    step(&h);
    CHECK(h.out.cmd == MC_BRAKE);
    msn_manual(&h.m, 0.3f, -1.0f, h.in.t_ms);
    step(&h);
    CHECK(h.out.cmd == MC_VEL && h.out.v == 0.0f && h.out.w == 0.0f);   /* towards the right: refused */
    msn_manual(&h.m, -0.2f, 1.0f, h.in.t_ms);
    step(&h);
    CHECK_NEAR(h.out.v, -0.2, 1e-6); CHECK_NEAR(h.out.w, 1.0, 1e-6);
    h.in.interlock = false;

    clr(&h);                                                     /* heartbeat: 0.5 s without a frame */
    steps(&h, 23);
    CHECK(!cmd(&h, MC_STOP));
    steps(&h, 4);
    CHECK(cmd(&h, MC_STOP) && h.n_ev[MSN_EV_MAN_TIMEOUT] == 1U);
    steps(&h, 20);
    CHECK(h.n_ev[MSN_EV_MAN_TIMEOUT] == 1U);                     /* once */
    msn_manual(&h.m, 0.2f, 0.0f, h.in.t_ms);                     /* the next valid command resumes */
    step(&h);
    CHECK(h.out.cmd == MC_VEL && h.out.v == 0.2f);
    msn_manual(&h.m, NAN, INFINITY, h.in.t_ms);                  /* never trusted */
    step(&h);
    CHECK(h.out.v == 0.0f && h.out.w == 0.0f);

    h_init(&h);                                                  /* BENCH: interlock only with gnd_interlock_bench */
    msn_request(&h.m, MSN_REQ_BENCH);
    step(&h);
    h.in.interlock = true;
    clr(&h);
    step(&h);
    CHECK(!cmd(&h, MC_BRAKE));
    h.in.interlock = false;
    step(&h);
    CHECK(par_set(620, 1.0f) == ST_OK);
    h.in.interlock = true;
    step(&h);
    CHECK(h.out.cmd == MC_BRAKE);
}

/* The DRIVE frame as app_cmd.c hands it to msn: payload -> v mm/s, w mrad/s -> m/s, rad/s (§8.4), 5 Hz heartbeat */
static void drive_frame(void)
{
    h_t h;
    h_init(&h);
    msn_request(&h.m, MSN_REQ_MANUAL);
    step(&h);
    uint8_t p[5];
    proto_drive_t d = { 300, -500, 0U }, r;
    CHECK(proto_pack_drive(&d, p) == 5U && proto_unpack_drive(p, 5U, &r));
    msn_manual(&h.m, (float)r.v * 1.0e-3f, (float)r.w * 1.0e-3f, h.in.t_ms);
    step(&h);
    CHECK(h.out.cmd == MC_VEL);
    CHECK_NEAR(h.out.v, 0.3, 1e-6); CHECK_NEAR(h.out.w, -0.5, 1e-6);
    for (int k = 0; k < 100; k++) {                              /* 2 s at 50 Hz, a DRIVE every 0.2 s: no timeout */
        if (k % 10 == 0) { msn_manual(&h.m, 0.3f, -0.5f, h.in.t_ms); }
        step(&h);
        CHECK(h.out.cmd == MC_VEL);
    }
    CHECK(h.n_ev[MSN_EV_MAN_TIMEOUT] == 0U);
    d = (proto_drive_t){ 900, 4000, 0U };                        /* clamped to 0.40 m/s and 1.5 rad/s */
    CHECK(proto_pack_drive(&d, p) == 5U && proto_unpack_drive(p, 5U, &r));
    msn_manual(&h.m, (float)r.v * 1.0e-3f, (float)r.w * 1.0e-3f, h.in.t_ms);
    step(&h);
    CHECK_NEAR(h.out.v, 0.4, 1e-6); CHECK_NEAR(h.out.w, 1.5, 1e-6);
    steps(&h, 27);                                               /* heartbeat lost: more than 0.5 s -> stop, once */
    CHECK(h.n_ev[MSN_EV_MAN_TIMEOUT] == 1U && cmd(&h, MC_STOP) && msn_mode(&h.m) == MSN_MANUAL);
    msn_manual(&h.m, 0.2f, 0.0f, h.in.t_ms);                     /* the next DRIVE resumes */
    step(&h);
    CHECK(h.out.cmd == MC_VEL);
    CHECK_NEAR(h.out.v, 0.2, 1e-6);
}

/* ---- phase 6: AUTO_OBST_WAIT plans, AUTO_EVADE passes the obstacle ---- */
static seg_t g_seg[16];
static course_t g_course;

/* rect10 with a 1.0 m corridor on both sides: the 0.60 m of leg 1 leaves no room for any evasion (margins 0.375 m) */
static void wide_course(h_t *h, uint8_t extra_flags)
{
    const course_t *c = map_course();
    memcpy(g_seg, c->seg, c->n_seg * sizeof g_seg[0]);
    g_seg[0].w_left = g_seg[0].w_right = 1.0f;
    g_seg[0].flags |= extra_flags;
    g_course = *c;
    g_course.seg = g_seg;
    h->m.course = &g_course;
    h->m.course_ok = (map_validate(&g_course) == ST_OK);
}

/* World-fixed obstacle: a face at x = g_ox spanning y = g_ylo..g_yhi. Points within +-20 deg and 0.9 m of the
 * body x axis are reported in the body frame (the sensors); the reflex is set while one is closer than 0.7 m
 * from the axle (0.5 m from the sensors) and stays latched until none is (fwd clears after 0.5 s: ignored). */
static float g_ox, g_ylo, g_yhi;

static void owld(h_t *h)
{
    world(h);
    const float c = cosf(h->in.est.x[2]), sn = sinf(h->in.est.x[2]);
    uint8_t n = 0U;
    bool near = false;
    for (uint8_t i = 0U; i < 2U; i++) {
        const float dx = g_ox - h->in.est.x[0], dy = ((i == 0U) ? g_ylo : g_yhi) - h->in.est.x[1];
        const float bx = c * dx + sn * dy, by = -sn * dx + c * dy;
        if (bx > 0.1f && bx < 0.9f && fabsf(atan2f(by, bx)) < 0.35f) {
            h->in.obst[n++] = (fwd_pt_t){ atan2f(by, bx), hypotf(bx, by) };
            if (bx < 0.7f) { near = true; }
        }
    }
    h->in.n_obst = n;
    h->in.reflex = near;
}

static void owld_steps(h_t *h, int n) { for (int i = 0; i < n; i++) { owld(h); step(h); } }

/* drive 100 ticks, then the obstacle 0.6 m ahead of the axle trips the reflex; stopped in OBST_WAIT */
static float g_evd_en = 1.0f;                                    /* 759 evd_en for to_wait (D-93, default 0) */

static void to_wait(h_t *h, float y_lo, float y_hi, uint8_t extra_flags)
{
    h_init(h);
    CHECK(par_set(759, g_evd_en) == ST_OK);
    wide_course(h, extra_flags);
    to_drive(h);
    steps_w(h, 100);
    h->in.v_limit = 0.25f;
    h->in.gnd_r = GND_FAR;                                       /* S2 on the path; left stays UNKNOWN (D-70) */
    g_ox = h->in.est.x[0] + 0.6f;
    g_ylo = y_lo;
    g_yhi = y_hi;
    clr(h);
    owld(h);
    step(h);
    CHECK(msn_state(&h->m) == MSN_AUTO_OBST_STOP);
    h->in.est.flags = EKF_STILL;
    owld_steps(h, 5);
    CHECK(msn_state(&h->m) == MSN_AUTO_OBST_WAIT);
}

/* D-93: evd_en 0 (the default) waits in OBST_WAIT as phase 3 and resumes when the reflex clears, no offset */
static void evade_off(void)
{
    h_t h;
    g_evd_en = 0.0f;
    to_wait(&h, 0.0f, 0.0f, 0U);
    CHECK(par()->evd_en == 0.0f);
    owld_steps(&h, 300);                                            /* 6 s, twice msn_obst_wait_s */
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && !seen(&h, MSN_AUTO_EVADE));
    CHECK(h.m.evd.st == EVD_NONE && !evd_active(&h.m.evd));
    g_ox = h.in.est.x[0] + 5.0f;                                    /* obstacle gone: reflex clears */
    bool off = true;
    for (int i = 0; i < 100; i++) { owld_steps(&h, 1); off = off && h.out.y_off == 0.0f && !evd_active(&h.m.evd); }
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE && off && !seen(&h, MSN_AUTO_EVADE));

    g_evd_en = 1.0f;                                                /* a plan made with evd_en 1, switched off while waiting */
    to_wait(&h, 0.0f, 0.0f, 0U);
    owld_steps(&h, 60);
    CHECK(h.m.evd.st == EVD_PLANNED);
    CHECK(par_set(759, 0.0f) == ST_OK);
    owld_steps(&h, 1);
    CHECK(h.m.evd.st == EVD_NONE && !evd_active(&h.m.evd));
    owld_steps(&h, 300);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && !seen(&h, MSN_AUTO_EVADE));
}

static void evade(void)
{
    h_t h;
    to_wait(&h, 0.0f, 0.0f, 0U);

    REQ("REQ-MSN-01, REQ-EVD-01: OBST_WAIT plans each tick, EVADE only after msn_obst_wait_s (3 s)");
    owld_steps(&h, 120);                                            /* 2.4 s */
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && !seen(&h, MSN_AUTO_EVADE));
    CHECK(h.m.evd.st == EVD_PLANNED && h.m.evd.y_cmd < -0.3f);   /* right only: left is UNKNOWN */
    owld_steps(&h, 60);
    CHECK(seen(&h, MSN_AUTO_EVADE));

    REQ("REQ-MSN-01, REQ-EVD-02: EVADE drives at v <= fwd_v_slow with y_off from evd, returns to DRIVE when evd is inactive");
    /* the reflex is set on entry and while the box is still in view; D-6xx proposal: EVADE ignores the latch */
    float ymin = 0.0f, vmax = 0.0f;
    bool in_ev = false, bad = false;
    for (int i = 0; i < 1500 && !(in_ev && msn_state(&h.m) == MSN_AUTO_DRIVE); i++) {
        owld(&h);
        step(&h);
        if (msn_state(&h.m) == MSN_AUTO_EVADE) {
            in_ev = true;
            ymin = fminf(ymin, h.out.y_off);
            vmax = fmaxf(vmax, h.out.v);
        }
        bad = bad || seen(&h, MSN_AUTO_RECOVER);
    }
    CHECK(in_ev && msn_state(&h.m) == MSN_AUTO_DRIVE && !evd_active(&h.m.evd));
    CHECK(ymin < -0.3f && vmax <= par()->fwd_v_slow + 1e-6f && !bad);
    owld_steps(&h, 100);
    CHECK_NEAR(h.out.y_off, 0.0, 0.02);

    REQ("REQ-MSN-05, REQ-EVD-02: in EVADE a point inside the swept width closer than d_stop holds v at 0 (nav keeps turning), OBST_STOP after 60 deg");
    to_wait(&h, 0.0f, 0.0f, 0U);
    for (int i = 0; i < 400 && msn_state(&h.m) != MSN_AUTO_EVADE; i++) { owld_steps(&h, 1); }
    owld_steps(&h, 30);
    CHECK(msn_state(&h.m) == MSN_AUTO_EVADE && h.out.y_off < -0.02f && h.in.n_obst > 0U);
    h.in.fwd_d_stop_m = 5.0f;                                    /* a point ahead is inside d_stop */
    owld(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_EVADE && h.out.cmd == MC_VEL && h.out.v == 0.0f);
    h.in.est.x[2] = -1.2f;                                       /* turned by more than 60 deg and still blocked */
    owld(&h);
    h.in.fwd_d_stop_m = 5.0f;
    h.in.n_obst = 1U;
    h.in.obst[0] = (fwd_pt_t){ 0.0f, 0.5f };
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_STOP && h.out.cmd == MC_BRAKE);
    CHECK(evd_active(&h.m.evd) && h.m.evd.y_off < -0.02f);       /* not reset */
    h.in.fwd_d_stop_m = 0.0f;
    g_ox = 100.0f;                                               /* obstacle gone: reflex clear, DRIVE goes on, evd keeps stepping */
    owld_steps(&h, 6);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
    owld_steps(&h, 1500);
    CHECK(!evd_active(&h.m.evd) && !seen(&h, MSN_AUTO_RECOVER));

    REQ("REQ-MSN-05: in EVADE the interlock goes to RECOVER");
    to_wait(&h, 0.0f, 0.0f, 0U);
    owld_steps(&h, 200);
    CHECK(msn_state(&h.m) == MSN_AUTO_EVADE);
    h.in.interlock = true;
    owld(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);

    REQ("REQ-MSN-01, REQ-EVD-02, D-6xx proposal: with evd_back_m the vehicle backs off first, then evades");
    to_wait(&h, 0.0f, 0.0f, 0U);
    CHECK(par_set(758, 0.6f) == ST_OK);
    for (int i = 0; i < 400 && msn_state(&h.m) != MSN_AUTO_EVADE; i++) { owld_steps(&h, 1); }
    CHECK(msn_state(&h.m) == MSN_AUTO_EVADE);
    CHECK(cmd(&h, MC_MOVE));                                     /* the back-off, issued in the entry tick */
    owld_steps(&h, 20);
    CHECK(msn_state(&h.m) == MSN_AUTO_EVADE && h.out.cmd == MC_NONE && h.m.evd.y_off == 0.0f);   /* waits for drv */
    h.in.drv_ev = DRV_EV_DONE;
    step(&h);
    owld_steps(&h, 20);
    CHECK(h.out.cmd == MC_VEL && h.m.evd.y_off < 0.0f);          /* the evasion starts */
    CHECK(par_set(758, 0.0f) == ST_OK);

    REQ("REQ-EVD-03: NO_EVADE segment, no obstacle point, or no free value: OBST_WAIT keeps waiting");
    to_wait(&h, 0.0f, 0.0f, SEG_F_NO_EVADE);
    owld_steps(&h, 600);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && h.m.evd.st == EVD_GUARD && !seen(&h, MSN_AUTO_EVADE));
    to_wait(&h, 0.0f, 0.0f, 0U);
    for (int i = 0; i < 600; i++) {                              /* points across the whole corridor */
        world(&h);
        h.in.reflex = true;
        h.in.obst[0] = (fwd_pt_t){ atan2f(-0.9f, 0.6f), hypotf(0.6f, 0.9f) };
        h.in.obst[1] = (fwd_pt_t){ atan2f(0.9f, 0.6f), hypotf(0.6f, 0.9f) };
        h.in.n_obst = 2U;
        step(&h);
    }
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && h.m.evd.st == EVD_BLOCKED && !seen(&h, MSN_AUTO_EVADE));
    to_wait(&h, 0.0f, 0.0f, 0U);
    for (int i = 0; i < 600; i++) { world(&h); h.in.reflex = true; h.in.n_obst = 0U; step(&h); }   /* reflex, no point */
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && h.m.evd.st == EVD_NONE);
    h.in.reflex = false;
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);

    REQ("REQ-EVD-02, D-70: a left side that is UNKNOWN is never used; with the right at its edge there is no plan");
    to_wait(&h, 0.1f, 0.1f, 0U);                                 /* left of the path: the free value right of it is -0.275 */
    owld_steps(&h, 200);
    CHECK(seen(&h, MSN_AUTO_EVADE) && h.m.evd.y_cmd < -0.2f);
    to_wait(&h, 0.0f, 0.0f, 0U);
    h.in.gnd_r = GND_NOMINAL;
    owld_steps(&h, 300);
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_WAIT && h.m.evd.st == EVD_BLOCKED);
}

/* ---- D-103: evasion planned while driving ---- */
static void evade_flying(void)
{
    h_t h;
    REQ("D-103: evd_fly_range 1.0 m: the box at 0.9 m is passed at speed, no stop, no back-off, back on the path");
    h_init(&h);
    CHECK(par_set(759, 1.0f) == ST_OK);
    CHECK(par_set(760, 1.0f) == ST_OK);
    wide_course(&h, 0U);
    to_drive(&h);
    steps_w(&h, 100);
    h.in.v_limit = 0.25f;
    h.in.gnd_r = GND_FAR;
    g_ox = h.in.est.x[0] + 1.2f;                                  /* comes into view (0.9 m) while driving */
    g_ylo = -0.05f;
    g_yhi = 0.05f;
    clr(&h);
    float ymin = 0.0f, vmin = 1.0f;
    bool in_ev = false;
    for (int i = 0; i < 1500 && !(in_ev && msn_state(&h.m) == MSN_AUTO_DRIVE); i++) {
        owld(&h);
        step(&h);
        if (msn_state(&h.m) == MSN_AUTO_EVADE) { in_ev = true; ymin = fminf(ymin, h.out.y_off); vmin = fminf(vmin, h.out.v); }
    }
    CHECK(in_ev && msn_state(&h.m) == MSN_AUTO_DRIVE);
    CHECK(!seen(&h, MSN_AUTO_OBST_STOP) && !seen(&h, MSN_AUTO_OBST_WAIT) && !seen(&h, MSN_AUTO_RECOVER));
    CHECK(!cmd(&h, MC_MOVE) && !cmd(&h, MC_BRAKE) && !cmd(&h, MC_STOP));
    CHECK(ymin < -0.3f && vmin > 0.1f);                           /* moved aside without stopping */
    CHECK(h.in.est.x[0] > g_ox);                                  /* past the box */
    owld_steps(&h, 300);
    CHECK_NEAR(h.out.y_off, 0.0, 0.02);

    REQ("D-103: evd_fly_range 0 (default) keeps the stop-and-wait of the spec");
    h_init(&h);
    CHECK(par_set(759, 1.0f) == ST_OK);
    wide_course(&h, 0U);
    to_drive(&h);
    steps_w(&h, 100);
    h.in.v_limit = 0.25f;
    h.in.gnd_r = GND_FAR;
    g_ox = h.in.est.x[0] + 1.2f;
    clr(&h);
    for (int i = 0; i < 400 && msn_state(&h.m) == MSN_AUTO_DRIVE; i++) { owld(&h); step(&h); }
    CHECK(msn_state(&h.m) == MSN_AUTO_OBST_STOP);
}

/* D-104: a phantom point straight ahead (F1/F2 short-mode wrap, classroom 2026-12-03) held the flying evasion at
 * v = 0 beside the box for ever; after evd_blk_s it stops (OBST_STOP) and waits. */
static void phantom(h_t *h)
{
    world(h);
    h->in.obst[0] = (fwd_pt_t){ 0.0f, 0.10f };
    h->in.n_obst = 1U;
    h->in.reflex = true;
}

static void evade_blocked_timeout(void)
{
    h_t h;
    REQ("D-104: EVADE held at v = 0 by a point ahead stays in EVADE until evd_blk_s, then OBST_STOP");
    h_init(&h);
    CHECK(par_set(759, 1.0f) == ST_OK);
    CHECK(par_set(760, 1.0f) == ST_OK);
    wide_course(&h, 0U);
    to_drive(&h);
    steps_w(&h, 100);
    h.in.v_limit = 0.25f;
    h.in.gnd_r = GND_FAR;
    g_ox = h.in.est.x[0] + 1.2f;
    g_ylo = -0.05f;
    g_yhi = 0.05f;
    for (int i = 0; i < 1500 && !(h.in.est.x[0] > g_ox - 0.2f && fabsf(h.in.est.x[1] - h.m.evd.y_off) < 0.01f); i++) { owld(&h); step(&h); }   /* at the offset beside the box, as in the log */
    CHECK(msn_state(&h.m) == MSN_AUTO_EVADE);
    const int n_blk = (int)(par()->evd_blk_s * 1000.0f) / (int)DT_MS;
    clr(&h);
    int i = 0;
    for (; i < n_blk + 5 && msn_state(&h.m) == MSN_AUTO_EVADE; i++) {
        phantom(&h);
        step(&h);
        if (msn_state(&h.m) == MSN_AUTO_EVADE) { CHECK(h.out.v == 0.0f); }
    }
    CHECK(i > n_blk - 2 && msn_state(&h.m) == MSN_AUTO_OBST_STOP);
    CHECK(!seen(&h, MSN_AUTO_STOPPED));

    REQ("D-104: the phantom stays: wait, a new EVADE from rest turns to 60 deg and stops again, then waits; no fault");
    clr(&h);
    for (int k = 0; k < 20000 / (int)DT_MS; k++) { phantom(&h); step(&h); }
    CHECK(seen(&h, MSN_AUTO_OBST_WAIT) && seen(&h, MSN_AUTO_EVADE) && msn_state(&h.m) == MSN_AUTO_OBST_WAIT);
    CHECK(!seen(&h, MSN_AUTO_STOPPED) && !seen(&h, MSN_AUTO_RECOVER) && !cmd(&h, MC_MOVE));
}

/* D-106: classroom 2026-12-03 with evd_vy_back 0.2, evd_ay 0.5: the offset profile ran back to 0 ahead of the
 * vehicle, EVADE ended, DRIVE's cross-track bound (gnd_ey_max) saw the lag -> RECOVER, back-off, F_GND_INTERLOCK. */
static float fly_back, fly_gap;                                   /* fly_run: path regained after the face, min body gap */

static void fly_run(h_t *h, float vy_out, float vy_back, float ay, float fly)
{
    h_init(h);
    CHECK(par_set(759, 1.0f) == ST_OK);
    CHECK(par_set(760, fly) == ST_OK);
    CHECK(par_set(751, 0.05f) == ST_OK);
    CHECK(par_set(753, 0.2f) == ST_OK);
    CHECK(par_set(754, vy_out) == ST_OK);
    CHECK(par_set(755, vy_back) == ST_OK);
    CHECK(par_set(756, ay) == ST_OK);
    wide_course(h, 0U);
    to_drive(h);
    steps_w(h, 100);
    h->in.v_limit = 0.25f;
    h->in.gnd_r = GND_FAR;
    g_ox = h->in.est.x[0] + 1.2f;                                /* a 0.2 m box, face 0.1 m wide on the path */
    g_ylo = -0.05f;
    g_yhi = 0.05f;
    clr(h);
    fly_back = NAN;
    fly_gap = INFINITY;
    for (int i = 0; i < 2500; i++) {
        owld(h);
        step(h);
        const float x = h->in.est.x[0], y = h->in.est.x[1];
        if (x > g_ox - 0.2f && x < g_ox + 0.4f) { fly_gap = fminf(fly_gap, -0.05f - (y + 0.175f)); }   /* body beside the box */
        if (isnan(fly_back) && x > g_ox && fabsf(y) < 0.02f) { fly_back = x - g_ox; }
    }
}

static void evade_fast_return(void)
{
    h_t h;
    REQ("D-106: fast return (vy_back 0.2, ay 0.5): EVADE ends with the vehicle back on the path, no RECOVER or MOVE");
    fly_run(&h, 0.15f, 0.2f, 0.5f, 1.0f);
    CHECK(!seen(&h, MSN_AUTO_RECOVER) && !cmd(&h, MC_MOVE) && !seen(&h, MSN_AUTO_OBST_STOP));
    CHECK(fly_back < 1.3f && fly_gap > 0.04f);
    REQ("D-106: classroom set 754 0.2, 755 0.2, 756 0.5, 760 0.8: passes 4 cm clear, on the path 1.3 m after the face");
    fly_run(&h, 0.2f, 0.2f, 0.5f, 0.8f);
    CHECK(!seen(&h, MSN_AUTO_RECOVER) && !cmd(&h, MC_MOVE) && !seen(&h, MSN_AUTO_OBST_STOP));
    CHECK(fly_back < 1.3f && fly_gap > 0.04f);
}

/* ---- D-101: expected edge on a surveyed raised boundary ---- */
static void edge_course(h_t *h, bnd_t b)
{
    const course_t *c = map_course();
    memcpy(g_seg, c->seg, c->n_seg * sizeof g_seg[0]);
    g_seg[0].bnd_right = b;
    g_course = *c;
    g_course.seg = g_seg;
    h->m.course = &g_course;
    h->m.course_ok = (map_validate(&g_course) == ST_OK);
}

static void touch_right(h_t *h, bool on)
{
    h->in.interlock = on;
    h->in.gnd_r = on ? GND_TOO_CLOSE : GND_FAR;
}

static void edge_drive(h_t *h, bnd_t b)
{
    h_init(h);
    edge_course(h, b);
    CHECK(h->m.course_ok);
    to_drive(h);
    steps_w(h, 100);
    CHECK(msn_state(&h->m) == MSN_AUTO_DRIVE);
}

static void expected_edge(void)
{
    h_t h;
    REQ("D-101: an expected raised edge reached at a glancing angle does not trip; a new contact restarts the clock");
    edge_drive(&h, BND_EDGING);
    touch_right(&h, true);
    steps_w(&h, 125);                                            /* 2.5 s < msn_edge_t_max 3 s */
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE && h.out.cmd == MC_VEL);
    CHECK(h.out.y_off > 0.0f);                                   /* steering away from the edge: msn_edge_bias_m to the left */
    touch_right(&h, false);
    steps_w(&h, 1);
    touch_right(&h, true);
    steps_w(&h, 125);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);

    REQ("D-101: an expected edge held for msn_edge_t_max trips as before");
    steps_w(&h, 30);                                             /* 3.1 s */
    CHECK(seen(&h, MSN_AUTO_RECOVER));

    REQ("D-101: a steep approach towards the edge (e_psi <= -msn_edge_psi_max) trips at once");
    edge_drive(&h, BND_EDGING);
    world(&h);
    h.in.est.x[2] = -0.40f;                                      /* 23 deg towards the edge */
    touch_right(&h, true);
    clr(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);

    REQ("D-101: without a raised or dropping right boundary (none, grass) the right side trips at once");
    edge_drive(&h, BND_NONE);
    touch_right(&h, true);
    clr(&h);
    steps_w(&h, 1);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
    edge_drive(&h, BND_GRASS);
    touch_right(&h, true);
    clr(&h);
    steps_w(&h, 1);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);

    REQ("D-101, D-84: with a right boundary the right cross-track bound moves to w_right + gnd_ey_max; the left one stays");
    edge_drive(&h, BND_EDGING);
    world(&h);
    h.in.est.x[1] = -0.30f;                                      /* 0.30 m right of leg 1 */
    clr(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
    world(&h);
    h.in.est.x[1] = 0.30f;
    clr(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
    edge_drive(&h, BND_NONE);
    world(&h);
    h.in.est.x[1] = -0.30f;
    clr(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
    edge_drive(&h, BND_GRASS);                                   /* right bound moves to w_right + gnd_ey_max, it stays */
    world(&h);
    h.in.est.x[1] = -(g_seg[0].w_right + 0.10f);
    clr(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_DRIVE);
    world(&h);
    h.in.est.x[1] = -1.0f;
    clr(&h);
    step(&h);
    CHECK(msn_state(&h.m) == MSN_AUTO_RECOVER);
}

void t_msn(void)
{
    REQ("REQ-MSN-01: mode table (IDLE/BENCH/MANUAL/FAULT), STOP, fault reactions R2/R3, CLEAR");
    modes_and_stop();
    REQ("REQ-MSN-02: AUTO start conditions, first unmet one reported, bench overrides");
    start_conditions();
    REQ("REQ-MSN-01/06: AUTO_INIT converged, still, F_INIT; every state change emits EV_STATE");
    init_state();
    REQ("REQ-MSN-01/06: SEG dispatch, DRIVE, FINAL, HOLD, PRETURN, TURN, FINISHED on rect10");
    full_mission();
    REQ("REQ-MSN-01/05, REQ-GND-02: interlock before reflex before state logic; RECOVER, bias, F_GND_INTERLOCK");
    interlock_recover();
    REQ("REQ-MSN-05, REQ-GND-02, D-84: EKF cross-track limit gnd_ey_max replaces the left interlock");
    ey_limit();
    REQ("REQ-MSN-01, REQ-DRV-03: msn_apply maps every command to its drv call; msn_sig_perp on the segment frame");
    apply_and_sig();
    REQ("REQ-FWD-01, D-83: BENCH reflex with fwd_reflex_bench brakes forward moves, reports the stop, ends BENCH");
    bench_reflex_rule();
    REQ("REQ-MSN-05, REQ-FWD-01: reflex -> OBST_STOP -> OBST_WAIT -> resume, final re-planned");
    reflex();
    REQ("REQ-MSN-01: STOP -> AUTO_STOPPED, AUTO resumes the interrupted state, IDLE leaves");
    stop_resume();
    REQ("REQ-MSN-01: PAUSE, non-stop segment end keeps the speed, FINISHED -> IDLE");
    pause_and_nonstop();
    REQ("REQ-MSN-01: PRETURN waits msn_preturn_s of standstill");
    preturn_wait();
    REQ("REQ-MSN-01, §7.19: turn without IMU uses drv_turn_enc");
    turn_without_imu();
    REQ("REQ-MSN-04: degraded flag after 30 m without reference and sigma > 0.30 m; an accepted landmark update clears it too");
    degraded();
    REQ("REQ-MSN-05, REQ-FWD-01, §11: faults first in AUTO (R2 stop, R3 brake, F_FWD_STALE, F_IMU_TIMEOUT)");
    faults_in_auto();
    REQ("REQ-MSN-03, REQ-GND-02: MANUAL clamps, reflex, interlock, heartbeat; BENCH interlock parameter");
    manual_and_bench();
    REQ("REQ-MSN-03, §8.4: DRIVE payload to msn_manual in m/s and rad/s, heartbeat keeps MANUAL, 0.5 s silence stops");
    drive_frame();
    REQ("REQ-MSN-05, REQ-EVD-01, D-93: evd_en 0 (default) never enters EVADE, waits and resumes as phase 3");
    evade_off();
    REQ("REQ-MSN-01/05/06, REQ-EVD-01..04: OBST_WAIT -> EVADE -> DRIVE, safety precedence, guards, right-only (evd_en 1)");
    evade();
    expected_edge();
    evade_flying();
    evade_blocked_timeout();
    evade_fast_return();
}
