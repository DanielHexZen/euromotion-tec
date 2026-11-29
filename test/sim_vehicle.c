/* sim_vehicle.c — software-in-the-loop on course_rect10 (spec §14.2, REQ-TST-02, D-86).
 * The pure modules run in the S_CTRL order of §5.3 (ekf -> edge updates -> gnd_step -> fwd_step -> msn_step
 * -> drv_step) against a vehicle model: first-order wheels with friction (sim_plant), encoder
 * quantisation, a unicycle pose from the true wheel travel, a gyro with bias, scale error and noise,
 * the S2 ground sensor over the course boundaries, F1/F2 over an optional box. Everything random comes
 * from one seeded generator: the run is deterministic. Not modelled: wheel backlash (phase 5), roll.
 *
 * Course: the geometry of course_rect10 with the reference boundary at the S2 placement lat_y + D_obs
 * instead of the D-15 value 0.20 m (D-85: at 0.20 m the boundary lies inside the sensor's blind zone).
 * Pass (D-86): course finished, no interlock trip and no fault at nominal tracking, every true waypoint
 * error < 20 cm. The 5 cm / 15 cm limits of §14.2 stay [VERIFY] (D-44); the errors are printed. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "drv.h"
#include "ekf.h"
#include "fwd.h"
#include "gnd.h"
#include "map.h"
#include "msn.h"
#include "par.h"
#include "sim_plant.h"

extern const course_t course_rect10;

#define TICK_US     20000U
#define DT_S        0.02
#define TRUE_WP_MAX 0.20          /* D-86, m */
#define MAX_SEG     16U

typedef struct {                 /* the world the filter does not know */
    double scale_err;             /* true m per count / modelled m per count - 1 */
    double wheelbase_err;
    double th0;                   /* true start heading error, rad */
    double gyro_bias, gyro_sf;    /* rad/s, relative */
    double bnd_err;               /* true boundary placement error, m */
    double s2_noise_path, s2_noise_grass, s2_hyst;   /* m of range, m of range, m of footprint position */
    double f_noise;               /* forward range noise, m */
} world_t;

typedef struct { bool on; double x0, x1, y0, y1; } box_t;

typedef struct {
    int      id;
    double   est_err, true_err;
} wp_res_t;

typedef struct {
    drv_t       drv;
    sim_plant_t plant;
    ekf_t       ekf;
    gnd_t       gnd;
    fwd_t       fwd;
    msn_t       msn;
    world_t     w;
    box_t       box;
    seg_t       seg[MAX_SEG];
    course_t    course;
    double      x, y, th, pl[2], dth_acc;           /* true pose of the axle centre, wheel travel, yaw since last tick */
    int32_t     c0[2];
    bool        primed, s2_grass;
    uint32_t    k, rng;
    drv_event_t ev_prev;
    /* results */
    wp_res_t    wp[8];
    int         n_wp;
    int         n_recover, n_obstacle, n_fault;
    bool        finished, was_auto;
    double      t_fin_s, max_ey, min_gap;
    uint32_t    n_edge_ev;
} sil_t;

static double uni(sil_t *s)
{
    s->rng = s->rng * 1664525U + 1013904223U;
    return (double)(s->rng >> 8) / 16777216.0;
}

static double gauss(sil_t *s)
{
    double a = -6.0;
    for (int i = 0; i < 12; i++) { a += uni(s); }
    return a;
}

/* ---- sensors ------------------------------------------------------------------------------ */
/* Signed depth of the S2 footprint centre beyond the nearest right boundary (m); < 0 on paving. */
static double s2_depth(const sil_t *s, double fx, double fy)
{
    double best = -1.0;
    for (uint16_t i = 0U; i < s->course.n_seg; i++) {
        const seg_t *sg = &s->course.seg[i];
        if (sg->type != SEG_LINE || sg->bnd_right == BND_NONE) { continue; }
        map_frame_t f;
        map_seg_frame(sg, (float)fx, (float)fy, 0.0f, &f);
        if ((double)f.s < 0.0 || (double)f.s > (double)f.L) { continue; }
        const double d = -(double)f.e_y - ((double)sg->w_right + s->w.bnd_err);
        if (d > best) { best = d; }
    }
    return best;
}

static vl_meas_t s2_sample(sil_t *s, uint32_t t_us)
{
    const par_t *q = par();
    const double tilt = (double)q->lat_tilt, h0 = (double)q->lat_h;
    const double bx = (double)q->lat_x, by = -((double)q->lat_y + h0 / tan(tilt));
    const double fx = s->x + cos(s->th) * bx - sin(s->th) * by, fy = s->y + sin(s->th) * bx + cos(s->th) * by;
    const double d = s2_depth(s, fx, fy) + 0.003 * gauss(s);
    if (!s->s2_grass && d > s->w.s2_hyst) { s->s2_grass = true; }
    else if (s->s2_grass && d < -s->w.s2_hyst) { s->s2_grass = false; }
    const double r_flat = h0 / sin(tilt);
    const double r = r_flat + (s->s2_grass ? s->w.s2_noise_grass : s->w.s2_noise_path) * gauss(s);
    return (vl_meas_t){ .range_m = (float)r, .status = VL_ST_VALID, .signal_kcps = 10.0f, .t_us = t_us };
}

/* Forward sensor at body (0.20, +-0.08) looking along +x: range to the box, or "nothing in range". */
static vl_meas_t f_sample(sil_t *s, double side, uint32_t t_us)
{
    const double ox = s->x + cos(s->th) * 0.20 - sin(s->th) * side * 0.08;
    const double oy = s->y + sin(s->th) * 0.20 + cos(s->th) * side * 0.08;
    const double dx = cos(s->th), dy = sin(s->th);
    double t_hit = 4.0;
    if (s->box.on) {
        double t0 = 0.0, t1 = 4.0;
        const double lo[2] = { s->box.x0, s->box.y0 }, hi[2] = { s->box.x1, s->box.y1 };
        const double o[2] = { ox, oy }, d[2] = { dx, dy };
        bool ok = true;
        for (int a = 0; a < 2 && ok; a++) {
            if (fabs(d[a]) < 1e-9) { ok = o[a] >= lo[a] && o[a] <= hi[a]; continue; }
            double ta = (lo[a] - o[a]) / d[a], tb = (hi[a] - o[a]) / d[a];
            if (ta > tb) { const double x = ta; ta = tb; tb = x; }
            t0 = fmax(t0, ta);
            t1 = fmin(t1, tb);
            ok = t0 <= t1;
        }
        if (ok) { t_hit = t0; }
    }
    vl_meas_t m = { .t_us = t_us, .signal_kcps = 10.0f };
    if (t_hit >= 4.0) { m.status = VL_ST_SIGNAL_FAIL; m.range_m = 4.0f; }
    else { m.status = VL_ST_VALID; m.range_m = (float)(t_hit + s->w.f_noise * gauss(s)); }
    return m;
}

/* ---- one S_CTRL tick ------------------------------------------------------------------------ */
static const seg_t *wp_prev(const sil_t *s) { return &s->course.seg[s->msn.seg - 1U]; }

static void log_events(sil_t *s, const msn_out_t *o)
{
    for (uint8_t i = 0U; i < o->n_ev; i++) {
        const msn_event_t *e = &o->ev[i];
        if (e->code == MSN_EV_STATE && e->b == (int32_t)MSN_AUTO_RECOVER) {
            s->n_recover++;
            map_frame_t ft, fe;
            const seg_t *sg = &s->course.seg[s->msn.seg];
            map_seg_frame(sg, (float)s->x, (float)s->y, (float)s->th, &ft);
            map_seg_frame(sg, s->ekf.x[0], s->ekf.x[1], s->ekf.x[2], &fe);
            printf("  RECOVER at %.1f s, seg %u s=%.2f: e_y true %.1f cm est %.1f cm, S2 class %d, interlock %d\n",
                   (double)s->k * DT_S, (unsigned)s->msn.seg, (double)ft.s, (double)ft.e_y * 100.0, (double)fe.e_y * 100.0,
                   (int)gnd_class(&s->gnd, VL_S2), (int)gnd_interlock(&s->gnd));
        }
        if (e->code == MSN_EV_OBSTACLE) { s->n_obstacle++; }
        if (e->code == MSN_EV_WP_ARRIVED && s->n_wp < 8) {
            const seg_t *p = wp_prev(s);
            const double wx = (double)p->g.line.x1, wy = (double)p->g.line.y1;
            s->wp[s->n_wp++] = (wp_res_t){ .id = (int)e->a,
                .est_err = hypot((double)e->x - s->x, (double)e->y - s->y),
                .true_err = hypot(s->x - wx, s->y - wy) };
        }
        if (e->code == MSN_EV_FINISHED) { s->finished = true; s->t_fin_s = (double)s->k * DT_S; }
    }
}

static void tick(sil_t *s)
{
    const par_t *q = par();
    const uint32_t t_us = s->k * TICK_US;
    const int32_t cnt[2] = { sim_counts(&s->plant, 0), sim_counts(&s->plant, 1) };
    const float sc[2] = { q->odo_scale_l, q->odo_scale_r };
    const drv_status_t before = drv_status(&s->drv);

    /* 1. EKF: encoder differences and the gyro over the period (the yaw integral between the stamps) */
    if (s->primed) {
        const double gyro = s->dth_acc * (1.0 + s->w.gyro_sf) + s->w.gyro_bias * DT_S
                            + (double)q->ekf_gyro_nd * sqrt(DT_S) * gauss(s);
        const ekf_odo_t u = { .ds_l = (float)(cnt[0] - s->c0[0]) * q->odo_m_per_cnt * sc[0],
                              .ds_r = (float)(cnt[1] - s->c0[1]) * q->odo_m_per_cnt * sc[1],
                              .dpsi = (float)gyro, .dt = (float)DT_S, .t_us = t_us,
                              .still = (before.mode == DRV_HOLD || before.mode == DRV_DISABLED) };
        ekf_predict(&s->ekf, &u);
    }
    s->c0[0] = cnt[0];
    s->c0[1] = cnt[1];
    s->dth_acc = 0.0;
    s->primed = true;

    /* 2. sensors, edge updates, gnd, fwd */
    const vl_meas_t m2 = s2_sample(s, t_us);
    gnd_on_meas(&s->gnd, VL_S2, &m2, 0.0f, 0.0f);
    const vl_meas_t m1 = f_sample(s, +1.0, t_us), m3 = f_sample(s, -1.0, t_us);
    fwd_on_meas(&s->fwd, VL_F1, &m1, 0U);
    fwd_on_meas(&s->fwd, VL_F2, &m3, 0U);
    const uint32_t ev0 = s->ekf.n_acc[EKF_U_EDGE] + s->ekf.n_rej[EKF_U_EDGE];
    (void)msn_aid_edges(&s->msn, &s->gnd, &s->ekf);
    s->n_edge_ev += s->ekf.n_acc[EKF_U_EDGE] + s->ekf.n_rej[EKF_U_EDGE] - ev0;
    gnd_step(&s->gnd, t_us);
    fwd_step(&s->fwd, 0.5f * (before.v_mps[0] + before.v_mps[1]), t_us);

    /* 3. msn */
    msn_in_t in;
    memset(&in, 0, sizeof in);
    in.t_ms = t_us / 1000U;
    ekf_get(&s->ekf, &in.est);
    in.sig_perp = msn_sig_perp(&s->msn, &in.est);
    in.s_enc = 0.5f * ((float)cnt[0] * q->odo_m_per_cnt * sc[0] + (float)cnt[1] * q->odo_m_per_cnt * sc[1]);
    in.gnd_l = gnd_side(&s->gnd, GND_LEFT);
    in.gnd_r = gnd_side(&s->gnd, GND_RIGHT);
    in.interlock = gnd_interlock(&s->gnd);
    in.reflex = fwd_reflex(&s->fwd);
    in.fwd_stale = fwd_stale(&s->fwd);
    in.v_limit = fwd_v_limit(&s->fwd);
    in.drv_ev = s->ev_prev;
    in.u_bat_v = 12.0f;
    in.fault_reaction = R0;
    in.feat_imu = in.imu_alive = in.feat_vl = in.sensors_fresh = true;
    msn_out_t o;
    msn_step(&s->msn, &in, &o);
    if (o.reset_pose) { ekf_reset_pose(&s->ekf, o.pose[0], o.pose[1], o.pose[2]); }
    if (o.fault != F_NONE) { s->n_fault++; printf("  FAULT code 0x%02X at %.1f s\n", (unsigned)o.fault, (double)s->k * DT_S); }
    log_events(s, &o);
    (void)msn_apply(&o, &s->drv);
    if (msn_mode(&s->msn) == MSN_AUTO) {
        s->was_auto = true;
        if (msn_state(&s->msn) == MSN_AUTO_DRIVE) {
            map_frame_t f;
            const seg_t *sg = &s->course.seg[s->msn.seg];
            map_seg_frame(sg, (float)s->x, (float)s->y, (float)s->th, &f);
            s->max_ey = fmax(s->max_ey, fabs((double)f.e_y));
        }
    }

    /* 4. drive and plant */
    const drv_meas_t dm = { .cnt = { cnt[0], cnt[1] }, .t_us = t_us, .u_bat_v = 12.0f };
    drv_out_t out;
    drv_step(&s->drv, &dm, &out);
    s->ev_prev = out.event;
    sim_advance(&s->plant, out.duty_d, out.enable, DT_S);
    const double dl = s->plant.w[0].x - s->pl[0], dr = s->plant.w[1].x - s->pl[1];
    const double dth = (dr - dl) / ((double)q->odo_wheelbase * (1.0 + s->w.wheelbase_err));
    s->x += 0.5 * (dl + dr) * cos(s->th + 0.5 * dth);
    s->y += 0.5 * (dl + dr) * sin(s->th + 0.5 * dth);
    s->th += dth;
    s->dth_acc += dth;
    s->pl[0] = s->plant.w[0].x;
    s->pl[1] = s->plant.w[1].x;
    if (s->box.on) {                                              /* clearance of the front edge to the box face */
        const double gap = s->box.x0 - (s->x + 0.20);
        if (fabs(s->y - 0.5 * (s->box.y0 + s->box.y1)) < 0.5 * (s->box.y1 - s->box.y0) + 0.18) { s->min_gap = fmin(s->min_gap, gap); }
    }
    s->k++;
}

static void sil_init(sil_t *s, const world_t *w, uint32_t seed)
{
    memset(s, 0, sizeof *s);
    (void)par_init();
    par_set_stationary(true);
    s->w = *w;
    s->rng = seed;
    s->min_gap = 1.0e9;
    drv_init(&s->drv);
    sim_init(&s->plant, 1.0, 1.0);
    s->plant.mpc *= 1.0 + w->scale_err;
    ekf_init(&s->ekf);
    gnd_init(&s->gnd);
    fwd_init(&s->fwd);
    s->th = w->th0;
    /* course_rect10 geometry, reference boundary at the S2 placement (D-85) */
    float sx, sy;
    (void)gnd_edge_obs(&sx, &sy);
    s->course = course_rect10;
    for (uint16_t i = 0U; i < course_rect10.n_seg; i++) {
        s->seg[i] = course_rect10.seg[i];
        if (s->seg[i].bnd_right != BND_NONE) { s->seg[i].w_right = -sy; }
    }
    s->course.seg = s->seg;
    msn_init(&s->msn);
    s->msn.course = &s->course;
    s->msn.course_ok = (map_validate(&s->course) == ST_OK);
}

/* Returns true if the run passes D-86. obstacle: box on leg 1, removed after the vehicle has waited 15 s. */
static bool run(const char *name, const world_t *w, uint32_t seed, bool obstacle)
{
    static sil_t storage;
    sil_t *s = &storage;
    sil_init(s, w, seed);
    if (obstacle) { s->box = (box_t){ .on = true, .x0 = 5.0, .x1 = 5.3, .y0 = -0.3, .y1 = 0.3 }; }
    printf("%s (seed %lu)\n", name, (unsigned long)seed);
    if (!s->msn.course_ok) { printf("  course invalid: %s\n", map_validate_why()); return false; }
    uint32_t t_wait0 = 0U;
    const uint32_t k_max = 500U * 50U;
    while (s->k < k_max) {
        if (s->k == 300U) { msn_request(&s->msn, MSN_REQ_AUTO); }
        tick(s);
        if (obstacle && s->box.on && msn_state(&s->msn) == MSN_AUTO_OBST_WAIT) {
            if (t_wait0 == 0U) { t_wait0 = s->k; }
            if (s->k - t_wait0 >= 15U * 50U) { s->box.on = false; }
        }
        if (s->was_auto && msn_mode(&s->msn) != MSN_AUTO) { break; }
    }
    bool ok = s->finished && msn_mode(&s->msn) == MSN_IDLE && s->n_fault == 0 && s->n_recover == 0;
    for (int i = 0; i < s->n_wp; i++) {
        printf("  WP%d  estimate error %5.1f cm   true error %5.1f cm\n", s->wp[i].id, s->wp[i].est_err * 100.0,
               s->wp[i].true_err * 100.0);
        ok = ok && s->wp[i].true_err < TRUE_WP_MAX;
    }
    ok = ok && s->n_wp == 3;
    ekf_out_t eo;
    ekf_get(&s->ekf, &eo);
    printf("  closure: true end (%.3f, %.3f) m;  time %.0f s;  max |e_y| %.1f cm;  interlock recoveries %d, faults %d\n",
           s->x, s->y, s->t_fin_s, s->max_ey * 100.0, s->n_recover, s->n_fault);
    printf("  edge updates: %lu accepted, %lu rejected (of %lu events)\n",
           (unsigned long)eo.n_acc[EKF_U_EDGE], (unsigned long)eo.n_rej[EKF_U_EDGE], (unsigned long)s->n_edge_ev);
    if (obstacle) {
        printf("  obstacle: %d stops, closest gap front edge to box face %.1f cm\n", s->n_obstacle, s->min_gap * 100.0);
        ok = ok && s->n_obstacle >= 1 && s->min_gap > 0.05;
    }
    printf("  %s: %s\n", name, ok ? "PASS" : "FAIL");
    return ok;
}

int main(int argc, char **argv)
{
    const world_t w = { .scale_err = 0.003, .wheelbase_err = 0.005, .th0 = 0.5 * M_PI / 180.0,
                        .gyro_bias = 0.3 * M_PI / 180.0, .gyro_sf = 0.001, .bnd_err = 0.01,
                        .s2_noise_path = 0.004, .s2_noise_grass = 0.04, .s2_hyst = 0.005, .f_noise = 0.005 };
    printf("REQ-TST-02: SIL rect10 (D-86: finished, no interlock trip, true waypoint error < %.0f cm)\n",
           TRUE_WP_MAX * 100.0);
    const uint32_t seed = (argc > 1) ? (uint32_t)strtoul(argv[1], NULL, 10) : 12345U;     /* optional: other noise realisation */
    bool ok = run("rect10", &w, seed, false);
    ok = run("rect10 with a box on leg 1", &w, seed + 41976U, true) && ok;
    printf("SIL %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
