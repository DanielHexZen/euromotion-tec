/* t_edge_aid — S2 edge events -> ekf_update_edge against the map boundary (REQ-GND-03, REQ-EKF-05,
 * REQ-EKF-07, D-85). Glue under test: msn_aid_edges(). */
#include <string.h>

#include "gnd.h"
#include "map.h"
#include "msn.h"
#include "par.h"
#include "t_ekf.h"

/* One LINE (0,0)-(20,0), grass on the right at the S2 nominal distance lat_y + D_ax (D-85), then FINISH. */
static seg_t g_seg[2];
static course_t g_course;

static void build_course(float w_right, bnd_t bnd)
{
    memset(g_seg, 0, sizeof g_seg);
    g_seg[0] = (seg_t){ .type = SEG_LINE, .g.line = { 0.0f, 0.0f, 20.0f, 0.0f }, .v_max = 0.3f, .w_left = 0.6f,
                        .w_right = w_right, .bnd_left = BND_NONE, .bnd_right = bnd, .ref_side = -1,
                        .flags = SEG_F_STOP_AT_END };
    g_seg[1] = (seg_t){ .type = SEG_FINISH };
    g_course = (course_t){ .name = "aid", .seg = g_seg, .n_seg = 2U };
}

static void put_drop_event(gnd_t *g, uint32_t t_us)
{
    const float h0 = par()->lat_h;
    for (uint32_t k = 0U; k < 6U; k++) {                         /* PATH */
        const vl_meas_t m = { .range_m = h0 / sinf(par()->lat_tilt), .status = VL_ST_VALID, .signal_kcps = 10.0f,
                              .t_us = t_us - 400000U + k * 20000U };
        gnd_on_meas(g, VL_S2, &m, 0.0f, 0.0f);
    }
    gnd_edge_ev_t ev;
    while (gnd_pop_edge_event(g, &ev)) { }
    for (uint32_t k = 0U; k < 2U; k++) {                         /* DROP: event time = first sample */
        const vl_meas_t m = { .range_m = (h0 + 0.05f) / sinf(par()->lat_tilt), .status = VL_ST_VALID,
                              .signal_kcps = 10.0f, .t_us = t_us + k * 20000U };
        gnd_on_meas(g, VL_S2, &m, 0.0f, 0.0f);
    }
}

typedef struct { ekfsim_t s; msn_t m; gnd_t g; } aid_t;

/* Vehicle moves along +x at 0.3 m/s and is at x_now after n_steps; truth y = 0, heading 0; the EKF believes y_err. */
static void setup(aid_t *r, float x_now, float y_err, uint32_t n_steps)
{
    sim_init(&r->s);
    ekf_reset_pose(&r->s.e, x_now - 0.006f * (float)n_steps, y_err, 0.0f);
    r->s.e.P[0][0] = r->s.e.P[1][1] = 0.0025f;                   /* 5 cm: the update has something to do */
    for (uint32_t i = 0U; i < n_steps; i++) { sim_step(&r->s, 20000U, 0.006f, 0.006f, 0.0f, false); }
    msn_init(&r->m);
    r->m.course = &g_course;
    r->m.mode = MSN_AUTO;
    r->m.st = MSN_AUTO_DRIVE;
    r->m.seg = 0U;
    gnd_init(&r->g);
}

static void advance(aid_t *r, int n) { for (int i = 0; i < n; i++) { sim_step(&r->s, 20000U, 0.006f, 0.006f, 0.0f, false); } }

void t_edge_aid(void)
{
    aid_t r;
    float sx, sy;
    gnd_edge_ev_t ev;
    (void)par_init();
    par_set_stationary(true);
    (void)gnd_edge_obs(&sx, &sy);
    const float w = -sy;                                          /* lat_y + D_ax */

    REQ("REQ-EKF-07, REQ-EKF-05, D-85: edge event of S2 pulls the estimate to the boundary, back-shifted to the event time");
    build_course(w, BND_GRASS);
    setup(&r, 10.0f, 0.03f, 100);                                 /* truth y = 0, belief +3 cm */
    put_drop_event(&r.g, r.s.t_us - 80000U);                      /* 4 ticks old */
    advance(&r, 4);
    const uint32_t acc0 = r.s.e.n_acc[EKF_U_EDGE];
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 1U);
    CHECK(r.s.e.n_acc[EKF_U_EDGE] == acc0 + 1U);
    CHECK(fabsf(r.s.e.x[1]) < 0.01f);                             /* 3 cm -> < 1 cm */
    CHECK(fabsf(r.s.e.x[0] - 10.024f) < 0.01f);                   /* along-track untouched */
    CHECK(!gnd_pop_edge_event(&r.g, &ev));                        /* drained */

    REQ("REQ-EKF-07: the same observation with the other sign of the offset moves the estimate the other way");
    setup(&r, 10.0f, -0.03f, 100);
    put_drop_event(&r.g, r.s.t_us - 40000U);
    advance(&r, 2);
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 1U);
    CHECK(fabsf(r.s.e.x[1]) < 0.01f);

    REQ("REQ-EKF-07: skipped within ekf_edge_skip of the segment start and end");
    setup(&r, 0.10f, 0.03f, 10);
    put_drop_event(&r.g, r.s.t_us);
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 0U);
    setup(&r, 19.90f, 0.03f, 10);
    put_drop_event(&r.g, r.s.t_us);
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 0U);
    setup(&r, 0.30f, 0.03f, 10);                                  /* just outside the 0.25 m skip */
    put_drop_event(&r.g, r.s.t_us);
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 1U);

    REQ("REQ-EKF-07: no update without a right boundary, outside AUTO, outside the EKF history; events are drained");
    build_course(w, BND_NONE);
    setup(&r, 10.0f, 0.03f, 100);
    put_drop_event(&r.g, r.s.t_us);
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 0U && !gnd_pop_edge_event(&r.g, &ev));
    build_course(w, BND_GRASS);
    setup(&r, 10.0f, 0.03f, 100);
    r.m.mode = MSN_MANUAL;
    put_drop_event(&r.g, r.s.t_us);
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 0U && !gnd_pop_edge_event(&r.g, &ev));
    setup(&r, 10.0f, 0.03f, 100);
    put_drop_event(&r.g, r.s.t_us - 1500000U);                    /* older than the 1.0 s history limit */
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 0U && !gnd_pop_edge_event(&r.g, &ev));

    REQ("REQ-EKF-05, D-85: a 30 cm observation distance (gnd_edge_d) moves the line the footprint is compared with");
    setup(&r, 10.0f, 0.0f, 100);                                  /* belief exact, boundary where D_ax says: 2.7 cm off */
    par_set_stationary(true);
    CHECK(par_set(622U, 0.18f) == ST_OK);                         /* after setup: sim_init resets the parameters */
    put_drop_event(&r.g, r.s.t_us);
    CHECK(msn_aid_edges(&r.m, &r.g, &r.s.e) == 1U);
    CHECK(r.s.e.x[1] > 0.01f && r.s.e.x[1] < 0.04f);              /* pushed towards +y by (0.18 - 0.152), D-96 */
    CHECK(par_set(622U, 0.0f) == ST_OK);
}
