/* t_lm_aid — lat outputs -> EKF updates in msn_aid_landmarks() (REQ-LAT-01, REQ-LAT-02, REQ-LAT-03,
 * REQ-EKF-05, REQ-MSN-04 via the accepted-update counters). */
#include <string.h>

#include "map.h"
#include "msn.h"
#include "t_lat.h"

/* LINE (0,0)-(20,0), face (bin) on the right 0.2 m from L1, window s 2..8 (the face itself spans
 * 1.5..8.5: the window must lie inside it with the position error as margin), post window 12..15, post at 13 m */
static seg_t g_seg[2];
static lm_t g_lm[2];
static course_t g_course;

static void build_course(void)
{
    const float y = par()->lm_y;
    memset(g_seg, 0, sizeof g_seg);
    g_seg[0] = (seg_t){ .type = SEG_LINE, .g.line = { 0.0f, 0.0f, 20.0f, 0.0f }, .v_max = 0.3f, .w_left = 0.6f,
                        .w_right = 0.6f, .flags = SEG_F_STOP_AT_END, .lm_first = 0U, .lm_count = 2U };
    g_seg[1] = (seg_t){ .type = SEG_FINISH };
    g_lm[0] = (lm_t){ .type = LM_FACE, .side = -1, .s_from = 2.0f, .s_to = 8.0f, .px = 0.0f, .py = y - 0.2f,
                      .tx = 1.0f, .ty = 0.0f, .sigma = 0.005f };
    g_lm[1] = (lm_t){ .type = LM_POST, .side = -1, .s_from = 12.0f, .s_to = 15.0f, .px = 13.0f,
                      .py = y - (0.10f + 0.03f), .tx = 1.0f, .ty = 0.0f, .r_post = 0.03f, .sigma = 0.005f };
    g_course = (course_t){ .name = "lm", .seg = g_seg, .n_seg = 2U, .lm = g_lm, .n_lm = 2U };
}

typedef struct { ekfsim_t s; msn_t m; lat_t l; float s_enc; } lmaid_t;

/* truth: y = 0, heading 0, 0.3 m/s from x = 0. The EKF believes (+dx, +dy, +dth). */
static float g_lat_en = 1.0f;                                   /* 675 lat_en after sim_init's par_init (D-93) */

static void setup(lmaid_t *r, float dx, float dy, float dth)
{
    sim_init(&r->s);
    par_set_stationary(true);
    (void)par_set(675U, g_lat_en);
    ekf_reset_pose(&r->s.e, dx, dy, dth);
    r->s.e.P[0][0] = r->s.e.P[1][1] = 0.0025f;
    r->s.e.P[3][3] = 1.0e-8f;                                   /* gyro bias known: the test has no ZUPT */
    msn_init(&r->m);
    r->m.course = &g_course;
    r->m.mode = MSN_AUTO;
    r->m.st = MSN_AUTO_DRIVE;
    lat_init(&r->l);
    r->s_enc = 0.0f;
}

/* one 20 ms tick; L1 sees r_h, the horizontal range of whatever stands to the right */
static uint8_t tick(lmaid_t *r, float r_h)
{
    sim_step(&r->s, 20000U, 0.006f, 0.006f, 0.0f, false);
    r->s_enc += 0.006f;
    const vl_meas_t m = { .range_m = r_h, .status = VL_ST_VALID, .signal_kcps = 10.0f,
                          .t_us = r->s.t_us };
    lat_on_meas(&r->l, VL_L1, &m, r->s_enc, 0.0f);
    return msn_aid_landmarks(&r->m, &r->l, &r->s.e);
}

static float ground(void) { return 0.8f; }                       /* open grass behind the bin */

void t_lm_aid(void)
{
    lmaid_t r;
    (void)par_init();
    par_set_stationary(true);
    build_course();

    REQ("REQ-LAT-01, D-93: lat_en 0 (default): the same bin gives no landmark update, the heading error stays");
    {
        g_lat_en = 0.0f;
        setup(&r, 0.0f, 0.0f, 0.5f * DEG2RAD_F);
        uint32_t n0 = 0U;
        for (int i = 0; i < 900; i++) { n0 += tick(&r, (r.s_enc >= 1.5f && r.s_enc <= 8.5f) ? 0.2f : ground()); }
        CHECK(n0 == 0U && r.s.e.n_acc[EKF_U_HEADING] == 0U && r.s.e.n_acc[EKF_U_FACE] == 0U);
        CHECK(fabsf(r.s.e.x[2]) > 0.4f * DEG2RAD_F);
        g_lat_en = 1.0f;                                                 /* lat_en 1 for the rest */
    }

    REQ("REQ-LAT-01, REQ-EKF-05: a face pulls a 0.5 deg heading error and the cross-track error to the truth");
    setup(&r, 0.0f, 0.0f, 0.5f * DEG2RAD_F);
    uint32_t n = 0U;
    for (int i = 0; i < 500; i++) { n += tick(&r, (r.s_enc >= 1.5f && r.s_enc <= 8.5f) ? 0.2f : ground()); }   /* to 3 m ... */
    CHECK(n == 0U);                                                       /* window open, nothing yet */
    for (int i = 0; i < 400; i++) { n += tick(&r, (r.s_enc >= 1.5f && r.s_enc <= 8.5f) ? 0.2f : ground()); }
    CHECK(n == 2U);
    CHECK(r.s.e.n_acc[EKF_U_HEADING] == 1U && r.s.e.n_acc[EKF_U_FACE] == 1U);
    CHECK(fabsf(r.s.e.x[2]) < 0.15f * DEG2RAD_F);                         /* 0.5 deg -> < 0.15 deg */
    CHECK(fabsf(r.s.e.x[1]) < 0.02f);                                     /* drifted 7 cm without the aid */

    REQ("REQ-LAT-02, REQ-EKF-05: a post corrects the along-track error of 4 cm");
    setup(&r, 0.04f, 0.0f, 0.0f);
    for (int i = 0; i < 2600; i++) {
        const float s = r.s_enc, d = fabsf(s - 13.0f);
        const float w = 0.03f + 0.10f * tanf(par()->lat_beta);          /* half the notch width */
        n += tick(&r, (d <= w) ? 0.10f : ((s >= 1.5f && s <= 8.5f) ? 0.2f : ground()));
    }
    CHECK(r.s.e.n_acc[EKF_U_POINT] == 1U);
    CHECK(fabsf(r.s.e.x[0] - r.s_enc) < 0.015f);                          /* 4 cm -> < 1.5 cm */
    CHECK(fabsf(r.s.e.x[1]) < 0.015f);

    REQ("REQ-LAT-03: no update while the evasion offset exceeds 0.1 m, outside AUTO, or outside DRIVE/FINAL");
    for (int k = 0; k < 3; k++) {
        setup(&r, 0.0f, 0.0f, 0.5f * DEG2RAD_F);
        uint32_t m_n = 0U;
        for (int i = 0; i < 1500; i++) {
            if (i == 450) {
                if (k == 0) { r.m.bias = r.m.bias_now = 0.15f; r.m.bias_end = r.s_enc + 100.0f; } else if (k == 1) { r.m.mode = MSN_MANUAL; } else { r.m.st = MSN_AUTO_PAUSE; }
            }
            m_n += tick(&r, (r.s_enc >= 1.5f && r.s_enc <= 8.5f) ? 0.2f : ground());
        }
        CHECK(m_n == 0U);
    }

    REQ("REQ-LAT-05: course without landmarks (rect10): nothing happens");
    g_course.n_lm = 0U;
    g_seg[0].lm_count = 0U;
    setup(&r, 0.0f, 0.0f, 0.5f * DEG2RAD_F);
    n = 0U;
    for (int i = 0; i < 800; i++) { n += tick(&r, 0.2f); }
    CHECK(n == 0U);
    build_course();
}
