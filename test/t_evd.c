#include "evd.h"
#include "par.h"
#include "test.h"

#define DT 0.02f

static seg_t line(float w, uint8_t flags)
{
    seg_t s = { .type = SEG_LINE, .g.line = { 0.0f, 0.0f, 10.0f, 0.0f }, .v_max = 0.3f, .w_left = w, .w_right = w,
                .flags = flags };
    return s;
}

static ekf_out_t at(float x, float y, float th)
{
    ekf_out_t e = { .x = { x, y, th, 0.0f, 1.0f } };
    return e;
}

/* plan with two points straight ahead of a vehicle at (4, 0) heading +x, at (x_obs, y_lo) and (x_obs, y_hi) */
static evd_state_t plan_pt(evd_t *v, const seg_t *sg, float y_lo, float y_hi, float x_obs)
{
    const ekf_out_t e = at(4.0f, 0.0f, 0.0f);
    const fwd_pt_t pts[2] = { { atan2f(y_lo, x_obs - 4.0f), hypotf(x_obs - 4.0f, y_lo) },
                              { atan2f(y_hi, x_obs - 4.0f), hypotf(x_obs - 4.0f, y_hi) } };
    map_frame_t f;
    map_seg_frame(sg, 4.0f, 0.0f, 0.0f, &f);
    return evd_plan(v, pts, 2U, &e, sg, &f);
}

static void plan(void)
{
    evd_t v;
    seg_t sg = line(1.0f, 0U);
    evd_init(&v);
    evd_set_ground(&v, GND_FAR, GND_FAR);

    REQ("REQ-EVD-01: obstacle centre, left, right of the path and across the whole corridor");
    CHECK(plan_pt(&v, &sg, 0.0f, 0.0f, 4.5f) == EVD_PLANNED);
    CHECK_NEAR(v.y_cmd, -0.375, 1e-5);                              /* band 0 +- (0.175 + 0.10 + 0.10), tie goes right */
    CHECK_NEAR(v.s_clear, 4.5 + 0.5 + 0.2 + 0.1, 1e-4);             /* s_o + depth + veh_rear + margin */
    CHECK_NEAR(v.b_lo, -0.375, 1e-5);
    CHECK(plan_pt(&v, &sg, 0.3f, 0.3f, 4.5f) == EVD_PLANNED);       /* obstacle on the left: free value -0.075 */
    CHECK_NEAR(v.y_cmd, -0.075, 1e-5);
    CHECK(plan_pt(&v, &sg, -0.3f, -0.3f, 4.5f) == EVD_PLANNED);
    CHECK_NEAR(v.y_cmd, 0.075, 1e-5);
    CHECK(plan_pt(&v, &sg, -0.1f, 0.1f, 4.5f) == EVD_PLANNED);      /* two points span the band */
    CHECK_NEAR(v.y_cmd, -0.475, 1e-5);
    CHECK(plan_pt(&v, &sg, -0.9f, 0.9f, 4.5f) == EVD_BLOCKED);      /* nothing free */
    CHECK(evd_state(&v) == EVD_BLOCKED);
    const ekf_out_t e0 = at(4.0f, 0.0f, 0.0f);
    map_frame_t f;
    map_seg_frame(&sg, 4.0f, 0.0f, 0.0f, &f);
    CHECK(evd_plan(&v, NULL, 0U, &e0, &sg, &f) == EVD_NONE);        /* no point, no plan */

    REQ("REQ-EVD-01: corridor limits; with the margins alone at 0.375 m a corridor under 0.60 m leaves no free value");
    seg_t narrow = line(0.59f, 0U);
    CHECK(plan_pt(&v, &narrow, 0.0f, 0.0f, 4.5f) == EVD_BLOCKED);
    seg_t just = line(0.61f, 0U);
    CHECK(plan_pt(&v, &just, 0.0f, 0.0f, 4.5f) == EVD_PLANNED);
    CHECK_NEAR(v.y_cmd, -0.375, 1e-4);
    seg_t ref = line(1.0f, 0U);
    ref.w_right = 0.2f;                                              /* reference side of rect10: c_lo = -0.2 + 0.175 + 0.05 */
    CHECK(plan_pt(&v, &ref, 0.9f, 0.9f, 4.5f) == EVD_PLANNED);       /* obstacle far left: nothing to evade, but 0 is outside */
    CHECK_NEAR(v.y_cmd, 0.025, 1e-5);

    REQ("REQ-EVD-01, D-70: a side that is not GND_FAR is not used (left is always UNKNOWN: right only)");
    CHECK(plan_pt(&v, &sg, -0.1f, -0.1f, 4.5f) == EVD_PLANNED);      /* both free: left 0.275 is closer than right -0.475 */
    CHECK_NEAR(v.y_cmd, 0.275, 1e-5);
    evd_set_ground(&v, GND_UNKNOWN, GND_FAR);
    CHECK(plan_pt(&v, &sg, -0.1f, -0.1f, 4.5f) == EVD_PLANNED);
    CHECK_NEAR(v.y_cmd, -0.475, 1e-5);                               /* right only */
    CHECK(plan_pt(&v, &sg, 0.3f, 0.3f, 4.5f) == EVD_PLANNED);
    CHECK_NEAR(v.y_cmd, -0.075, 1e-5);
    evd_set_ground(&v, GND_UNKNOWN, GND_NOMINAL);                    /* right at the edge already, left unknown */
    CHECK(plan_pt(&v, &sg, 0.0f, 0.0f, 4.5f) == EVD_BLOCKED);
    evd_set_ground(&v, GND_FAR, GND_NOMINAL);
    CHECK(plan_pt(&v, &sg, 0.0f, 0.0f, 4.5f) == EVD_PLANNED);
    CHECK_NEAR(v.y_cmd, 0.375, 1e-5);
    evd_set_ground(&v, GND_FAR, GND_FAR);

    REQ("REQ-EVD-01: points are transformed with the EKF pose (heading +90 deg on a path along +y)");
    seg_t up = { .type = SEG_LINE, .g.line = { 0.0f, 0.0f, 0.0f, 10.0f }, .v_max = 0.3f, .w_left = 1.0f, .w_right = 1.0f };
    const ekf_out_t eu = at(0.0f, 4.0f, 1.5707963f);
    map_seg_frame(&up, 0.0f, 4.0f, 1.5707963f, &f);
    const fwd_pt_t pl = { 0.3f, 0.5f };                             /* ahead and slightly left of the body: left of the path */
    CHECK(evd_plan(&v, &pl, 1U, &eu, &up, &f) == EVD_PLANNED);
    CHECK(v.y_cmd < 0.0f && v.b_hi > 0.0f);
    CHECK(v.s_clear > 4.0f + 0.5f * cosf(0.3f) + 0.5f);
}

static void guard(void)
{
    evd_t v;
    evd_init(&v);
    evd_set_ground(&v, GND_FAR, GND_FAR);
    REQ("REQ-EVD-03: no evasion on NO_EVADE segments, near a waypoint, on non-geometry segments");
    seg_t ne = line(1.0f, SEG_F_NO_EVADE);
    CHECK(plan_pt(&v, &ne, 0.0f, 0.0f, 4.5f) == EVD_GUARD);
    seg_t stop = line(1.0f, SEG_F_STOP_AT_END);
    seg_t sg = line(1.0f, 0U);
    sg.g.line.x1 = 5.4f;                                             /* s_clear is 5.3 */
    CHECK(plan_pt(&v, &sg, 0.0f, 0.0f, 4.5f) == EVD_PLANNED);        /* ends on the segment */
    sg.g.line.x1 = 5.2f;
    CHECK(plan_pt(&v, &sg, 0.0f, 0.0f, 4.5f) == EVD_GUARD);          /* would not end on it */
    stop.g.line.x1 = 6.0f;                                           /* s_clear 5.3 > 6 - 1.5 */
    CHECK(plan_pt(&v, &stop, 0.0f, 0.0f, 4.5f) == EVD_GUARD);
    stop.g.line.x1 = 6.9f;                                           /* 5.3 <= 5.4 */
    CHECK(plan_pt(&v, &stop, 0.0f, 0.0f, 4.5f) == EVD_PLANNED);
    seg_t full = line(1.0f, 0U);
    v.wp_before = true;                                              /* vehicle at s = 4 m: past the guard */
    CHECK(plan_pt(&v, &full, 0.0f, 0.0f, 4.5f) == EVD_PLANNED);
    const ekf_out_t e1 = at(1.0f, 0.0f, 0.0f);                       /* 1 m from the start, a waypoint before it */
    map_frame_t f;
    map_seg_frame(&full, 1.0f, 0.0f, 0.0f, &f);
    const fwd_pt_t p = { 0.0f, 0.5f };
    CHECK(evd_plan(&v, &p, 1U, &e1, &full, &f) == EVD_GUARD);
    seg_t turn = { .type = SEG_TURN };
    CHECK(evd_plan(&v, &p, 1U, &e1, &turn, &f) == EVD_GUARD);
}

static void exec(void)
{
    evd_t v;
    seg_t sg = line(1.0f, 0U);
    map_frame_t f = { .s = 4.0f };
    evd_init(&v);
    evd_set_ground(&v, GND_FAR, GND_FAR);
    (void)plan_pt(&v, &sg, 0.0f, 0.0f, 4.5f);                       /* y_cmd -0.375, s_clear 5.3 */

    REQ("REQ-EVD-02: trapezoidal lateral profile, outward 0.15 m/s and 0.3 m/s2, return 0.08 m/s");
    CHECK(evd_active(&v));                                           /* s < s_clear before any motion */
    float vmax = 0.0f, amax = 0.0f, vprev = 0.0f, t = 0.0f;
    while (t < 10.0f && fabsf(v.y_off - v.y_cmd) > 1e-6f) {
        const float y0 = v.y_off;
        (void)evd_step(&v, &f, GND_FAR, GND_FAR, DT);
        const float vy = (v.y_off - y0) / DT;
        vmax = fmaxf(vmax, fabsf(vy));
        if (fabsf(v.y_off - v.y_cmd) > 1e-6f) { amax = fmaxf(amax, fabsf(vy - vprev) / DT); }   /* not the final snap */
        vprev = vy;
        t += DT;
    }
    CHECK_NEAR(v.y_off, -0.375, 1e-5);
    CHECK(vmax <= 0.15f + 1e-4f && vmax > 0.14f);
    CHECK(amax <= 0.3f + 0.01f);
    CHECK(t > 2.5f && t < 3.5f);                                     /* 0.375 m at 0.15 m/s plus the ramps */
    f.s = 5.0f;                                                      /* still before s_clear: offset kept */
    for (int i = 0; i < 100; i++) { (void)evd_step(&v, &f, GND_FAR, GND_FAR, DT); }
    CHECK_NEAR(v.y_off, -0.375, 1e-5);
    f.s = 5.4f;                                                      /* past s_clear: back to 0 */
    vmax = 0.0f;
    vprev = v.y_off;
    for (t = 0.0f; t < 10.0f && fabsf(v.y_off) > 1e-6f; t += DT) {
        (void)evd_step(&v, &f, GND_FAR, GND_FAR, DT);
        vmax = fmaxf(vmax, fabsf(v.y_off - vprev) / DT);
        vprev = v.y_off;
    }
    CHECK(vmax <= 0.08f + 1e-4f && vmax > 0.07f);
    CHECK_NEAR(v.y_off, 0.0, 1e-5);

    REQ("REQ-EVD-04: active while |y_off| > 0.01 m or s < s_clear");
    CHECK(!evd_active(&v));                                          /* s 5.4 > 5.3, y_off 0 */
    v.y_off = 0.02f;
    CHECK(evd_active(&v));
    v.y_off = 0.0f;
    f.s = 5.2f;
    (void)evd_step(&v, &f, GND_FAR, GND_FAR, DT);
    CHECK(evd_active(&v));
    evd_t fresh;
    evd_init(&fresh);
    CHECK(!evd_active(&fresh));

    REQ("REQ-EVD-02: moving towards a side whose ground state is NOMINAL or worse freezes y_off at the measured edge");
    evd_init(&v);
    evd_set_ground(&v, GND_FAR, GND_FAR);
    (void)plan_pt(&v, &sg, 0.0f, 0.0f, 4.5f);
    f.s = 4.0f;
    gnd_side_t right = GND_FAR;
    for (int i = 0; i < 400 && v.y_off > -0.2f; i++) { (void)evd_step(&v, &f, GND_FAR, right, DT); }
    right = GND_NOMINAL;                                             /* outer footprint on the boundary */
    (void)evd_step(&v, &f, GND_FAR, right, DT);
    const float held = v.y_off;
    CHECK(held < -0.19f && held > -0.25f);
    CHECK(v.frozen && evd_state(&v) == EVD_BLOCKED);                 /* -0.2 does not clear the band of +-0.375 */
    for (int i = 0; i < 200; i++) { (void)evd_step(&v, &f, GND_FAR, right, DT); }
    CHECK_NEAR(v.y_off, held, 1e-6);
    f.s = 5.4f;                                                      /* the way back is never held */
    for (int i = 0; i < 600; i++) { (void)evd_step(&v, &f, GND_FAR, right, DT); }
    CHECK_NEAR(v.y_off, 0.0, 1e-5);
    CHECK(!v.frozen);

    REQ("REQ-EVD-02, D-70: no motion towards the left while its state is UNKNOWN (open decision, PHASE6_OBSTACLES.md 3)");
    evd_init(&v);
    v.y_cmd = 0.4f;
    v.s_clear = 9.0f;
    v.b_lo = -0.2f;
    v.b_hi = 0.6f;
    f.s = 4.0f;
    for (int i = 0; i < 100; i++) { (void)evd_step(&v, &f, GND_UNKNOWN, GND_FAR, DT); }
    CHECK_NEAR(v.y_off, 0.0, 1e-9);
    CHECK(v.frozen && evd_state(&v) == EVD_BLOCKED);
}

void t_evd(void)
{
    (void)par_init();
    plan();
    guard();
    exec();
}
