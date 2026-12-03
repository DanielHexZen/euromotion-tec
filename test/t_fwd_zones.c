#include "fwd.h"
#include "par.h"
#include "test.h"

static void putz(fwd_t *f, uint8_t id, uint8_t zone, float r, uint8_t st, uint32_t t_ms)
{
    const vl_meas_t m = { .range_m = r, .status = st, .t_us = t_ms * 1000U };
    fwd_on_meas(f, id, &m, zone);
}

/* both sensors, one zone per 20 ms slot in the order L, C, R: every zone is refreshed every 60 ms */
static uint32_t cycle(fwd_t *f, const float r1[3], const float r2[3], uint32_t t_ms, uint32_t rounds, float v)
{
    for (uint32_t k = 0U; k < rounds; k++) {
        for (uint8_t z = 0U; z < 3U; z++, t_ms += 20U) {
            putz(f, VL_F1, (uint8_t)(FWD_Z_L + z), r1[z], VL_ST_VALID, t_ms);
            putz(f, VL_F2, (uint8_t)(FWD_Z_L + z), r2[z], VL_ST_VALID, t_ms);
            fwd_step(f, v, t_ms * 1000U);
        }
    }
    return t_ms;
}

void t_fwd_zones(void)
{
    fwd_t f;
    fwd_pt_t p[FWD_PTS_MAX];
    (void)par_init();
    const par_t *q = par();
    const float far3[3] = { 2.0f, 2.0f, 2.0f };

    REQ("REQ-FWD-02: reflex on the minimum over the zones of a sensor");
    fwd_init(&f);
    uint32_t t = cycle(&f, far3, far3, 0U, 3U, 0.3f);
    CHECK(!fwd_reflex(&f) && !fwd_stale(&f));
    const float near_r[3] = { 2.0f, 2.0f, 0.25f };                  /* only the right zone of F1 sees the obstacle */
    t = cycle(&f, near_r, far3, t, 3U, 0.3f);
    CHECK(fwd_reflex(&f));
    CHECK_NEAR(fwd_range(&f, 0U), 0.25f, 1e-6);
    CHECK_NEAR(fwd_range(&f, 1U), 2.0f, 1e-6);
    fwd_init(&f);
    t = cycle(&f, far3, far3, 0U, 3U, 0.3f);
    const float mid[3] = { 0.5f, 2.0f, 2.0f };                       /* inside fwd_slow_range 0.6 m (D-100) */
    t = cycle(&f, far3, mid, t, 3U, 0.3f);
    CHECK(!fwd_reflex(&f));                                          /* 0.5 m: governor, no reflex */
    CHECK_NEAR(fwd_v_limit(&f), q->fwd_v_slow, 1e-6);

    REQ("REQ-FWD-02: up to 6 points (bearing, range) in the body frame, from the sensor mount and the zone bearing");
    fwd_init(&f);
    const float r1[3] = { 1.0f, 1.0f, 1.0f }, r2[3] = { 1.2f, 1.2f, 1.2f };
    t = cycle(&f, r1, r2, 0U, 3U, 0.0f);
    CHECK(fwd_obstacles(&f, p, FWD_PTS_MAX) == 6U);
    float px = q->fwd_x + 1.0f * cosf(q->fwd_zone_ang), py = q->fwd_y + 1.0f * sinf(q->fwd_zone_ang);
    CHECK_NEAR(p[0].bearing, atan2f(py, px), 1e-5);                  /* F1, left zone */
    CHECK_NEAR(p[0].range, hypotf(px, py), 1e-5);
    px = q->fwd_x + 1.0f;
    py = q->fwd_y;
    CHECK_NEAR(p[1].bearing, atan2f(py, px), 1e-5);                  /* F1, centre zone */
    px = q->fwd_x + 1.2f * cosf(q->fwd_zone_ang);
    py = -q->fwd_y - 1.2f * sinf(q->fwd_zone_ang);
    CHECK_NEAR(p[5].bearing, atan2f(py, px), 1e-5);                  /* F2, right zone */
    CHECK(p[5].bearing < 0.0f && p[0].bearing > 0.0f);
    CHECK(fwd_obstacles(&f, p, 4U) == 4U);                           /* max respected */

    REQ("REQ-FWD-02: free zones (signal fail) give no point; a zone older than 70 ms gives none, the reflex min keeps it");
    fwd_init(&f);
    t = cycle(&f, far3, far3, 0U, 3U, 0.0f);
    putz(&f, VL_F1, FWD_Z_C, 0.0f, VL_ST_SIGNAL_FAIL, t);
    fwd_step(&f, 0.0f, t * 1000U);
    CHECK(fwd_obstacles(&f, p, FWD_PTS_MAX) == 5U);
    CHECK(isfinite(fwd_range(&f, 0U)));
    fwd_step(&f, 0.0f, (t + 80U) * 1000U);                           /* all zones 80..140 ms old */
    CHECK(fwd_obstacles(&f, p, FWD_PTS_MAX) == 0U);
    CHECK(!fwd_stale(&f));                                           /* still within vl_timeout */
    fwd_step(&f, 0.0f, (t + 300U) * 1000U);
    CHECK(fwd_stale(&f));

    REQ("REQ-FWD-02: plausibility gate per zone; an obstacle that stays is accepted from its second sample");
    fwd_init(&f);
    t = cycle(&f, far3, far3, 0U, 3U, 0.2f);
    putz(&f, VL_F1, FWD_Z_L, 0.2f, VL_ST_VALID, t);
    fwd_step(&f, 0.2f, t * 1000U);
    t += 60U;
    CHECK_NEAR(fwd_range(&f, 0U), 2.0f, 1e-6);                       /* first sample 2.0 -> 0.2 rejected */
    putz(&f, VL_F1, FWD_Z_L, 0.2f, VL_ST_VALID, t);
    fwd_step(&f, 0.2f, t * 1000U);
    CHECK_NEAR(fwd_range(&f, 0U), 0.2f, 1e-6);

    REQ("REQ-FWD-02: single ROI (zone 0) keeps REQ-FWD-01 and gives one point per sensor");
    fwd_init(&f);
    for (uint32_t k = 0U; k < 5U; k++, t += 20U) {
        putz(&f, VL_F1, FWD_Z_ALL, 1.0f, VL_ST_VALID, t);
        putz(&f, VL_F2, FWD_Z_ALL, 1.5f, VL_ST_VALID, t);
        fwd_step(&f, 0.0f, t * 1000U);
    }
    CHECK(fwd_obstacles(&f, p, FWD_PTS_MAX) == 2U);
    CHECK_NEAR(p[0].bearing, atan2f(q->fwd_y, q->fwd_x + 1.0f), 1e-5);
    CHECK_NEAR(p[1].bearing, atan2f(-q->fwd_y, q->fwd_x + 1.5f), 1e-5);
    CHECK_NEAR(fwd_range(&f, 0U), 1.0f, 1e-6);
}
