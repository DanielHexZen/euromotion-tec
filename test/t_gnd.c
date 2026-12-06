#include "gnd.h"
#include "par.h"
#include "test.h"

/* S2 sample whose vertical drop below the sensor is h (m), at time t (ms). */
static vl_meas_t s2(float h, uint8_t status, uint32_t t_ms)
{
    const float r = h / sinf(par()->lat_tilt);
    return (vl_meas_t){ .range_m = r, .status = status, .signal_kcps = 10.0f, .t_us = t_ms * 1000U };
}

static uint32_t feed(gnd_t *g, float h, uint32_t t_ms, uint32_t n)
{
    for (uint32_t k = 0U; k < n; k++, t_ms += 20U) {
        const vl_meas_t m = s2(h, VL_ST_VALID, t_ms);
        gnd_on_meas(g, VL_S2, &m, 0.0f, 0.0f);
    }
    return t_ms;
}

void t_gnd(void)
{
    gnd_t g;
    gnd_edge_ev_t ev;
    (void)par_init();
    const float h0 = par()->lat_h;

    REQ("REQ-GND-01: S2 classes from height and spread (D-70, REQ-LAT-07)");
    gnd_init(&g);
    uint32_t t = feed(&g, h0, 0U, 5U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_PATH);
    t = feed(&g, h0 + 0.05f, t, 5U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_DROP);
    gnd_init(&g);
    t = feed(&g, h0 - 0.04f, 0U, 6U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_EDGE_UP);
    gnd_init(&g);
    t = 0U;
    for (uint32_t k = 0U; k < 10U; k++, t += 20U) {           /* grass: 2 cm scatter */
        const vl_meas_t m = s2(h0 + ((k & 1U) ? 0.02f : -0.02f) * 0.5f, VL_ST_VALID, t);
        gnd_on_meas(&g, VL_S2, &m, 0.0f, 0.0f);
    }
    CHECK(gnd_class(&g, VL_S2) == GND_CL_GRASS);

    REQ("REQ-GND-01: debounce gnd_n_deb = 2, event time = first sample of the new class");
    gnd_init(&g);
    t = feed(&g, h0, 0U, 5U);
    while (gnd_pop_edge_event(&g, &ev)) {}
    const uint32_t t_first = t;
    t = feed(&g, h0 + 0.05f, t, 1U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_PATH);              /* one sample is not enough */
    t = feed(&g, h0 + 0.05f, t, 1U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_DROP);
    CHECK(gnd_pop_edge_event(&g, &ev) && ev.from == GND_CL_PATH && ev.to == GND_CL_DROP && ev.t_us == t_first * 1000U && ev.id == VL_S2);
    CHECK(!gnd_pop_edge_event(&g, &ev));

    REQ("REQ-GND-03: events both directions, none via UNKNOWN; staleness");
    t = feed(&g, h0, t, 8U);   /* the step raises the spread: DROP -> GRASS -> PATH (OQ-12) */
    CHECK(gnd_pop_edge_event(&g, &ev) && ev.from == GND_CL_GRASS && ev.to == GND_CL_PATH);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_PATH);
    for (uint32_t k = 0U; k < 3U; k++, t += 20U) {
        const vl_meas_t m = s2(h0, 4U, t);                    /* invalid status */
        gnd_on_meas(&g, VL_S2, &m, 0.0f, 0.0f);
    }
    CHECK(gnd_class(&g, VL_S2) == GND_CL_UNKNOWN);
    t = feed(&g, h0 + 0.05f, t, 3U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_DROP);
    CHECK(!gnd_pop_edge_event(&g, &ev));                      /* PATH -> UNKNOWN -> DROP: no event */
    gnd_step(&g, (t + 300U) * 1000U);                         /* > vl_timeout without a sample */
    CHECK(gnd_class(&g, VL_S2) == GND_CL_UNKNOWN);
    CHECK(!gnd_pop_edge_event(&g, &ev));

    REQ("REQ-GND-01: signal fail looking far down is DROP, near is UNKNOWN");
    gnd_init(&g);
    t = 0U;
    for (uint32_t k = 0U; k < 3U; k++, t += 20U) {
        const vl_meas_t m = s2(h0 + 0.2f, VL_ST_SIGNAL_FAIL, t);
        gnd_on_meas(&g, VL_S2, &m, 0.0f, 0.0f);
    }
    CHECK(gnd_class(&g, VL_S2) == GND_CL_DROP);

    REQ("REQ-LAT-07: +2 deg roll is compensated (theta_eff = theta + roll for S2)");
    gnd_init(&g);
    const float roll = 2.0f * DEG2RAD_F;
    t = 0U;
    for (uint32_t k = 0U; k < 5U; k++, t += 20U) {
        const vl_meas_t m = { .range_m = h0 / sinf(par()->lat_tilt + roll), .status = VL_ST_VALID, .t_us = t * 1000U };
        gnd_on_meas(&g, VL_S2, &m, roll, 0.0f);
    }
    CHECK(gnd_class(&g, VL_S2) == GND_CL_PATH);

    REQ("REQ-GND-02, D-70, D-84: right side from S2 (PATH far, GRASS nominal, EDGE_UP/DROP too close = interlock), left unknown");
    gnd_init(&g);
    t = feed(&g, h0, 0U, 5U);
    CHECK(gnd_side(&g, GND_RIGHT) == GND_FAR);
    CHECK(gnd_side(&g, GND_LEFT) == GND_UNKNOWN);
    CHECK(!gnd_interlock(&g));
    t = 0U;
    for (uint32_t k = 0U; k < 10U; k++, t += 20U) {           /* grass: nominal boundary, no interlock */
        const vl_meas_t m = s2(h0 + ((k & 1U) ? 0.01f : -0.01f), VL_ST_VALID, t);
        gnd_on_meas(&g, VL_S2, &m, 0.0f, 0.0f);
    }
    CHECK(gnd_class(&g, VL_S2) == GND_CL_GRASS);
    CHECK(gnd_side(&g, GND_RIGHT) == GND_NOMINAL && !gnd_interlock(&g));
    t = feed(&g, h0 - 0.04f, t, 8U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_EDGE_UP);
    CHECK(gnd_side(&g, GND_RIGHT) == GND_TOO_CLOSE && gnd_interlock(&g));
    t = feed(&g, h0, t, 8U);
    CHECK(gnd_side(&g, GND_RIGHT) == GND_FAR && !gnd_interlock(&g));
    t = feed(&g, h0 + 0.05f, t, 3U);
    CHECK(gnd_class(&g, VL_S2) == GND_CL_DROP && gnd_interlock(&g));
    gnd_step(&g, (t + 300U) * 1000U);                         /* stale: UNKNOWN releases the interlock input */
    CHECK(gnd_side(&g, GND_RIGHT) == GND_UNKNOWN && !gnd_interlock(&g));
    vl_meas_t other = s2(h0 + 0.1f, VL_ST_VALID, t);
    gnd_on_meas(&g, VL_F1, &other, 0.0f, 0.0f);               /* other sensors are ignored */
    CHECK(gnd_class(&g, VL_S2) == GND_CL_UNKNOWN);

    REQ("REQ-GND-03, D-85: edge observation point = footprint centre at lat_h / tan(lat_tilt) (0.152 m at lat_h 0.088, 30 deg, D-96), override gnd_edge_d");
    {
        float sx, sy;
        CHECK(gnd_edge_obs(&sx, &sy));
        CHECK_NEAR(sx, par()->lat_x, 1e-6);
        CHECK_NEAR(sy, -(par()->lat_y + par()->lat_h / tanf(par()->lat_tilt)), 1e-6);
        CHECK_NEAR(par()->lat_h / tanf(par()->lat_tilt), 0.152, 0.002);
        CHECK(par_set(622U, 0.30f) == ST_OK);
        CHECK(gnd_edge_obs(&sx, &sy) && fabsf(sy + (par()->lat_y + 0.30f)) < 1e-6f);
        CHECK(par_set(622U, 0.0f) == ST_OK);
        par_set_stationary(true);
        CHECK(par_set(670U, 0.0f) == ST_OK);                  /* horizontal view: no footprint on the path */
        CHECK(!gnd_edge_obs(&sx, &sy));
        CHECK(par_set(670U, 0.262f) == ST_OK);
    }

    REQ("REQ-VL-10: LATCAL median (odd, even, empty)");
    {
        float a[5] = { 0.30f, 0.27f, 0.90f, 0.26f, 0.28f };
        CHECK_NEAR(gnd_median(a, 5U), 0.28f, 1e-6);
        float b[4] = { 4.0f, 1.0f, 3.0f, 2.0f };
        CHECK_NEAR(gnd_median(b, 4U), 2.5f, 1e-6);
        CHECK(isnan(gnd_median(b, 0U)));
    }
}
