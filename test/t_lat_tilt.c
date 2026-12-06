/* t_lat_tilt — S2 tilt geometry of spec §7.13.4 against a ray cast (REQ-LAT-04..07, REQ-VL-08).
 * The S2 ground classifier in gnd (REQ-LAT-07, h = r·sin(theta + roll), h0 = lat_h) and the closed-form
 * geometry come first. With D-90 the landmark sensor is the horizontal L1: REQ-LAT-04 reduces to r_lat = r·cos(roll)
 * (checked through lat_on_meas), and S2 is masked from gnd near a bin window (REQ-GND-02).
 * REQ-VL-08 `VL_CFG` tilt per sensor is not covered (vl.c has no tilt field). */
#include <math.h>

#include "gnd.h"
#include "par.h"
#include "t_lat.h"
#include "test.h"

#define BETA_RAD 0.1309f          /* lat_beta 7.5 deg of the 7.13.4 table; the parameter 672 holds 0.131 */

/* Ray cast in double. Sensor at (0, 0, h0), S2 view (0, -cos th, -sin th) rotated about the body x axis
 * by the roll phi (positive lifts +y). Plane: ground at height zg, or wall (vertical) at y = -D. */
typedef struct { double r, hit_y, hit_z; } hit_t;

static hit_t cast(double h0, double th, double phi, bool wall, double v)
{
    const double dy = -cos(th) * cos(phi) + sin(th) * sin(phi);
    const double dz = -cos(th) * sin(phi) - sin(th) * cos(phi);
    const double t = wall ? (-v / dy) : ((h0 - v) / -dz);          /* v: wall distance D or ground height zg */
    return (hit_t){ .r = t, .hit_y = dy * t, .hit_z = h0 + dz * t };
}

/* feed n identical samples; returns the most recent height gnd computed */
static float feed(gnd_t *g, double r, float roll, uint32_t n)
{
    float h = 0.0f;
    for (uint32_t k = 0U; k < n; k++) {
        const vl_meas_t m = { .range_m = (float)r, .status = VL_ST_VALID, .signal_kcps = 10.0f,
                              .t_us = k * 20000U };
        gnd_on_meas(g, VL_S2, &m, roll, 0.0f);
        const uint8_t i = (uint8_t)((g->s.h_i + (uint8_t)par()->gnd_sd_n - 1U) % (uint8_t)par()->gnd_sd_n);
        h = g->s.h[i];
    }
    return h;
}

void t_lat_tilt(void)
{
    (void)par_init();
    par_set_stationary(true);
    const double h0 = (double)par()->lat_h;
    static const double TH_DEG[3] = { 13.0, 15.0, 19.0 }, ROLL_DEG[3] = { -2.0, 0.0, 2.0 };
    /* spec 7.13.4 table, cm: D_ax, D_near, D_far, footprint length, r_ax, shift per deg roll, z error per deg */
    static const double TAB[3][7] = { { 30.3, 18.7, 72.7, 54.0, 31.1, 2.4, 0.53 },
                                      { 26.1, 16.9, 53.2, 36.0, 27.0, 1.8, 0.46 },
                                      { 20.3, 14.0, 34.4, 20.0, 21.5, 1.15, 0.35 } };

    REQ("REQ-VL-08, REQ-LAT-05: closed-form geometry reproduces the table of 7.13.4 (h = 7 cm, beta 7.5 deg)");
    for (int a = 0; a < 3; a++) {
        const double th = TH_DEG[a] * M_PI / 180.0, be = (double)BETA_RAD, ht = 0.07;   /* the table is for h = 7 cm */
        const double dax = ht / tan(th), dn = ht / tan(th + be), df = ht / tan(th - be);
        CHECK_NEAR(dax * 100.0, TAB[a][0], 0.06);
        CHECK_NEAR(dn * 100.0, TAB[a][1], 0.06);
        CHECK_NEAR(df * 100.0, TAB[a][2], 0.06);
        CHECK_NEAR((df - dn) * 100.0, TAB[a][3], 0.6);
        CHECK_NEAR(ht / sin(th) * 100.0, TAB[a][4], 0.06);
        const double dd = ht / (sin(th) * sin(th)) * (M_PI / 180.0) * 100.0;         /* d(D_ax)/d(theta) per deg, first order */
        CHECK_NEAR(dd, TAB[a][5], 0.06);
        CHECK_NEAR(dax * 0.0175 * 100.0, TAB[a][6], 0.01);                          /* z error per deg uncompensated */
    }

    REQ("REQ-LAT-07, REQ-LAT-04: r_lat and z of flat path, edging, drop and wall within 2 mm; roll compensated");
    for (int a = 0; a < 3; a++) {
        CHECK(par_set(670U, (float)(TH_DEG[a] * M_PI / 180.0)) == ST_OK);
        const double th = (double)par()->lat_tilt;
        for (int b = 0; b < 3; b++) {
            const double phi = ROLL_DEG[b] * M_PI / 180.0;
            const double te = th + phi;                                            /* S2: theta_eff = theta + roll */
            gnd_t g;

            hit_t f = cast(h0, th, phi, false, 0.0);                               /* flat path */
            CHECK_NEAR(f.r * cos(te), -f.hit_y, 0.002);                            /* r_lat = r cos(theta_eff) */
            CHECK_NEAR(h0 - f.r * sin(te), 0.0, 0.002);                            /* z = h - r sin(theta_eff) = 0 */
            gnd_init(&g);
            CHECK_NEAR(feed(&g, f.r, (float)phi, 6U), h0, 0.002);
            CHECK(gnd_class(&g, VL_S2) == GND_CL_PATH);                            /* stays PATH with roll compensation */

            hit_t e = cast(h0, th, phi, false, 0.03);                              /* 3 cm edging */
            CHECK_NEAR(h0 - e.r * sin(te), 0.03, 0.002);
            gnd_init(&g);
            CHECK_NEAR(feed(&g, e.r, (float)phi, 6U), h0 - 0.03, 0.002);
            CHECK(gnd_class(&g, VL_S2) == GND_CL_EDGE_UP);

            hit_t d = cast(h0, th, phi, false, -0.05);                             /* 5 cm drop */
            CHECK_NEAR(h0 - d.r * sin(te), -0.05, 0.002);
            gnd_init(&g);
            CHECK_NEAR(feed(&g, d.r, (float)phi, 6U), h0 + 0.05, 0.002);
            CHECK(gnd_class(&g, VL_S2) == GND_CL_DROP);

            hit_t w = cast(h0, th, phi, true, 0.12);                               /* wall 12 cm from the sensor */
            CHECK_NEAR(w.r * cos(te), 0.12, 0.002);
            CHECK_NEAR(h0 - w.r * sin(te), h0 - 0.12 * tan(te), 0.002);
            gnd_init(&g);
            CHECK_NEAR(feed(&g, w.r, (float)phi, 6U), 0.12 * tan(te), 0.002);
            CHECK(gnd_class(&g, VL_S2) == GND_CL_EDGE_UP);                         /* wall nearer than the footprint */

            gnd_init(&g);                                                          /* without compensation */
            const double z_unc = h0 - (double)feed(&g, f.r, 0.0f, 6U);
            CHECK_NEAR(fabs(z_unc), (h0 / tan(th)) * fabs(phi) * 1.0, 0.25 * (h0 / tan(th)) * fabs(phi) + 1.0e-4);
        }
    }

    REQ("REQ-LAT-04, D-90: L1 horizontal beam, wall 30 cm to the right, roll -2/0/+2 deg: r = D / cos(roll), r_lat = D within 2 mm");
    for (int b = 0; b < 3; b++) {
        const double phi = ROLL_DEG[b] * M_PI / 180.0;
        const lm_t face = { .type = LM_FACE, .side = -1, .s_from = 1.0f, .s_to = 3.1f, .px = 0.0f,
                            .py = par()->lm_y - 0.30f, .tx = 1.0f, .ty = 0.0f, .sigma = 0.005f };
        latrig_t r;
        lat_out_t o;
        rig_init(&r, &face, 1U);
        for (int i = 0; i < 250; i++) { rig_raw(&r, 1.0f + 0.008f * (float)i, (float)(0.30 / cos(phi)), (float)phi, 0.0f, 0.0f, true); }
        rig_step(&r, 3.4f, 0.30f, 0.0f);
        CHECK(rig_drain(&r, LAT_FACE_RANGE, &o) == 1);
        CHECK_NEAR(o.v[0], 0.30, 0.002);
    }

    REQ("REQ-GND-02, D-90, D-93: with lat_en 1 S2 is masked within lat_gnd_mask of a bin window; unmasked, the bin face trips the interlock");
    CHECK(par_set(675U, 1.0f) == ST_OK);
    for (int masked = 0; masked < 2; masked++) {
        const lm_t bin = { .type = LM_FACE, .side = -1, .s_from = 1.0f, .s_to = 3.1f, .px = 0.0f,
                           .py = par()->lm_y - 0.30f, .tx = 1.0f, .ty = 0.0f, .sigma = 0.005f };
        latrig_t r;
        gnd_t g;
        rig_init(&r, &bin, 1U);
        gnd_init(&g);
        lat_bind_gnd(&r.l, &g);
        const double th = (double)par()->lat_tilt;
        const hit_t path = cast(h0, th, 0.0, false, 0.0);
        const hit_t face = cast(h0, th, 0.0, true, 0.30 - (double)par()->lat_y);   /* bin face seen by S2 */
        bool tripped = false;
        for (float s = 0.0f; s < 5.0f; s += 0.006f) {
            const lat_ctx_t c = { .s_seg_m = s, .drive = true };
            lat_set_ctx(&r.l, &c);
            const bool on_bin = s >= 0.8f && s <= 3.3f;                            /* physical extent: window +- 0.2 m */
            const vl_meas_t m = { .range_m = (float)(on_bin ? face.r : path.r), .status = VL_ST_VALID,
                                  .signal_kcps = 10.0f, .t_us = (uint32_t)(s * (1.0e6f / 0.3f)) };
            if (!masked || !lat_near_window(&r.l, par()->lat_gnd_mask)) { gnd_on_meas(&g, VL_S2, &m, 0.0f, 0.0f); }
            tripped = tripped || gnd_interlock(&g);
        }
        CHECK(tripped == (masked == 0));
        if (masked) {                                                          /* D-93: lat_en 0 never masks */
            const lat_ctx_t c = { .s_seg_m = 2.0f, .drive = true };
            lat_set_ctx(&r.l, &c);
            CHECK(lat_near_window(&r.l, par()->lat_gnd_mask));
            CHECK(par_set(675U, 0.0f) == ST_OK);
            CHECK(!lat_near_window(&r.l, par()->lat_gnd_mask));
        }
    }

    (void)par_set(670U, 0.262f);
}
