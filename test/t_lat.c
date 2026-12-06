/* t_lat — lateral landmarks of spec 7.15: face fit, post notch, suppression, reach
 * (REQ-LAT-01, REQ-LAT-02, REQ-LAT-03, REQ-LAT-05, REQ-LAT-06 with L1 of D-90; REQ-LAT-04 is in t_lat_tilt). */
#include <math.h>

#include "t_lat.h"

static lm_t face_lm(float s_from, float s_to, float d_h)
{
    return (lm_t){ .type = LM_FACE, .side = -1, .s_from = s_from, .s_to = s_to, .px = 0.0f,
                   .py = par()->lm_y - d_h, .tx = 1.0f, .ty = 0.0f, .sigma = 0.005f };
}

static lm_t post_lm(float s_from, float s_to)
{
    return (lm_t){ .type = LM_POST, .side = -1, .s_from = s_from, .s_to = s_to, .px = 2.5f,
                   .py = par()->lm_y - 0.15f, .tx = 1.0f, .ty = 0.0f, .r_post = 0.03f, .sigma = 0.005f };
}

/* n samples over [s0, s0+span], horizontal range r0 + sin(delta)(s - s0) + noise, then one step past the window */
static void run_face(latrig_t *r, float s0, float span, int n, float r0, float delta, float sig, uint32_t *rng,
                     float dtheta)
{
    for (int i = 0; i < n; i++) {
        const float s = s0 + span * (float)i / (float)(n - 1);
        rig_step2(r, s, r0 + sinf(delta) * (s - s0) + sig * gauss(rng), 0.0f, dtheta * (float)i / (float)(n - 1),
                  0.0f, true);
    }
    rig_step(r, s0 + span + 0.2f, r0, 0.0f);
}

/* post: background r_bg, a box notch of depth `depth` and width `w` centred at sc, spacing ds, noise sig */
static void run_post(latrig_t *r, float r_bg, float depth, float w, float sc, float ds, float sig, uint32_t *rng)
{
    for (float s = 1.0f; s < 4.2f; s += ds) {
        const bool in = fabsf(s - sc) <= 0.5f * w;
        rig_step(r, s, (in ? r_bg - depth : r_bg) + sig * gauss(rng), 0.0f);
    }
}

void t_lat(void)
{
    (void)par_init();
    par_set_stationary(true);
    uint32_t rng = 777U;
    latrig_t r;
    lat_out_t h, fr, po;
    const float DEG = DEG2RAD_F;

    REQ("REQ-LAT-01: noiseless 0.5 deg face heading within 0.05 deg, range at the last sample, outputs once");
    lm_t f = face_lm(1.0f, 3.1f, 0.2f);
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.5f * DEG, 0.0f, &rng, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 1);
    CHECK_NEAR(h.v[0] * RAD2DEG_F, 0.5, 0.05);
    CHECK(h.kind == LAT_HEADING && h.lm == 0U);
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.5f * DEG, 0.0f, &rng, 0.0f);
    CHECK(rig_drain(&r, LAT_FACE_RANGE, &fr) == 1);
    CHECK_NEAR(fr.v[0], 0.2 + sin(0.5 * M_PI / 180.0) * 2.0, 0.001);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);                 /* the window closed once */

    REQ("REQ-LAT-01: sigma_r 2 cm, span 2 m, N 250: unbiased within 0.05 deg, scatter and variance as 12 rms^2/(N span^2)");
    {
        const double sig0 = sqrt(12.0) * 0.02 / (sqrt(250.0) * 2.0);              /* rad, about 0.125 deg */
        const int K = 300;
        double sum = 0.0, sq = 0.0, nis = 0.0, sq_r = 0.0;
        int ok = 0;
        for (int k = 0; k < K; k++) {
            rig_init(&r, &f, 1U);
            run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.5f * DEG, 0.02f, &rng, 0.0f);
            const int nh = rig_drain(&r, LAT_HEADING, &h);
            if (nh != 1) { continue; }
            const double e = (double)h.v[0] - 0.5 * M_PI / 180.0;
            sum += e; sq += e * e; nis += e * e / (double)h.var; ok++;
            CHECK((double)h.var >= 0.8 * sig0 * sig0);
        }
        CHECK(ok == K);
        CHECK(fabs(sum / ok) * 180.0 / M_PI < 0.05);
        CHECK_NEAR(sqrt(sq / ok) / sig0, 1.0, 0.2);
        CHECK(nis / ok < 1.0);
        /* range at the last sample: error scale 2 sigma_r / sqrt(N) = 2.5 mm */
        for (int k = 0; k < 100; k++) {
            rig_init(&r, &f, 1U);
            run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.5f * DEG, 0.02f, &rng, 0.0f);
            if (rig_drain(&r, LAT_FACE_RANGE, &fr) == 0) { continue; }
            const double e = (double)fr.v[0] - (0.2 + sin(0.5 * M_PI / 180.0) * 2.0);
            sq_r += e * e;
        }
        CHECK(sqrt(sq_r / 100.0) < 0.005);
    }

    REQ("REQ-LAT-01: heading from the face direction: a face along +y (psi 90 deg) gives theta_m near 90 deg");
    f = face_lm(1.0f, 3.1f, 0.2f);
    f.tx = 0.0f; f.ty = 1.0f;
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 250, 0.2f, -0.3f * DEG, 0.0f, &rng, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 1);
    CHECK_NEAR(h.v[0] * RAD2DEG_F, 90.0 - 0.3, 0.05);                /* S2: delta = asin(b) */

    REQ("REQ-LAT-01: rejected: span < lat_span_min, N < lat_n_min, rms > lat_rms_max, EKF heading change >= 0.5 deg");
    f = face_lm(1.0f, 3.1f, 0.2f);
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 0.8f, 250, 0.2f, 0.0f, 0.0f, &rng, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 40, 0.2f, 0.0f, 0.0f, &rng, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.0f, 0.06f, &rng, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.0f, 0.0f, &rng, 0.6f * DEG);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.0f, 0.0f, &rng, 0.4f * DEG);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 1);

    REQ("REQ-LAT-01: lat_n_max closes the window early");
    CHECK(par_set(655U, 100.0f) == ST_OK);
    rig_init(&r, &f, 1U);
    for (int i = 0; i < 150; i++) { rig_step(&r, 1.0f + 0.008f * (float)i, 0.2f, 0.0f); }
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);                       /* span 0.8 m at N = 100 */
    CHECK(par_set(655U, 400.0f) == ST_OK);

    REQ("REQ-LAT-03: suppressed while |y_off| > 0.1 m or not in DRIVE/FINAL: no outputs, window discarded");
    rig_init(&r, &f, 1U);
    for (int i = 0; i < 250; i++) { rig_step2(&r, 1.0f + 0.008f * (float)i, 0.2f, 0.0f, 0.0f, i == 100 ? 0.15f : 0.0f, true); }
    rig_step(&r, 3.3f, 0.2f, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);
    rig_init(&r, &f, 1U);
    for (int i = 0; i < 250; i++) { rig_step2(&r, 1.0f + 0.008f * (float)i, 0.2f, 0.0f, 0.0f, 0.0f, i != 100); }
    rig_step(&r, 3.3f, 0.2f, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);
    rig_init(&r, &f, 1U);
    for (int i = 0; i < 250; i++) { rig_step2(&r, 1.0f + 0.008f * (float)i, 0.2f, 0.0f, 0.0f, 0.1f, true); }
    rig_step(&r, 3.3f, 0.2f, 0.0f);
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 1);                       /* exactly 0.1 m is not above the limit */
    rig_init(&r, &f, 1U);
    run_face(&r, 1.0f, 2.0f, 250, 0.2f, 0.0f, 0.0f, &rng, 0.0f);
    rig_step2(&r, 4.0f, 0.2f, 0.0f, 0.0f, 0.3f, true);                /* pending output dropped when suppressed */
    CHECK(rig_drain(&r, LAT_HEADING, &h) == 0);

    REQ("REQ-LAT-05, D-90: landmarks beyond lat_r_max or on the left side are unusable");
    {
        const float df = par()->lat_r_max;
        lm_t two[2] = { face_lm(1.0f, 3.1f, df - 0.02f), face_lm(1.0f, 3.1f, df + 0.02f) };
        rig_init(&r, two, 2U);
        CHECK(r.l.n == 2U && r.l.e[0].usable && !r.l.e[1].usable);
        two[0] = face_lm(1.0f, 3.1f, 0.2f);
        two[0].side = 1;
        rig_init(&r, two, 1U);
        CHECK(!r.l.e[0].usable);
    }

    REQ("REQ-LAT-02: post notch centre within 1 cm over random phase and noise; q = r_s + (r_min + r_post) u_s");
    {
        lm_t p = post_lm(1.0f, 4.0f);
        const float bg = 0.26f;                                         /* background behind the post: thr = 0.5 bg = 0.13 m */
        const float rmin = 0.12f, w = 2.0f * 0.03f + 2.0f * rmin * tanf(par()->lat_beta);
        double worst = 0.0, worst_t = 0.0;
        for (int k = 0; k < 100; k++) {
            const float sc = 2.5f + 0.0043f * (float)k * 0.1f;
            rig_init(&r, &p, 1U);
            run_post(&r, bg, bg - rmin, w, sc, 0.005f, 0.002f, &rng);
            CHECK(rig_drain(&r, LAT_POINT, &po) == 1);
            worst = fmax(worst, fabs((double)po.s_m - (double)sc));
            worst_t = fmax(worst_t, fabs((double)po.t_us * 1.0e-6 * 0.3 - (double)sc));
            CHECK_NEAR(po.v[0], par()->lm_x, 1.0e-6);
            CHECK_NEAR(po.v[1], par()->lm_y - (rmin + 0.03f), 0.01);   /* r_min is the noisy minimum */
            CHECK_NEAR(po.var, 0.005 * 0.005, 1.0e-9);
        }
        CHECK(worst < 0.01);
        CHECK(worst_t < 0.01);
    }

    REQ("REQ-LAT-02: notch width outside [0.5, 2.0] x (diameter + spot width) is not a post (wall, spike)");
    {
        lm_t p = post_lm(1.0f, 4.0f);
        const float bg = 0.26f;
        rig_init(&r, &p, 1U);
        run_post(&r, bg, 0.14f, 0.50f, 2.5f, 0.005f, 0.0f, &rng);
        CHECK(rig_drain(&r, LAT_POINT, &po) == 0);
        rig_init(&r, &p, 1U);
        run_post(&r, bg, 0.14f, 0.012f, 2.5f, 0.005f, 0.0f, &rng);
        CHECK(rig_drain(&r, LAT_POINT, &po) == 0);
        rig_init(&r, &p, 1U);
        run_post(&r, bg, 0.14f, 0.0917f, 2.5f, 0.005f, 0.0f, &rng);
        CHECK(rig_drain(&r, LAT_POINT, &po) == 1);
    }

    REQ("REQ-LAT-06: far background: the notch threshold is lat_notch_depth (0.15 m), not half the background");
        {
        lm_t p = post_lm(1.0f, 4.0f);
        rig_init(&r, &p, 1U);
        run_post(&r, 0.8f, 0.14f, 0.23f, 2.5f, 0.005f, 0.0f, &rng);
        CHECK(rig_drain(&r, LAT_POINT, &po) == 0);                    /* 0.14 < 0.15 */
        rig_init(&r, &p, 1U);
        run_post(&r, 0.8f, 0.16f, 0.23f, 2.5f, 0.005f, 0.0f, &rng);
        CHECK(rig_drain(&r, LAT_POINT, &po) == 1);
    }
    
    REQ("REQ-LAT-07: lat_ground_class delegates to the bound gnd; UNKNOWN without one");
    {
        gnd_t g;
        gnd_init(&g);
        lat_init(&r.l);
        CHECK(lat_ground_class(&r.l, VL_S2) == (uint8_t)GND_CL_UNKNOWN);
        lat_bind_gnd(&r.l, &g);
        for (uint32_t k = 0U; k < 6U; k++) {
            const vl_meas_t m = { .range_m = par()->lat_h / sinf(par()->lat_tilt), .status = VL_ST_VALID,
                                  .signal_kcps = 10.0f, .t_us = k * 20000U };
            gnd_on_meas(&g, VL_S2, &m, 0.0f, 0.0f);
        }
        CHECK(lat_ground_class(&r.l, VL_S2) == (uint8_t)GND_CL_PATH);
    }
}
