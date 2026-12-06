/* t_enc_est — the two wheel speed estimators of spec 7.6.4 on the same synthetic edge trains (REQ-ENC-05).
 * Edge train: count(t) = floor(v t / m + phase) sampled by 1 kHz snapshots (1 ms time quantisation, as the
 * TIM6 snapshot ISR). EST_DIFF: count difference over each 20 ms control period, alpha 0.5. EST_MT: whl_mt_*. */
#include <math.h>

#include "par.h"
#include "test.h"
#include "whl.h"

#define M_CNT 6.3638e-5f          /* odo_m_per_cnt of the spec, m */
#define PERIOD 20                 /* snapshots per control period */

typedef struct { double diff_max, mt_max; } err_t;

/* Run n_ms snapshots at speed v_mps (sign = direction) with a start phase; both estimators evaluated every
 * control period from t_from_ms on. Returns the worst relative error of each (|v_hat - v| / |v|) and the
 * worst absolute error of DIFF in m/s. */
static err_t run(double v_mps, double phase, int n_ms, int t_from_ms, double *diff_abs)
{
    whl_mt_t h;
    whl_mt_init(&h);
    float v_diff = 0.0f;
    int32_t c_prev = 0;
    err_t e = { 0.0, 0.0 };
    *diff_abs = 0.0;
    for (int i = 0; i <= n_ms; i++) {
        const int32_t c = (int32_t)floor(v_mps * (double)i * 1.0e-3 / (double)M_CNT + phase);
        whl_mt_push(&h, c, (uint32_t)i * 1000U);
        if (i == 0 || i % PERIOD != 0) { continue; }
        v_diff = whl_speed_diff(v_diff, M_CNT * (float)(c - c_prev), 0.02f, par()->whl_speed_alpha);
        c_prev = c;
        if (i < t_from_ms) { continue; }
        const double ed = fabs((double)v_diff - v_mps), em = fabs((double)whl_mt_speed(&h, M_CNT, 0.02f) - v_mps);
        e.diff_max = fmax(e.diff_max, ed / fabs(v_mps));
        e.mt_max = fmax(e.mt_max, em / fabs(v_mps));
        *diff_abs = fmax(*diff_abs, ed);
    }
    return e;
}

void t_enc_est(void)
{
    (void)par_init();
    par_set_stationary(true);
    static const double V_MM[] = { 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0 };
    const double one_cnt = (double)M_CNT / 0.02;                              /* 3.18 mm/s per count at 50 Hz */

    REQ("REQ-ENC-05: EST_DIFF error <= one count per period (3.18 mm/s) at 5..500 mm/s, 20 phases each");
    for (unsigned a = 0U; a < sizeof V_MM / sizeof V_MM[0]; a++) {
        double worst = 0.0;
        for (int k = 0; k < 20; k++) {
            double da;
            (void)run(V_MM[a] * 1.0e-3, (double)k / 20.0, 3000, 1000, &da);
            worst = fmax(worst, da);
        }
        CHECK(worst <= one_cnt * 1.001);
    }

    REQ("REQ-ENC-05: EST_MT error <= 10 % at >= 10 mm/s (spec: about 8 % at 10 mm/s), both directions");
    for (unsigned a = 1U; a < sizeof V_MM / sizeof V_MM[0]; a++) {
        double worst = 0.0;
        for (int k = 0; k < 20; k++) {
            const double ph = (double)k / 20.0;
            double da;
            const err_t f = run(V_MM[a] * 1.0e-3, ph, 3000, 1000, &da);
            const err_t r = run(-V_MM[a] * 1.0e-3, ph, 3000, 1000, &da);
            worst = fmax(worst, fmax(f.mt_max, r.mt_max));
        }
        CHECK(worst <= 0.10);
    }

    REQ("REQ-ENC-05: at 10 mm/s the M/T estimate is better than the count difference, worst case over 20 phases");
    {
        double mt = 0.0, df = 0.0;
        for (int k = 0; k < 20; k++) {
            double da;
            const err_t e = run(0.010, (double)k / 20.0, 3000, 1000, &da);
            mt = fmax(mt, e.mt_max);
            df = fmax(df, e.diff_max);
        }
        CHECK(mt < df);
        printf("    10 mm/s worst error: M/T %.1f %%, DIFF %.1f %%\n", mt * 100.0, df * 100.0);
    }

    REQ("REQ-ENC-05: M/T after a stop: upper bound that decays, exactly zero after enc_mt_zero_s");
    {
        whl_mt_t h;
        whl_mt_init(&h);
        CHECK(whl_mt_speed(&h, M_CNT, 0.02f) == 0.0f);                          /* no history */
        const double v = 0.05;
        int32_t c = 0;
        for (int i = 0; i <= 2000; i++) {
            c = (int32_t)floor(v * (double)(i < 1000 ? i : 1000) * 1.0e-3 / (double)M_CNT);   /* stops at 1 s */
            whl_mt_push(&h, c, (uint32_t)i * 1000U);
            if (i == 1020) { CHECK(whl_mt_speed(&h, M_CNT, 0.02f) > 0.0f); }  /* a change may still be 20 ms old */
            if (i == 1050) { CHECK(whl_mt_speed(&h, M_CNT, 0.02f) <= (float)(M_CNT / 0.040f)); }   /* >= 40 ms since the last change */
            if (i == 1100 + 1) { CHECK(whl_mt_speed(&h, M_CNT, 0.02f) == 0.0f); }
        }
        CHECK(whl_mt_speed(&h, M_CNT, 0.02f) == 0.0f);
        CHECK(par_set(206U, 0.5f) == ST_OK);                                    /* the timeout is a parameter */
        whl_mt_init(&h);
        for (int i = 0; i <= 600; i++) { whl_mt_push(&h, i < 100 ? i / 10 : 10, (uint32_t)i * 1000U); }
        CHECK(whl_mt_speed(&h, M_CNT, 0.02f) > 0.0f);                           /* 0.5 s since the change: still within */
        CHECK(par_set(206U, 0.1f) == ST_OK);
        CHECK(whl_mt_speed(&h, M_CNT, 0.02f) == 0.0f);
    }

    REQ("REQ-ENC-05: whl_speed_diff is the filter of drv: v + alpha (dx/dt - v)");
    CHECK_NEAR(whl_speed_diff(0.1f, 0.01f, 0.02f, 0.5f), 0.1 + 0.5 * (0.5 - 0.1), 1e-6);
}
