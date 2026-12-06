/* t_backlash — backlash dead band of the EKF odometry (spec 7.6.3, REQ-ENC-04). */
#include "ekf.h"
#include "t_ekf.h"

/* feed unit steps: n_fwd counts forward, then n_back backward; returns the converted counts of the whole run */
static int32_t run_steps(ekf_bl_t *b, uint32_t n_dead, int n_fwd, int n_back)
{
    int32_t out = 0;
    for (int i = 0; i < n_fwd; i++) { out += ekf_backlash(b, 1, n_dead); }
    for (int i = 0; i < n_back; i++) { out += ekf_backlash(b, -1, n_dead); }
    return out;
}

void t_backlash(void)
{
    REQ("REQ-ENC-04: n_dead 0 returns every increment unchanged, in any direction and size");
    ekf_bl_t b = { 0 };
    for (int32_t d = -9; d <= 9; d++) { CHECK(ekf_backlash(&b, d, 0U) == d); }

    REQ("REQ-ENC-04: a reversal swallows exactly N counts; the first motion and a same-direction run swallow none");
    for (uint32_t n = 1U; n <= 7U; n += 3U) {
        b = (ekf_bl_t){ 0 };
        CHECK(run_steps(&b, n, 20, 0) == 20);                                   /* no history, no reversal */
        CHECK(run_steps(&b, n, 0, 30) == -(30 - (int32_t)n));
        CHECK(run_steps(&b, n, 30, 0) == 30 - (int32_t)n);                       /* and again forward */
    }
    b = (ekf_bl_t){ 0 };
    CHECK(run_steps(&b, 5U, 20, 30) == 20 - (30 - 5));                          /* 20 forward, 25 of 30 backward counted */

    REQ("REQ-ENC-04: batches (several counts in one tick) are split at the dead band, sign kept");
    b = (ekf_bl_t){ 0 };
    CHECK(ekf_backlash(&b, 8, 3U) == 8);
    CHECK(ekf_backlash(&b, -2, 3U) == 0);                                       /* 3 left -> 1 left */
    CHECK(ekf_backlash(&b, -4, 3U) == -3);                                      /* 1 swallowed, 3 pass */
    CHECK(ekf_backlash(&b, -4, 3U) == -4);
    CHECK(ekf_backlash(&b, 0, 3U) == 0);                                        /* standing still keeps the direction */
    CHECK(ekf_backlash(&b, -2, 3U) == -2);
    CHECK(ekf_backlash(&b, 5, 3U) == 2);                                        /* reversal again */

    REQ("REQ-ENC-04: each wheel has its own state");
    ekf_bl_t l = { 0 }, r = { 0 };
    (void)ekf_backlash(&l, 5, 4U); (void)ekf_backlash(&r, -5, 4U);
    CHECK(ekf_backlash(&l, -3, 4U) == 0 && ekf_backlash(&r, 3, 4U) == 0);
    CHECK(ekf_backlash(&l, -3, 4U) == -2 && ekf_backlash(&r, 3, 4U) == 2);
}
