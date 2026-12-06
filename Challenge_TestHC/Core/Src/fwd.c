/* fwd.c — spec §7.16 REQ-FWD-01: median of 3, plausibility gate, stopping distance, reflex with
 * hysteresis, speed governor, staleness. REQ-FWD-02: per-zone newest range, obstacle points. */
#include "fwd.h"

#include <string.h>

#include "par.h"

#define JUMP_M      0.3f      /* plausibility margin over |v|·Δt (crosstalk) */
#define CLEAR_M     0.1f      /* reflex clears above d_stop + 0.1 m ...       */
#define CLEAR_US    500000U   /* ... for 0.5 s                                */

void fwd_init(fwd_t *f)
{
    memset(f, 0, sizeof *f);
    f->v_limit = INFINITY;
}

void fwd_on_meas(fwd_t *f, uint8_t id, const vl_meas_t *m, uint8_t zone)
{
    if (id != VL_F1 && id != VL_F2) { return; }
    fwd_sensor_t *s = &f->s[id - VL_F1];
    float r;
    const par_t *q = par();
    if (m->status == VL_ST_VALID && m->range_m < q->fwd_alias_r && m->signal_kcps < q->fwd_alias_sig) {
        r = INFINITY;                                                /* near, but the signal of a far target: unflagged wrap (D-105) */
    }
    else if (m->status == VL_ST_VALID)       { r = m->range_m; }
    else if (m->status == VL_ST_SIGNAL_FAIL || m->status == VL_ST_OUT_OF_BOUNDS || m->status == VL_ST_WRAP) {
        r = INFINITY;                                                /* nothing within the short-mode range: free (D-102) */
    }
    else                                     { return; }             /* unknown */
    if (zone >= FWD_Z_L && zone <= FWD_Z_R) {                        /* REQ-FWD-02: newest range per zone */
        fwd_zone_t *z = &s->z[zone - FWD_Z_L];
        const bool zjump = z->seen && isfinite(r) && isfinite(z->last) &&
            fabsf(r - z->last) > fabsf(f->v_mps) * (float)(uint32_t)(m->t_us - z->t_last_us) * 1.0e-6f + JUMP_M;
        z->last = r;
        z->t_last_us = m->t_us;
        z->seen = true;
        if (!zjump) { z->r = r; z->t_acc_us = m->t_us; z->have = true; }
        return;
    }
    /* Compared with the previous raw sample, not the last accepted one: a real obstacle that
     * appears suddenly is accepted from its second sample on. */
    const bool jump = s->seen && isfinite(r) && isfinite(s->last) &&
        fabsf(r - s->last) > fabsf(f->v_mps) * (float)(uint32_t)(m->t_us - s->t_last_us) * 1.0e-6f + JUMP_M;
    s->last = r;
    s->t_last_us = m->t_us;
    s->seen = true;
    if (jump) { return; }                                            /* implausible (crosstalk) */
    s->r[s->i] = r;
    s->i = (uint8_t)((s->i + 1U) % 3U);
    if (s->n < 3U) { s->n++; }
    s->t_acc_us = m->t_us;
}

static float med(const fwd_sensor_t *s)
{
    if (s->n == 0U) { return NAN; }
    if (s->n == 1U) { return s->r[0]; }
    if (s->n == 2U) { return fminf(s->r[0], s->r[1]); }       /* the nearer one: safe side */
    const float a = s->r[0], b = s->r[1], c = s->r[2];
    return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}

static bool zoned(const fwd_sensor_t *s) { return s->z[0].have || s->z[1].have || s->z[2].have; }

/* Range of a sensor for the reflex: the median of 3 (single ROI), or the minimum over its zones that were
 * updated within to_us (REQ-FWD-02). *bad: nothing usable. A zone older than 70 ms still counts here (a
 * slow cycle must not hide an obstacle); fwd_obstacles is the strict one. */
static float sens_range(const fwd_sensor_t *s, uint32_t now_us, uint32_t to_us, bool *bad)
{
    if (!zoned(s)) {
        *bad = s->n == 0U || (uint32_t)(now_us - s->t_acc_us) > to_us;
        return med(s);
    }
    float r = INFINITY;
    *bad = true;
    for (uint8_t i = 0U; i < 3U; i++) {
        if (s->z[i].have && (uint32_t)(now_us - s->z[i].t_acc_us) <= to_us) { *bad = false; r = fminf(r, s->z[i].r); }
    }
    return r;
}

float fwd_range(const fwd_t *f, uint8_t k)
{
    const fwd_sensor_t *s = &f->s[k];
    if (!zoned(s)) { return med(s); }
    float r = INFINITY;
    for (uint8_t i = 0U; i < 3U; i++) { if (s->z[i].have) { r = fminf(r, s->z[i].r); } }
    return r;
}

void fwd_step(fwd_t *f, float v_mps, uint32_t now_us)
{
    const par_t *q = par();
    f->v_mps = v_mps;
    f->now_us = now_us;
    const float v = fabsf(v_mps);
    f->d_stop = v * q->fwd_t_lat + v * v / (2.0f * q->fwd_a_brake) + q->fwd_margin;

    const uint32_t to_us = (uint32_t)(q->vl_timeout * 1.0e6f);
    float rmin = INFINITY;
    bool all_clear = true;
    uint8_t n_bad = 0U;
    for (uint8_t k = 0U; k < 2U; k++) {
        const fwd_sensor_t *s = &f->s[k];
        bool bad;
        const float r = sens_range(s, now_us, to_us, &bad);
        if (bad) { n_bad++; all_clear = false; continue; }
        rmin = fminf(rmin, r);
        if (!(r > f->d_stop + CLEAR_M)) { all_clear = false; }
    }
    f->stale = (n_bad == 2U);

    if (v_mps > 0.0f && rmin < f->d_stop) { f->reflex = true; f->clearing = false; }
    if (f->reflex) {
        if (!all_clear) { f->clearing = false; }
        else if (!f->clearing) { f->clearing = true; f->clear_since_us = now_us; }
        else if ((uint32_t)(now_us - f->clear_since_us) >= CLEAR_US) { f->reflex = false; f->clearing = false; }
    }
    f->v_limit = (rmin < q->fwd_slow_range) ? q->fwd_v_slow : INFINITY;
}

bool  fwd_reflex(const fwd_t *f)  { return f->reflex; }
float fwd_v_limit(const fwd_t *f) { return f->v_limit; }
bool  fwd_stale(const fwd_t *f)   { return f->stale; }

static uint8_t add_pt(fwd_pt_t *pts, uint8_t n, float side, float zb, float r)
{
    const par_t *q = par();
    const float px = q->fwd_x + r * cosf(zb), py = side * q->fwd_y + r * sinf(zb);
    pts[n] = (fwd_pt_t){ atan2f(py, px), hypotf(px, py) };
    return (uint8_t)(n + 1U);
}

uint8_t fwd_obstacles(const fwd_t *f, fwd_pt_t *pts, uint8_t max)
{
    const float ang = par()->fwd_zone_ang;
    uint8_t n = 0U;
    for (uint8_t k = 0U; k < 2U; k++) {
        const fwd_sensor_t *s = &f->s[k];
        const float side = (k == 0U) ? 1.0f : -1.0f;           /* F1 left (+y), F2 right */
        if (!zoned(s)) {
            const float r = med(s);
            if (s->n > 0U && (uint32_t)(f->now_us - s->t_acc_us) <= FWD_ZONE_AGE_US && isfinite(r) && n < max) {
                n = add_pt(pts, n, side, 0.0f, r);
            }
            continue;
        }
        for (uint8_t i = 0U; i < 3U; i++) {
            const fwd_zone_t *z = &s->z[i];
            if (z->have && (uint32_t)(f->now_us - z->t_acc_us) <= FWD_ZONE_AGE_US && isfinite(z->r) && n < max) {
                n = add_pt(pts, n, side, (i == 0U) ? ang : ((i == 1U) ? 0.0f : -ang), z->r);
            }
        }
    }
    return n;
}
