/* t_lat.h — synthetic L1 runs (D-90) through lat for t_lat, t_lat_tilt and t_msn_lm. */
#ifndef T_LAT_H
#define T_LAT_H

#include <string.h>

#include "lat.h"
#include "par.h"
#include "t_ekf.h"

enum { RIG_V = 300 };     /* mm/s: t_us = s / 0.3 */

typedef struct { lat_t l; seg_t seg; lm_t lm[2]; } latrig_t;

/* One LINE (0,0)-(30,0) with n landmarks (copied), listed on the segment. */
static inline void rig_init(latrig_t *r, const lm_t *lm, uint16_t n)
{
    memset(r, 0, sizeof *r);
    memcpy(r->lm, lm, n * sizeof *lm);
    r->seg = (seg_t){ .type = SEG_LINE, .g.line = { 0.0f, 0.0f, 30.0f, 0.0f }, .v_max = 0.3f, .w_left = 0.6f,
                      .w_right = 0.6f, .lm_first = 0U, .lm_count = n };
    lat_init(&r->l);
    lat_begin_segment(&r->l, &r->seg, r->lm, n);
}

/* ctx and one L1 sample with the raw range (horizontal beam: r_lat = r cos roll) */
static inline void rig_raw(latrig_t *r, float s, float slant, float roll, float theta, float y_off, bool drive)
{
    const lat_ctx_t c = { .theta_rad = theta, .s_seg_m = s, .y_off_m = y_off, .drive = drive };
    lat_set_ctx(&r->l, &c);
    const vl_meas_t m = { .range_m = slant, .status = VL_ST_VALID, .signal_kcps = 10.0f,
                          .t_us = (uint32_t)(s * (1.0e6f / 0.3f)) };
    lat_on_meas(&r->l, VL_L1, &m, s, roll);
}

/* the same with the range of a horizontal range r_h */
static inline void rig_step2(latrig_t *r, float s, float r_h, float roll, float theta, float y_off, bool drive)
{
    rig_raw(r, s, r_h / cosf(roll), roll, theta, y_off, drive);
}

static inline void rig_step(latrig_t *r, float s, float r_h, float roll)
{
    rig_step2(r, s, r_h, roll, 0.0f, 0.0f, true);
}

/* number of outputs of a kind among the pending ones (consumes the queue); first one copied to *first */
static inline int rig_drain(latrig_t *r, lat_kind_t k, lat_out_t *first)
{
    int n = 0;
    lat_out_t o;
    while (lat_pop(&r->l, &o)) {
        if (o.kind == k) { if (n == 0 && first != NULL) { *first = o; } n++; }
    }
    return n;
}

#endif
