/* fwd.h — forward reflex, speed governor and free-space profile (spec §7.16, REQ-FWD-01, REQ-FWD-02). Pure. */
#ifndef FWD_H
#define FWD_H

#include "vl.h"

/* ROI zone of a result (REQ-FWD-02, D-6xx proposal): 0 = the whole 16 x 16 field of view (single ROI, the
 * REQ-FWD-01 path with the median of 3), 1..3 = left, centre, right (ROI 8 x 16, ROI zones cycling). */
enum { FWD_Z_ALL, FWD_Z_L, FWD_Z_C, FWD_Z_R };
#define FWD_PTS_MAX 6U            /* 2 sensors x 3 zones */
#define FWD_ZONE_AGE_US 70000U    /* REQ-FWD-02: newest range of a zone, at most this old, becomes an obstacle point */

typedef struct { float bearing, range; } fwd_pt_t;   /* body frame, from the axle midpoint; bearing CCW from +x (left +) */

typedef struct {
    float    r, last;         /* newest accepted range and previous raw one (plausibility), per zone */
    uint32_t t_acc_us, t_last_us;
    bool     have, seen;
} fwd_zone_t;

typedef struct {
    fwd_zone_t z[3];          /* zones left, centre, right (REQ-FWD-02); unused with a single ROI */
    float    r[3];            /* last accepted ranges (m), INFINITY = free (signal fail) */
    uint8_t  n, i;            /* n: accepted samples held (0..3), never decreases      */
    float    last;            /* previous raw range, for the plausibility check        */
    uint32_t t_last_us;       /* time of the previous raw sample, for the jump dt      */
    uint32_t t_acc_us;        /* time of the last accepted sample (staleness)          */
    bool     seen;
} fwd_sensor_t;

typedef struct {
    fwd_sensor_t s[2];        /* F1, F2 */
    float    v_mps;           /* speed of the last fwd_step, for the plausibility check */
    bool     reflex;
    uint32_t clear_since_us;  /* both ranges above d_stop + 0.1 m since              */
    bool     clearing;
    float    d_stop, v_limit;
    bool     stale;
    uint32_t now_us;          /* time of the last fwd_step, for the age of the zones             */
} fwd_t;

void  fwd_init(fwd_t *f);
void  fwd_on_meas(fwd_t *f, uint8_t id, const vl_meas_t *m, uint8_t zone);   /* zone: FWD_Z_* */
void  fwd_step(fwd_t *f, float v_mps, uint32_t now_us);
bool  fwd_reflex(const fwd_t *f);
float fwd_v_limit(const fwd_t *f);            /* +inf if no limit                          */
float fwd_range(const fwd_t *f, uint8_t k);   /* filtered range of F1 (0) / F2 (1), m; NAN unknown */
/* REQ-FWD-02: obstacle points (finite ranges only) of the zones younger than FWD_ZONE_AGE_US; a sensor that
 * runs a single ROI gives one point at its median range. Returns the number written (<= max). */
uint8_t fwd_obstacles(const fwd_t *f, fwd_pt_t *pts, uint8_t max);
bool  fwd_stale(const fwd_t *f);              /* both sensors unknown or stale -> F_FWD_STALE in AUTO */

#endif
