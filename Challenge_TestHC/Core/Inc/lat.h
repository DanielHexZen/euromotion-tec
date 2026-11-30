/* lat.h — lateral landmarks: face fit and post notch of L1 (spec §7.15, REQ-LAT-01..06, D-90).
 * Pure. L1 is horizontal and looks perpendicular to the right: u_s = (0, -1) from (lm_x, lm_y), only landmarks
 * with side -1. The course has waste-bin faces only; the post code stays (REQ-LAT-02). L1 mode and ROI are
 * still OQ-12 (4). REQ-LAT-07 stays in gnd (S2; lat_ground_class delegates).
 *
 * Call order per S_CTRL tick: lat_set_ctx() (pose, segment position, mission state) -> lat_on_meas() for the
 * samples of this tick -> lat_pop() until empty (msn_aid_landmarks does the last step into the EKF). */
#ifndef LAT_H
#define LAT_H

#include "gnd.h"
#include "map.h"
#include "vl.h"

#define LAT_LM_MAX 8U     /* landmarks per segment */
#define LAT_OUT_N  4U
#define LAT_BG_N   10U    /* post background: median of the last 10 samples outside a notch */

typedef enum { LAT_HEADING, LAT_FACE_RANGE, LAT_POINT } lat_kind_t;

/* HEADING:    v[0] = measured vehicle heading theta_m (rad), var rad^2.
 * FACE_RANGE: v[0] = horizontal range r_end at the last sample (m), var m^2; t_us = that sample.
 * POINT:      v[0], v[1] = body-frame offset q of the post surface-plus-radius point (m); var m^2 = survey
 *             sigma^2 (ekf_update_point adds ekf_sig_post^2); t_us = time of the notch centre.
 * lm is the index in the course landmark table; s_m the s_enc of the sample / notch centre. */
typedef struct { lat_kind_t kind; uint16_t lm; uint32_t t_us; float s_m; float v[2]; float var; } lat_out_t;

typedef struct {
    float theta_rad;      /* EKF heading                                              */
    float s_seg_m;        /* EKF along-segment position on the current LINE           */
    float y_off_m;        /* lateral path offset in use (evasion)                     */
    bool  drive;          /* mission in DRIVE or FINAL (APPROACH of REQ-LAT-03)       */
} lat_ctx_t;

typedef struct {
    uint16_t idx;                         /* index in the course landmark table */
    bool     usable;                      /* L1 landmark within reach (REQ-LAT-05) */
    bool     done, in_win, taint;
    float    th0, th_dev;                 /* EKF heading at window start, largest deviation */
    /* face: running sums of (s - s0, r - r0) */
    uint16_t n;
    float    s0, r0, sx, sy, sxx, sxy, syy, s_min, s_max, s_last, r_last;
    uint32_t t_last;
    /* post */
    float    bg[LAT_BG_N];
    uint8_t  bg_n, bg_i, below;
    bool     in_notch, have_prev;
    float    s_prev, s_a, s_in, s_last_in, r_min, bg_ref, thr;
    uint32_t t_prev, t_a, t_in, t_last_in;
} lat_lm_state_t;

typedef struct {
    const lm_t     *lm;                   /* course landmark table */
    const seg_t    *seg;                  /* segment of the list, NULL before the first lat_begin_segment */
    lat_lm_state_t  e[LAT_LM_MAX];
    uint8_t         n;
    lat_ctx_t       ctx;
    bool            suppressed;           /* REQ-LAT-03 */
    lat_out_t       out[LAT_OUT_N];
    uint8_t         head, tail;
    const gnd_t    *gnd;                  /* REQ-LAT-07 class source, may be NULL */
} lat_t;

void lat_init(lat_t *l);
void lat_bind_gnd(lat_t *l, const gnd_t *g);
/* Lists the landmarks of segment sg (windows in along-segment metres) and marks those out of reach or
 * not seen by L1 as unusable (REQ-LAT-05). Only LINE segments carry landmarks. */
void lat_begin_segment(lat_t *l, const seg_t *sg, const lm_t *lm, uint16_t n_lm);
/* Every tick: opens and closes windows, applies REQ-LAT-03. */
void lat_set_ctx(lat_t *l, const lat_ctx_t *c);
void lat_on_meas(lat_t *l, uint8_t id, const vl_meas_t *m, float s_enc_m, float roll_rad);
bool lat_pop(lat_t *l, lat_out_t *out);
uint8_t lat_ground_class(const lat_t *l, uint8_t id);
/* True while the along-segment position is within margin_m of the window of a usable landmark. A bin face
 * near S2 is not ground: the caller passes lat_gnd_mask and does not feed S2 to gnd then, or the face reads
 * EDGE_UP and trips the interlock (D-84, D-90). margin_m covers the position error and the physical extent
 * beyond the window. */
bool lat_near_window(const lat_t *l, float margin_m);   /* false with lat_en 0 (D-93) */
#endif
