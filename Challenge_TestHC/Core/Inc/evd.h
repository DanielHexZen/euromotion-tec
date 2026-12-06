/* evd.h — 1-D evasion along the path (spec §7.20, REQ-EVD-01..04). Pure. */
#ifndef EVD_H
#define EVD_H

#include "ekf.h"
#include "fwd.h"
#include "gnd.h"
#include "map.h"

/* evd_plan result. NONE: no obstacle point (nothing planned). GUARD: evasion not allowed here (REQ-EVD-03,
 * or it could not end on this segment). BLOCKED: no free lateral value, or the edge froze y_off inside the band. */
typedef enum { EVD_NONE, EVD_PLANNED, EVD_BLOCKED, EVD_GUARD } evd_state_t;

typedef struct {
    float y_cmd, y_off, vy;       /* commanded and actual path offset (m, left +), lateral speed (m/s) */
    float s_clear, s;             /* along the segment (m): end of the evasion, last known position     */
    float b_lo, b_hi;             /* planned obstacle band in the path frame (m)                        */
    bool  frozen;                 /* edge reached: y_off held (REQ-EVD-02)                               */
    bool  allow_l, allow_r;       /* evasion towards that side allowed (ground state FAR), evd_set_ground */
    bool  wp_before;              /* the current segment starts at a waypoint/turn/pause (set by msn)    */
    evd_state_t st;
} evd_t;

void evd_init(evd_t *v);
/* Ground states of the sides before evd_plan: a side is used only while it is GND_FAR. Left is always
 * GND_UNKNOWN under D-70, so evasion goes right only (open decision, PHASE6_OBSTACLES.md section 3). */
void evd_set_ground(evd_t *v, gnd_side_t left, gnd_side_t right);
/* pts: fwd_obstacles() (body frame). est: pose. sg: the current segment (LINE/ARC); fr: map_seg_frame of est. */
evd_state_t evd_plan(evd_t *v, const fwd_pt_t *pts, uint8_t n, const ekf_out_t *est,
                     const seg_t *sg, const map_frame_t *fr);
/* Every S_CTRL tick while driving. Returns y_off (m). */
float evd_step(evd_t *v, const map_frame_t *fr, gnd_side_t left, gnd_side_t right, float dt);
bool  evd_active(const evd_t *v);      /* |y_off| > 0.01 m or s < s_clear (REQ-EVD-04) */
evd_state_t evd_state(const evd_t *v);

#endif
