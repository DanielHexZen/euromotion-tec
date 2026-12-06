/* evd.c — spec §7.20 (REQ-EVD-01..04): plan a lateral offset around the obstacle points, execute it with a
 * trapezoidal profile, freeze it at a measured edge. */
#include "evd.h"

#include <string.h>

#include "par.h"

void evd_init(evd_t *v)
{
    memset(v, 0, sizeof *v);
    v->s_clear = -INFINITY;
}

void evd_set_ground(evd_t *v, gnd_side_t left, gnd_side_t right)
{
    v->allow_l = (left == GND_FAR);
    v->allow_r = (right == GND_FAR);
}

evd_state_t evd_plan(evd_t *v, const fwd_pt_t *pts, uint8_t n, const ekf_out_t *est,
                     const seg_t *sg, const map_frame_t *fr)
{
    const par_t *q = par();
    v->s = fr->s;
    if ((sg->type != SEG_LINE && sg->type != SEG_ARC) || (sg->flags & SEG_F_NO_EVADE) != 0U
        || (v->wp_before && fr->s < q->evd_wp_guard)) {                         /* REQ-EVD-03 */
        return v->st = EVD_GUARD;
    }
    /* 1. obstacle points into the path frame */
    const float c = cosf(est->x[2]), sn = sinf(est->x[2]);
    float s_max = -INFINITY, y_min = INFINITY, y_max = -INFINITY;
    uint8_t k = 0U;
    for (uint8_t i = 0U; i < n; i++) {
        const float bx = pts[i].range * cosf(pts[i].bearing), by = pts[i].range * sinf(pts[i].bearing);
        map_frame_t p;
        map_seg_frame(sg, est->x[0] + c * bx - sn * by, est->x[1] + sn * bx + c * by, est->x[2], &p);
        if (!isfinite(p.s + p.e_y)) { continue; }
        s_max = fmaxf(s_max, p.s);
        y_min = fminf(y_min, p.e_y);
        y_max = fmaxf(y_max, p.e_y);
        k++;
    }
    if (k == 0U) { return v->st = EVD_NONE; }
    /* 2. band, 3. corridor */
    const float half = 0.5f * q->veh_w, m = half + q->evd_margin + q->evd_obs_extra;
    const float b_lo = y_min - m, b_hi = y_max + m;
    float c_lo = -sg->w_right + half + q->evd_edge_margin, c_hi = sg->w_left - half - q->evd_edge_margin;
    if (!v->allow_l) { c_hi = fminf(c_hi, 0.0f); }
    if (!v->allow_r) { c_lo = fmaxf(c_lo, 0.0f); }
    /* 4. free set = corridor minus band; the value closest to 0 */
    const float lo[2] = { c_lo, fmaxf(c_lo, b_hi) }, hi[2] = { fminf(c_hi, b_lo), c_hi };
    bool found = false;
    float y = 0.0f;
    for (uint8_t i = 0U; i < 2U; i++) {
        if (!(lo[i] <= hi[i])) { continue; }
        const float yi = clampf(0.0f, lo[i], hi[i]);
        if (!found || fabsf(yi) < fabsf(y)) { y = yi; found = true; }
    }
    if (!found) { return v->st = EVD_BLOCKED; }
    /* 5. end of the evasion; it has to end on this segment, short of a waypoint (REQ-EVD-03) */
    const float s_clear = s_max + q->evd_obs_depth + q->veh_rear + q->evd_margin;
    const float limit = map_seg_len(sg) - (((sg->flags & SEG_F_STOP_AT_END) != 0U) ? q->evd_wp_guard : 0.0f);
    if (s_clear > limit) { return v->st = EVD_GUARD; }
    v->y_cmd = y;
    v->s_clear = s_clear;
    v->b_lo = b_lo;
    v->b_hi = b_hi;
    v->frozen = false;
    return v->st = EVD_PLANNED;
}

float evd_step(evd_t *v, const map_frame_t *fr, gnd_side_t left, gnd_side_t right, float dt)
{
    const par_t *q = par();
    v->s = fr->s;
    const bool done = fr->s > v->s_clear;
    if (done) { v->frozen = false; }
    const float target = done ? 0.0f : (v->frozen ? v->y_off : v->y_cmd);
    const float err = target - v->y_off;
    const float dir = signf(err);
    /* REQ-EVD-02: outward motion stops at the measured edge; a side that is not known to be FAR (left, D-70:
     * always UNKNOWN) is not entered at all. The way back is never held. */
    if (!done && !v->frozen && dir != 0.0f && dir * v->y_off >= 0.0f) {
        if ((dir > 0.0f ? left : right) != GND_FAR) {
            v->frozen = true;
            v->vy = 0.0f;
            if (v->y_off > v->b_lo && v->y_off < v->b_hi) { v->st = EVD_BLOCKED; }
            return v->y_off;
        }
    }
    const float vmax = (fabsf(target) < fabsf(v->y_off)) ? q->evd_vy_back : q->evd_vy_out;
    const float vd = dir * fminf(vmax, sqrtf(2.0f * q->evd_ay * fabsf(err)));
    v->vy += clampf(vd - v->vy, -q->evd_ay * dt, q->evd_ay * dt);
    const float nxt = v->y_off + v->vy * dt;
    if ((target - nxt) * err <= 0.0f) { v->y_off = target; v->vy = 0.0f; } else { v->y_off = nxt; }
    return v->y_off;
}

bool evd_active(const evd_t *v) { return fabsf(v->y_off) > 0.01f || v->s < v->s_clear; }

evd_state_t evd_state(const evd_t *v) { return v->st; }
