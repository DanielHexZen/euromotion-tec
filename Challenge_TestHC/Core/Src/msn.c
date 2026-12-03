/* msn.c — spec §7.21 (REQ-MSN-01..06, REQ-GND-02/04 reactions, REQ-FWD-01 staleness, AUTO_EVADE with REQ-EVD-01..04). */
#include "msn.h"

#include <string.h>

#include "par.h"

/* Literals of the spec that have no parameter ID. */
#define MSN_BIAS_LEN_M     2.0f    /* §7.21.3 RECOVER: bias holds for the next 2 m, then fades over 2 m (D-101) */
#define MSN_FINISH_S       2.0f    /* AUTO_FINISHED -> IDLE */
#define MSN_OBST_EV_S      10.0f   /* AUTO_OBST_WAIT: event period */
#define MSN_FWD_STALE_V    0.15f   /* §11 F_FWD_STALE in MANUAL: forward limit, m/s */
#define MSN_RECOVER_MAX    3U      /* recoveries per segment */
#define MSN_REST_V         0.010f  /* m/s: below this a wheel is at rest (REFLEX STOP report, D-83) */

typedef struct {
    void        (*entry)(msn_t *, const msn_in_t *, msn_out_t *);
    msn_state_t (*cycle)(msn_t *, const msn_in_t *, msn_out_t *);
} state_ops_t;

/* ---- helpers --------------------------------------------------------------------------- */
static void emit(msn_out_t *o, msn_ev_t code, int32_t a, int32_t b, float x, float y, float z)
{
    if (o->n_ev < MSN_EV_N) { o->ev[o->n_ev++] = (msn_event_t){ code, a, b, x, y, z }; }
}

static float el_s(uint32_t now, uint32_t t0) { return (float)(int32_t)(now - t0) * 1.0e-3f; }

static bool still(const msn_in_t *in) { return (in->est.flags & EKF_STILL) != 0U; }

static bool still_for(const msn_t *m, const msn_in_t *in, float s)
{
    return still(in) && el_s(in->t_ms, m->still_t) >= s;
}

static bool drv_done(const msn_in_t *in) { return in->drv_ev == DRV_EV_DONE || in->drv_ev == DRV_EV_TIMEOUT; }

/* +1: turning left moves away from a tripped right side, -1: the opposite, 0: unknown/both */
static float away_dir(const msn_in_t *in)
{
    const bool l = (in->gnd_l == GND_TOO_CLOSE), r = (in->gnd_r == GND_TOO_CLOSE);
    return (r && !l) ? 1.0f : ((l && !r) ? -1.0f : 0.0f);
}

static void set_mode(msn_t *m, msn_mode_t nm, msn_out_t *o)
{
    emit(o, MSN_EV_MODE, (int32_t)m->mode, (int32_t)nm, 0.0f, 0.0f, 0.0f);
    m->mode = nm;
    m->st = MSN_AUTO_NONE;
    m->rx_on = false;
    if (nm == MSN_MANUAL) { m->man_valid = false; }
}

/* R2: controlled stop, R3/R4: brake; EN goes low once the vehicle stands (§7.21.2) */
static void enter_fault(msn_t *m, reaction_t r, fault_t code, msn_out_t *o)
{
    if (code != F_NONE) { o->fault = code; }
    if (m->st != MSN_AUTO_NONE) { emit(o, MSN_EV_STATE, (int32_t)m->st, (int32_t)MSN_AUTO_NONE, 0.0f, 0.0f, 0.0f); }
    o->cmd = (r >= R3) ? MC_BRAKE : MC_STOP;
    set_mode(m, MSN_FAULT, o);
    m->disable_pending = true;
}

static void next_seg(msn_t *m)
{
    if ((uint16_t)(m->seg + 1U) < m->course->n_seg) { m->seg++; }
    m->rec_cnt = 0U;
    evd_init(&m->evd);                               /* an evasion ends on its segment (evd_plan guard) */
}

static const seg_t *cur(const msn_t *m) { return &m->course->seg[m->seg]; }

static uint32_t acc_sum(const ekf_out_t *e)
{
    return e->n_acc[EKF_U_EDGE] + e->n_acc[EKF_U_FACE] + e->n_acc[EKF_U_HEADING] + e->n_acc[EKF_U_POINT];
}

/* D-84: the left side has no ground sensor, so the EKF cross-track error replaces it (and backs up the
 * right side): |e_y| > gnd_ey_max on the current LINE/ARC while it is being driven. Returns the
 * input as msn sees it; the tripped side is marked TOO_CLOSE so that RECOVER and MANUAL turn away. */
static void with_ey_limit(const msn_t *m, const msn_in_t *raw, msn_in_t *in)
{
    *in = *raw;
    if (m->mode != MSN_AUTO || (m->st != MSN_AUTO_DRIVE && m->st != MSN_AUTO_FINAL && m->st != MSN_AUTO_RECOVER)) { return; }
    const seg_t *sg = cur(m);
    if (sg->type != SEG_LINE && sg->type != SEG_ARC) { return; }
    map_frame_t f;
    map_seg_frame(sg, raw->est.x[0], raw->est.x[1], raw->est.x[2], &f);
    const float ey = f.e_y - m->evd.y_off - m->bias_now; /* against the path as shifted by an evasion or a bias in progress */
    /* D-101: with a surveyed right boundary the right-side bound sits gnd_ey_max beyond it (S2 watches up to it) */
    const float lim_r = (sg->type == SEG_LINE && sg->bnd_right != BND_NONE) ? sg->w_right + par()->gnd_ey_max : par()->gnd_ey_max;
    if (!(ey > par()->gnd_ey_max || -ey > lim_r)) { return; }
    in->interlock = true;
    if (ey > 0.0f) { in->gnd_l = GND_TOO_CLOSE; } else { in->gnd_r = GND_TOO_CLOSE; }
}

/* D-101: on a LINE with a raised or dropping right boundary, S2 reaching it at a glancing angle
 * (e_psi > -msn_edge_psi_max, i.e. not steeply towards it) is the expected edge: msn_aid_edges corrects the EKF and nav steers
 * back. It trips as before when the approach is steep, when it lasts msn_edge_t_max, off such a
 * LINE, or outside DRIVE/FINAL. The angle is the EKF's: a heading error it does not know about is
 * caught by the time limit. A TURN on the spot next to such a LINE does not move sideways, so S2
 * sweeping over that edge there is expected too, without the limits. While S2 touches the edge the
 * path is shifted msn_edge_bias_m to the left (as after RECOVER). */
static bool edge_bnd(const seg_t *sg) { return sg->type == SEG_LINE && (sg->bnd_right == BND_EDGING ||
    sg->bnd_right == BND_KERB_DROP || sg->bnd_right == BND_STEP_DROP || sg->bnd_right == BND_WALL); }

static bool turn_at_edge(const msn_t *m)
{
    const seg_t *c = m->course->seg;
    for (uint16_t k = m->seg; k > 0U && (uint16_t)(m->seg - k) < 3U; k--) {          /* back over WAYPOINT/PAUSE to the LINE */
        if (c[k - 1U].type == SEG_LINE) { if (edge_bnd(&c[k - 1U])) { return true; } break; }
    }
    return (uint16_t)(m->seg + 1U) < m->course->n_seg && edge_bnd(&c[m->seg + 1U]);
}

static void expected_edge(msn_t *m, msn_in_t *in)
{
    if (in->gnd_r != GND_TOO_CLOSE || m->mode != MSN_AUTO) { m->edge_on = false; return; }
    const seg_t *sg = cur(m);
    bool ok = false;
    if ((m->st == MSN_AUTO_DRIVE || m->st == MSN_AUTO_FINAL) && edge_bnd(sg)) {
        if (!m->edge_on) {
            m->edge_on = true;
            m->edge_t = in->t_ms;
            /* steer away until S2 leaves the edge: that crossing is the event the EKF learns from (a contact
             * that began before the LINE gives none). ponytail: one fixed step; ramp it if 0.2 m is not enough */
            if (m->bias == 0.0f) { m->bias = par()->msn_edge_bias_m; m->bias_end = in->s_enc + MSN_BIAS_LEN_M; }
        }
        map_frame_t f;
        map_seg_frame(sg, in->est.x[0], in->est.x[1], in->est.x[2], &f);
        const par_t *p = par();
        ok = f.e_psi > -p->msn_edge_psi_max && el_s(in->t_ms, m->edge_t) < p->msn_edge_t_max;   /* steep only towards the edge */
    } else {
        m->edge_on = false;
        ok = (m->st == MSN_AUTO_TURN) && sg->type == SEG_TURN && turn_at_edge(m);
    }
    if (ok) {
        in->gnd_r = GND_NOMINAL;
        in->interlock = (in->gnd_l == GND_TOO_CLOSE);
    }
}

/* REQ-MSN-05 after the fault reaction: interlock, then reflex. Returns the state to go to, or the
 * current one. Only the moving states call it. */
static msn_state_t safety(const msn_t *m, const msn_in_t *in, bool reflex_applies)
{
    if (in->interlock) { return MSN_AUTO_RECOVER; }
    if (reflex_applies && in->reflex) { return MSN_AUTO_OBST_STOP; }
    return m->st;
}

/* ---- AUTO states ----------------------------------------------------------------------- */
static void en_init(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    o->cmd = MC_HOLD;
    m->t0 = in->t_ms;
    m->acc_prev = acc_sum(&in->est);
    m->d_noref = 0.0f;
    m->s_prev = in->s_enc;
    m->degraded = false;
}

static msn_state_t cy_init(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const par_t *p = par();
    if (still_for(m, in, p->msn_init_min_s) && sqrtf(in->est.P_diag[3]) < p->ekf_bg_conv) {
        m->t_run0 = in->t_ms;
        return MSN_AUTO_SEG;
    }
    if (el_s(in->t_ms, m->t0) > p->msn_init_max_s) { enter_fault(m, R2, F_INIT, o); }
    return m->st;
}

static void en_seg(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)o;
    nav_begin_segment(&m->nav, cur(m), &in->est, in->s_enc);
    if (m->seg > 0U) {                               /* REQ-EVD-03: this segment starts at a waypoint */
        const seg_type_t pt = m->course->seg[m->seg - 1U].type;
        m->evd.wp_before = (pt == SEG_WAYPOINT || pt == SEG_TURN || pt == SEG_PAUSE);
    }
}

static msn_state_t cy_seg(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)in;
    (void)o;
    switch (cur(m)->type) {
    case SEG_LINE:
    case SEG_ARC:      return MSN_AUTO_DRIVE;
    case SEG_TURN:     return MSN_AUTO_PRETURN;
    case SEG_WAYPOINT: return MSN_AUTO_HOLD;
    case SEG_PAUSE:    return MSN_AUTO_PAUSE;
    case SEG_FINISH:
    default:           return MSN_AUTO_FINISHED;
    }
}

/* AUTO_EVADE and the reflex. The spec table exits EVADE on "reflex", but EVADE is entered with the reflex still
 * latched (OBST_WAIT needs it set, fwd clears it only after both sensors are free for 0.5 s) and the latch stays
 * while the box is beside the sensors, so the literal rule ends the evasion in its first tick; and the vehicle
 * stands only ~0.2 m in front of the box, so it cannot move forward before it has turned. Replacement
 * (D-6xx proposal): in EVADE the latched reflex is ignored. While an obstacle point lies inside the swept width
 * (|y| < veh_w/2) closer than the current d_stop, measured from the sensors, forward speed is held at 0 and
 * nav keeps steering (it turns towards the offset path in place); if that has turned the vehicle by more than
 * MSN_EVADE_PSI_MAX without clearing the point, stop (OBST_STOP). [DECIDE] MSN_EVADE_PSI_MAX.
 * D-104: the same stop after evd_blk_s held at v = 0 (a phantom point otherwise holds it there for ever). */
#define MSN_EVADE_PSI_MAX 1.05f     /* rad (60 deg) */

static bool front_blocked(const msn_in_t *in)
{
    const par_t *p = par();
    const float corner = hypotf(p->fwd_x, 0.5f * p->veh_w) - p->fwd_x;     /* a front corner swings this far ahead when turning */
    for (uint8_t i = 0U; i < in->n_obst && i < FWD_PTS_MAX; i++) {
        const float x = in->obst[i].range * cosf(in->obst[i].bearing) - p->fwd_x;
        const float y = in->obst[i].range * sinf(in->obst[i].bearing);
        if (x < in->fwd_d_stop_m + corner && fabsf(y) < 0.5f * p->veh_w + p->evd_margin) { return true; }
    }
    return false;
}

/* AUTO_DRIVE and AUTO_EVADE (§7.21.3): nav_follow with the lateral offset of the recovery bias and of evd.
 * evd_step runs in both, so an evasion that a reflex interrupted still returns to the path in DRIVE. */
static msn_state_t follow(msn_t *m, const msn_in_t *in, msn_out_t *o, bool evading)
{
    const par_t *p = par();
    const msn_state_t sf = !evading ? safety(m, in, true) : (in->interlock ? MSN_AUTO_RECOVER : m->st);
    if (sf != m->st) { return sf; }
    m->bias_now = 0.0f;
    if (m->bias != 0.0f) {                            /* holds to bias_end, then fades over the next MSN_BIAS_LEN_M (D-101) */
        const float k = 1.0f - (in->s_enc - m->bias_end) / MSN_BIAS_LEN_M;
        m->bias_now = m->bias * fminf(1.0f, fmaxf(0.0f, k));
        if (k <= 0.0f) { m->bias = 0.0f; }
    }
    map_frame_t f;
    map_seg_frame(cur(m), in->est.x[0], in->est.x[1], in->est.x[2], &f);
    const float y_ev = evd_step(&m->evd, &f, in->gnd_l, in->gnd_r, m->dt);
    if (evading && evd_state(&m->evd) == EVD_BLOCKED) { return MSN_AUTO_OBST_STOP; }   /* edge froze y_off inside the band */
    float vl = in->v_limit;
    if (m->degraded) { vl = fminf(vl, p->msn_v_degraded); }
    if (evading) {
        vl = fminf(vl, p->fwd_v_slow);
        if (front_blocked(in)) {
            if (!m->blk_on) { m->blk_on = true; m->blk_t = in->t_ms; }
            if (fabsf(f.e_psi) > MSN_EVADE_PSI_MAX || el_s(in->t_ms, m->blk_t) > p->evd_blk_s) { return MSN_AUTO_OBST_STOP; }   /* D-104 */
            vl = 0.0f;
        } else {
            m->blk_on = false;
        }
    }
    const float y = m->bias_now + y_ev;
    const nav_cmd_t c = nav_follow(&m->nav, &in->est, vl, y, m->dt);
    o->y_off = y;
    switch (c.type) {
    case NAV_VEL:
        o->cmd = MC_VEL;
        o->v = c.v;
        o->w = c.w;
        if (c.done) { next_seg(m); return MSN_AUTO_SEG; }
        break;
    case NAV_MOVE_FROM:
        m->fin = c;
        return MSN_AUTO_FINAL;
    case NAV_STOP:                                  /* pose not finite: the EKF raises F_EKF */
        o->cmd = MC_STOP;
        break;
    case NAV_NONE:
    default:
        break;
    }
    /* D-106: hand over to DRIVE (and its cross-track bound) only once the vehicle, not just the offset profile, is back */
    if (evading && !evd_active(&m->evd) && fabsf(f.e_y - m->bias_now) < 0.5f * p->gnd_ey_max) { return MSN_AUTO_DRIVE; }
    return m->st;
}

/* D-103: with evd_fly_range > 0 an obstacle point nearer than that (along the body x axis) is planned around while
 * driving: EVADE starts at speed, without the reflex stop, the OBST_WAIT time and the back-off. The reflex stays the
 * safety net underneath. ponytail: needs F1/F2 to see the obstacle at that range; the ground at ~0.7 m outdoors
 * (D-100) would trigger it, so it is for indoor demos until F1/F2 are tilted up. */
static msn_state_t cy_drive(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const par_t *p = par();
    if (p->evd_en > 0.5f && p->evd_fly_range > 0.0f && in->n_obst > 0U && !evd_active(&m->evd)) {
        float r = INFINITY;
        for (uint8_t i = 0U; i < in->n_obst; i++) { r = fminf(r, in->obst[i].range * cosf(in->obst[i].bearing)); }
        if (r < p->evd_fly_range) {
            map_frame_t f;
            map_seg_frame(cur(m), in->est.x[0], in->est.x[1], in->est.x[2], &f);
            evd_set_ground(&m->evd, in->gnd_l, in->gnd_r);
            if (evd_plan(&m->evd, in->obst, in->n_obst, &in->est, cur(m), &f) == EVD_PLANNED) {
                m->ev_fly = true;
                return MSN_AUTO_EVADE;
            }
        }
    }
    return follow(m, in, o, false);
}

/* Phase 0 (only with evd_back_m > 0, D-6xx proposal): the reflex stops the vehicle ~0.2 m in front of the obstacle,
 * too close for the lateral profile of REQ-EVD-02 (0.15 m/s sideways at 0.25 m/s ahead needs ~0.8 m for 0.5 m), so
 * it backs off first, like RECOVER. Phase 1: wait for the move. Phase 2: the evasion of the spec. */
static void en_evade(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)o;
    m->blk_on = false;
    if (m->ev_fly) {                                             /* D-103: entered at speed, keep the profile */
        m->ev_fly = false;
        m->ev_ph = 2U;
        return;
    }
    nav_begin_segment(&m->nav, cur(m), &in->est, in->s_enc);     /* restart from rest, as DRIVE after a stop */
    m->ev_ph = (par()->evd_back_m > 0.0f) ? 0U : 2U;
}

static msn_state_t cy_evade(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    if (m->ev_ph == 2U) { return follow(m, in, o, true); }
    if (in->interlock) { return MSN_AUTO_RECOVER; }
    const par_t *p = par();
    if (m->ev_ph == 0U && still(in)) {
        o->cmd = MC_MOVE;
        o->D = -p->evd_back_m;
        o->v = p->drv_v_nom;
        o->t_acc = p->drv_t_acc;
        o->t_dec = p->drv_t_dec;
        m->ev_ph = 1U;
    } else if (m->ev_ph == 1U && drv_done(in)) {
        nav_begin_segment(&m->nav, cur(m), &in->est, in->s_enc);
        m->ev_ph = 2U;
    }
    return m->st;
}

static void en_final(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const par_t *p = par();
    o->cmd = MC_MOVE_FROM;
    o->D = m->fin.D;
    o->v0 = m->fin.v0;
    o->v = m->fin.v;
    o->a_acc = p->nav_a_acc;
    o->a_dec = p->nav_a_dec;
    (void)nav_final(&m->nav, &in->est, in->s_enc);   /* latches the encoder start of the final stop */
}

static msn_state_t cy_final(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const msn_state_t sf = safety(m, in, true);
    if (sf != m->st) { return sf; }
    (void)nav_final(&m->nav, &in->est, in->s_enc);
    if (drv_done(in)) {
        emit(o, MSN_EV_FINAL_DONE, (int32_t)in->drv_ev, 0, nav_debug(&m->nav)->miss_m, 0.0f, 0.0f);
        next_seg(m);
        return MSN_AUTO_SEG;
    }
    return m->st;
}

static void en_hold(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)m;
    o->cmd = MC_HOLD;
    (void)in;
}

static msn_state_t cy_preturn(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)o;
    return still_for(m, in, par()->msn_preturn_s) ? MSN_AUTO_TURN : m->st;     /* ZUPT before every turn */
}

static void en_turn(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const par_t *p = par();
    m->turn_enc = !(in->feat_imu && in->imu_alive);
    if (m->turn_enc) {                               /* no gyro heading: encoder turn (§7.19) */
        o->cmd = MC_TURN_ENC;
        o->D = wrap_pi(cur(m)->g.turn.theta - in->est.x[2]);
        o->w = p->nav_turn_w;
        o->t_acc = p->nav_turn_ta;
    }
}

static msn_state_t cy_turn(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    if (in->interlock) { return MSN_AUTO_RECOVER; }
    bool done;
    if (m->turn_enc) {
        done = drv_done(in);
    } else {
        const nav_cmd_t c = nav_turn(&m->nav, &in->est, in->est.w_meas_radps, m->dt);
        o->cmd = MC_VEL;
        o->v = 0.0f;
        o->w = c.w;
        done = c.done;
    }
    if (done) { next_seg(m); return MSN_AUTO_SEG; }
    return m->st;
}

static void en_wp_hold(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    o->cmd = MC_HOLD;
    m->tmr_on = false;
    emit(o, MSN_EV_WP_ARRIVED, (int32_t)cur(m)->g.wp.id, 0, in->est.x[0], in->est.x[1],
         sqrtf(in->est.P_diag[0] + in->est.P_diag[1]));
}

static msn_state_t cy_wp_hold(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    if (!m->tmr_on && still(in)) {                   /* the hold counts from the first still tick */
        m->tmr_on = true;
        m->t_tmr = in->t_ms;
    }
    const float hold = (cur(m)->g.wp.hold_s > 0.0f) ? cur(m)->g.wp.hold_s : par()->msn_wp_hold;
    if (m->tmr_on && el_s(in->t_ms, m->t_tmr) >= hold) {
        emit(o, MSN_EV_WP_DONE, (int32_t)cur(m)->g.wp.id, 0, 0.0f, 0.0f, 0.0f);
        next_seg(m);
        return MSN_AUTO_SEG;
    }
    return m->st;
}

static void en_pause(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    o->cmd = MC_HOLD;
    m->t0 = in->t_ms;
}

static msn_state_t cy_pause(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)o;
    if (el_s(in->t_ms, m->t0) >= cur(m)->g.pause.t_s) { next_seg(m); return MSN_AUTO_SEG; }
    return m->st;
}

static void en_obst_stop(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)m;
    (void)in;
    o->cmd = MC_BRAKE;
    emit(o, MSN_EV_OBSTACLE, 0, 0, 0.0f, 0.0f, 0.0f);
}

static msn_state_t cy_obst_stop(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)o;
    return still(in) ? MSN_AUTO_OBST_WAIT : m->st;
}

static void en_obst_wait(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)o;
    m->t0 = in->t_ms;
    m->last_ev = in->t_ms;
}

/* The 0.5 s clear time of the spec table is the one inside fwd (REQ-FWD-01), not added twice. Each tick the
 * evasion is planned (REQ-EVD-01); after msn_obst_wait_s with a free plan this goes to AUTO_EVADE.
 * OPEN DECISION (PHASE6_OBSTACLES.md section 3, D-70): the left side is always GND_UNKNOWN, so the edge
 * freeze of REQ-EVD-02 cannot work there. Smallest safe behaviour: evd treats a side that is not GND_FAR as
 * "no evasion towards it" (evd_set_ground), which leaves right-only evasion. Not decided silently: a D entry
 * has to choose between this, the EKF bound gnd_ey_max on the left, and a left sensor. */
static msn_state_t cy_obst_wait(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    if (!in->reflex) { return MSN_AUTO_SEG; }        /* re-plan the segment (DRIVE, or FINAL with the new distance) */
    if (par()->evd_en < 0.5f) {                      /* D-93: wait as phase 3; drop a plan left from evd_en 1 */
        if (fabsf(m->evd.y_off) < 0.01f) { evd_init(&m->evd); } else { m->evd.y_cmd = 0.0f; }   /* started: back only */
    } else {
        map_frame_t f;
        map_seg_frame(cur(m), in->est.x[0], in->est.x[1], in->est.x[2], &f);
        evd_set_ground(&m->evd, in->gnd_l, in->gnd_r);
        const evd_state_t pl = evd_plan(&m->evd, in->obst, in->n_obst, &in->est, cur(m), &f);
        if (pl == EVD_PLANNED && el_s(in->t_ms, m->t0) >= par()->msn_obst_wait_s) { return MSN_AUTO_EVADE; }
    }
    if (el_s(in->t_ms, m->last_ev) >= MSN_OBST_EV_S) {
        m->last_ev = in->t_ms;
        emit(o, MSN_EV_OBST_WAIT, (int32_t)el_s(in->t_ms, m->t0), 0, 0.0f, 0.0f, 0.0f);
    }
    return m->st;
}

static void en_recover(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    o->cmd = MC_BRAKE;
    m->rec_cnt++;
    m->rec_ph = 0U;
    m->rec_dir = away_dir(in);
}

static msn_state_t cy_recover(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const par_t *p = par();
    if (m->rec_cnt > MSN_RECOVER_MAX) { enter_fault(m, R3, F_GND_INTERLOCK, o); return m->st; }
    if (m->rec_ph == 0U && still(in)) {
        o->cmd = MC_MOVE;
        o->D = -p->msn_rec_back_m;
        o->v = p->drv_v_nom;
        o->t_acc = p->drv_t_acc;
        o->t_dec = p->drv_t_dec;
        m->rec_ph = 1U;
    } else if (m->rec_ph == 1U && drv_done(in)) {
        if (in->interlock) { enter_fault(m, R3, F_GND_INTERLOCK, o); return m->st; }
        m->bias = m->rec_dir * p->msn_rec_bias_m;
        m->bias_end = in->s_enc + MSN_BIAS_LEN_M;
        return MSN_AUTO_SEG;                         /* back to DRIVE with a fresh nav speed */
    }
    return m->st;
}

static void en_stopped(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)m;
    (void)in;
    o->cmd = MC_STOP;
}

static void en_finished(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    o->cmd = MC_HOLD;
    m->t0 = in->t_ms;
    emit(o, MSN_EV_FINISHED, 0, 0, el_s(in->t_ms, m->t_run0), 0.0f, 0.0f);
}

static msn_state_t cy_finished(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)o;
    return (el_s(in->t_ms, m->t0) >= MSN_FINISH_S) ? MSN_AUTO_NONE : m->st;
}

static msn_state_t cy_stay(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    (void)in;
    (void)o;
    return m->st;
}

static const state_ops_t OPS[MSN_AUTO_N] = {
    [MSN_AUTO_INIT]      = { en_init,      cy_init },
    [MSN_AUTO_SEG]       = { en_seg,       cy_seg },
    [MSN_AUTO_DRIVE]     = { NULL,         cy_drive },
    [MSN_AUTO_FINAL]     = { en_final,     cy_final },
    [MSN_AUTO_PRETURN]   = { en_hold,      cy_preturn },
    [MSN_AUTO_TURN]      = { en_turn,      cy_turn },
    [MSN_AUTO_HOLD]      = { en_wp_hold,   cy_wp_hold },
    [MSN_AUTO_PAUSE]     = { en_pause,     cy_pause },
    [MSN_AUTO_OBST_STOP] = { en_obst_stop, cy_obst_stop },
    [MSN_AUTO_OBST_WAIT] = { en_obst_wait, cy_obst_wait },
    [MSN_AUTO_RECOVER]   = { en_recover,   cy_recover },
    [MSN_AUTO_STOPPED]   = { en_stopped,   cy_stay },
    [MSN_AUTO_FINISHED]  = { en_finished,  cy_finished },
    [MSN_AUTO_EVADE]     = { en_evade,     cy_evade },
};

static void goto_state(msn_t *m, msn_state_t nx, const msn_in_t *in, msn_out_t *o)
{
    emit(o, MSN_EV_STATE, (int32_t)m->st, (int32_t)nx, 0.0f, 0.0f, 0.0f);     /* REQ-MSN-06 */
    if (nx == MSN_AUTO_NONE) {                      /* left AUTO by itself: IDLE, EN low when still */
        set_mode(m, MSN_IDLE, o);
        m->disable_pending = true;
        return;
    }
    m->st = nx;
    if (OPS[nx].entry != NULL) { OPS[nx].entry(m, in, o); }
}

static void auto_step(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const par_t *p = par();
    /* REQ-MSN-04 */
    const uint32_t acc = acc_sum(&in->est);
    if (acc != m->acc_prev) {
        m->acc_prev = acc;
        m->d_noref = 0.0f;
        m->degraded = false;
    }
    m->d_noref += fabsf(in->s_enc - m->s_prev);
    m->s_prev = in->s_enc;
    if (m->d_noref > p->msn_noref_dist && in->sig_perp > p->msn_sig_lat_max) { m->degraded = true; }

    if (in->fwd_stale) { enter_fault(m, R2, F_FWD_STALE, o); return; }
    if (in->feat_imu && !in->imu_alive) { enter_fault(m, R3, F_IMU_TIMEOUT, o); return; }   /* §11: R3 in AUTO */

    for (uint8_t k = 0U; k < 4U; k++) {              /* SEG hands over in the same tick */
        const msn_state_t s = m->st;
        const msn_state_t nx = OPS[s].cycle(m, in, o);
        if (m->mode != MSN_AUTO || nx == s) { return; }
        goto_state(m, nx, in, o);
        if (m->mode != MSN_AUTO) { return; }
    }
}

/* ---- modes ----------------------------------------------------------------------------- */
static msn_refuse_t start_check(const msn_t *m, const msn_in_t *in)
{
    const par_t *p = par();
    if (!m->course_ok) { return MSN_REF_COURSE; }
    if (in->fault_mask != 0U) { return MSN_REF_FAULT; }
    if (!((in->u_bat_v >= BAT_ABSENT_V && in->u_bat_v > p->bat_warn_v) || p->msn_allow_bench_supply > 0.5f)) {
        return MSN_REF_BATTERY;
    }
    if (in->feat_imu && !in->imu_alive) { return MSN_REF_IMU; }
    if (in->feat_vl && !in->sensors_fresh && p->msn_allow_nosensors < 0.5f) { return MSN_REF_SENSORS; }
    if (!still(in)) { return MSN_REF_MOVING; }
    return MSN_START_OK;
}

static void handle_req(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const msn_req_t r = m->req;
    m->req = MSN_REQ_NONE;
    switch (r) {
    case MSN_REQ_STOP:
        if (m->mode == MSN_FAULT || m->mode == MSN_IDLE) { break; }
        o->cmd = MC_STOP;
        m->man_valid = false;
        if (m->mode == MSN_AUTO && m->st != MSN_AUTO_STOPPED && m->st != MSN_AUTO_FINISHED) {
            m->resume = (m->st == MSN_AUTO_INIT || m->st == MSN_AUTO_HOLD || m->st == MSN_AUTO_PAUSE)
                        ? m->st : MSN_AUTO_SEG;
            goto_state(m, MSN_AUTO_STOPPED, in, o);
        }
        break;
    case MSN_REQ_IDLE:
        if (m->mode == MSN_BENCH || m->mode == MSN_MANUAL || m->mode == MSN_AUTO) {
            if (m->mode == MSN_AUTO) { goto_state(m, MSN_AUTO_NONE, in, o); }
            else { set_mode(m, MSN_IDLE, o); m->disable_pending = true; }
            o->cmd = MC_STOP;
        }
        break;
    case MSN_REQ_BENCH:
    case MSN_REQ_MANUAL:
        if (m->mode == MSN_IDLE) {
            o->cmd = MC_HOLD;
            set_mode(m, (r == MSN_REQ_BENCH) ? MSN_BENCH : MSN_MANUAL, o);
            m->disable_pending = false;
        }
        break;
    case MSN_REQ_AUTO:
        if (m->mode == MSN_AUTO && m->st == MSN_AUTO_STOPPED) {
            goto_state(m, m->resume, in, o);
        } else if (m->mode == MSN_IDLE) {
            const msn_refuse_t why = start_check(m, in);
            if (why != MSN_START_OK) {
                o->refused = why;
                emit(o, MSN_EV_START_REFUSED, (int32_t)why, 0, 0.0f, 0.0f, 0.0f);
                break;
            }
            o->reset_pose = true;
            o->pose[0] = m->course->start_x;
            o->pose[1] = m->course->start_y;
            o->pose[2] = m->course->start_theta;
            m->seg = 0U;
            m->rec_cnt = 0U;
            m->bias = m->bias_now = 0.0f;
            evd_init(&m->evd);
            m->disable_pending = false;
            set_mode(m, MSN_AUTO, o);
            goto_state(m, MSN_AUTO_INIT, in, o);
        }
        break;
    case MSN_REQ_CLEAR:
        if (m->mode == MSN_FAULT && in->fault_reaction < R2) {
            set_mode(m, MSN_IDLE, o);
            m->disable_pending = false;
        }
        break;
    case MSN_REQ_NONE:
    default:
        break;
    }
}

/* D-83 (H10): with fwd_reflex_bench a forward BENCH move (D<mm>, open loop; mean speed above rest, turns
 * and reversing do not trip it) is braked when the reflex is set; once at rest in HOLD the stop is reported
 * (range at the brake and at rest, the stopping distance) and BENCH ends. */
static void bench_reflex(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const float v = 0.5f * (in->v_whl[0] + in->v_whl[1]);
    const bool rest = fabsf(in->v_whl[0]) < MSN_REST_V && fabsf(in->v_whl[1]) < MSN_REST_V;
    if (par()->fwd_reflex_bench > 0.5f && in->reflex && in->drv_mode != DRV_HOLD && in->drv_mode != DRV_DISABLED
        && v > MSN_REST_V) {
        o->cmd = MC_BRAKE;
        m->rx_r0 = in->fwd_r_m;
        m->rx_on = true;
        emit(o, MSN_EV_BENCH_REFLEX, 0, 0, v, in->fwd_r_m, in->fwd_d_stop_m);
    } else if (m->rx_on && in->drv_mode == DRV_HOLD && rest) {
        emit(o, MSN_EV_BENCH_REFLEX_STOP, 0, 0, m->rx_r0, in->fwd_r_m, 0.0f);
        set_mode(m, MSN_IDLE, o);                    /* BENCH ends; EN low once the EKF reports standstill */
        m->disable_pending = true;
    }
}

/* REQ-MSN-03 */
static void manual_step(msn_t *m, const msn_in_t *in, msn_out_t *o)
{
    const par_t *p = par();
    if (!m->man_valid || m->man_to) { return; }
    const int32_t age_ms = (int32_t)(in->t_ms - m->man_t);
    if ((float)age_ms * 1.0e-3f > p->msn_man_timeout) {
        m->man_to = true;
        o->cmd = MC_STOP;
        emit(o, MSN_EV_MAN_TIMEOUT, 0, 0, 0.0f, 0.0f, 0.0f);
        return;
    }
    if (in->interlock && !m->il_prev) { o->cmd = MC_BRAKE; return; }
    float v = clampf(m->man_v, -p->msn_man_v_max, p->msn_man_v_max);
    float w = clampf(m->man_w, -p->msn_man_w_max, p->msn_man_w_max);
    if (in->reflex && v > 0.0f) { v = 0.0f; }        /* forward only; turning and reversing stay possible */
    if (in->fwd_stale) { v = fminf(v, MSN_FWD_STALE_V); }
    if (in->interlock) {                             /* only motion away from the tripped side */
        const float a = away_dir(in);
        v = fminf(v, 0.0f);
        w = (a > 0.0f) ? fmaxf(w, 0.0f) : ((a < 0.0f) ? fminf(w, 0.0f) : 0.0f);
    }
    o->cmd = MC_VEL;
    o->v = v;
    o->w = w;
}

void msn_init(msn_t *m)
{
    memset(m, 0, sizeof *m);
    nav_init(&m->nav);
    m->course = map_course();
    m->course_ok = (map_validate(m->course) == ST_OK);
}

void msn_request(msn_t *m, msn_req_t req) { m->req = req; }

void msn_manual(msn_t *m, float v, float w, uint32_t t_rx_ms)
{
    m->man_v = isfinite(v) ? v : 0.0f;
    m->man_w = isfinite(w) ? w : 0.0f;
    m->man_t = t_rx_ms;
    m->man_valid = true;
    m->man_to = false;
}

msn_mode_t msn_mode(const msn_t *m) { return m->mode; }
msn_state_t msn_state(const msn_t *m) { return m->st; }

void msn_step(msn_t *m, const msn_in_t *in_raw, msn_out_t *o)
{
    msn_in_t ein;
    const msn_in_t *in = &ein;
    with_ey_limit(m, in_raw, &ein);
    expected_edge(m, &ein);
    memset(o, 0, sizeof *o);
    const float dt_raw = m->have_t ? (float)(uint32_t)(in->t_ms - m->t_prev_ms) * 1.0e-3f : CTRL_DT_S;
    m->dt = whl_dt_guard(dt_raw, NULL);
    m->have_t = true;
    m->t_prev_ms = in->t_ms;
    if (still(in)) {
        if (!m->still_on) { m->still_on = true; m->still_t = in->t_ms; }
    } else {
        m->still_on = false;
    }

    if (m->mode != MSN_FAULT && in->fault_reaction >= R2) {            /* REQ-MSN-05: faults first */
        m->req = MSN_REQ_NONE;
        enter_fault(m, in->fault_reaction, F_NONE, o);
    } else {
        handle_req(m, in, o);
    }

    switch (m->mode) {
    case MSN_BENCH:
        if (in->interlock && !m->il_prev && par()->gnd_interlock_bench > 0.5f) { o->cmd = MC_BRAKE; }
        bench_reflex(m, in, o);
        break;
    case MSN_MANUAL:
        manual_step(m, in, o);
        break;
    case MSN_AUTO:
        auto_step(m, in, o);
        break;
    case MSN_IDLE:
    case MSN_FAULT:
    default:
        if (m->disable_pending && still(in) && o->cmd == MC_NONE) {
            o->cmd = MC_DISABLE;
            m->disable_pending = false;
        }
        break;
    }
    m->il_prev = in->interlock;
    o->seg = m->seg;
}

uint8_t msn_aid_edges(const msn_t *m, gnd_t *g, ekf_t *e)
{
    uint8_t n = 0U;
    float sx = 0.0f, sy = 0.0f;
    const seg_t *sg = &m->course->seg[m->seg];
    ekf_line_t ln = { 0 };
    const bool use = (m->mode == MSN_AUTO) && gnd_edge_obs(&sx, &sy) && map_boundary(sg, -1, &ln) == ST_OK;
    const float skip = par()->ekf_edge_skip;
    gnd_edge_ev_t ev;
    while (gnd_pop_edge_event(g, &ev)) {
        ekf_back_t bk;
        if (!use || ekf_back_at(e, ev.t_us, &bk) != ST_OK) { continue; }
        map_frame_t f;
        map_seg_frame(sg, e->x[0] - bk.dx, e->x[1] - bk.dy, wrap_pi(e->x[2] - bk.dth), &f);
        if (f.s < skip || f.s > f.L - skip) { continue; }
        const float gate = edge_bnd(sg) ? par()->ekf_gate_edge : par()->ekf_gate1;   /* D-101: the first contact may be far off */
        if (ekf_update_edge_gate(e, &ln, sx, sy, &bk, gate) == ST_OK) { n++; }
    }
    return n;
}

uint8_t msn_aid_landmarks(const msn_t *m, lat_t *l, ekf_t *e)
{
    if (par()->lat_en < 0.5f) { return 0U; }         /* D-93: no landmark updates; lat gets no segment, so no S2 mask */
    const course_t *c = m->course;
    const seg_t *sg = &c->seg[m->seg];
    if (l->seg != sg) { lat_begin_segment(l, sg, c->lm, c->n_lm); }
    lat_ctx_t cx = { .theta_rad = e->x[2], .y_off_m = m->bias_now,
                     .drive = (m->mode == MSN_AUTO) && (m->st == MSN_AUTO_DRIVE || m->st == MSN_AUTO_FINAL) };
    if (sg->type == SEG_LINE) {
        map_frame_t f;
        map_seg_frame(sg, e->x[0], e->x[1], e->x[2], &f);
        cx.s_seg_m = f.s;
    }
    lat_set_ctx(l, &cx);
    const par_t *q = par();
    uint8_t n = 0U;
    lat_out_t o;
    while (lat_pop(l, &o)) {
        const lm_t *lm = &c->lm[o.lm];
        const float side = (float)lm->side;
        ekf_back_t bk;
        st_t st;
        if (o.kind == LAT_HEADING) {
            st = ekf_update_heading(e, o.v[0], o.var);
        } else if (ekf_back_at(e, o.t_us, &bk) != ST_OK) {
            continue;
        } else if (o.kind == LAT_FACE_RANGE) {
            const ekf_line_t ln = { .nx = side * lm->ty, .ny = -side * lm->tx,           /* into the path */
                                    .d = side * (lm->ty * lm->px - lm->tx * lm->py) };
            st = ekf_update_face_range(e, &ln, q->lm_x, q->lm_y, 0.0f, side, o.v[0], o.var, &bk);
        } else {
            st = ekf_update_point(e, lm->px, lm->py, o.v[0], o.v[1], o.var, &bk);
        }
        if (st == ST_OK) { n++; }
    }
    return n;
}

float msn_sig_perp(const msn_t *m, const ekf_out_t *est)
{
    const seg_t *sg = cur(m);
    if (m->mode != MSN_AUTO || (sg->type != SEG_LINE && sg->type != SEG_ARC)) { return 0.0f; }
    map_frame_t f;
    map_seg_frame(sg, est->x[0], est->x[1], est->x[2], &f);
    const float v = f.nx * f.nx * est->P_diag[0] + 2.0f * f.nx * f.ny * est->P_xy + f.ny * f.ny * est->P_diag[1];
    return sqrtf(fmaxf(v, 0.0f));
}

st_t msn_apply(const msn_out_t *o, drv_t *d)
{
    switch (o->cmd) {
    case MC_VEL:       drv_vel(d, o->v, o->w); return ST_OK;
    case MC_MOVE_FROM: return drv_move_from(d, o->D, o->v0, o->v, o->a_acc, o->a_dec);
    case MC_MOVE:      return drv_move(d, o->D, o->v, o->t_acc, o->t_dec);
    case MC_TURN_ENC:  return drv_turn_enc(d, o->D, o->w, o->t_acc);
    case MC_STOP:      drv_stop(d); return ST_OK;
    case MC_BRAKE:     drv_brake(d); return ST_OK;
    case MC_HOLD:      drv_hold(d); return ST_OK;
    case MC_DISABLE:   drv_disable(d); return ST_OK;
    case MC_NONE:
    default:           return ST_OK;
    }
}
