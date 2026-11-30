/* lat.c — spec §7.15 (REQ-LAT-01..06, D-90: L1, horizontal, perpendicular to the right). Face fit from running sums, no sample buffer: lat_n_max only caps N. */
#include "lat.h"

#include <string.h>

#include "par.h"

#define LAT_SIDE          (-1)                  /* L1 looks to the right, u_s = (0, -1) (D-90) */
#define LAT_Y_OFF_MAX_M   0.1f                  /* REQ-LAT-03 */
#define LAT_HEAD_DEV_RAD  (0.5f * DEG2RAD_F)    /* REQ-LAT face fit: EKF heading change over the window */
#define LAT_NOTCH_N       2U
#define LAT_W_LO          0.5f                  /* notch width window of the post notch */
#define LAT_W_HI          2.0f

void lat_init(lat_t *l) { memset(l, 0, sizeof *l); }
void lat_bind_gnd(lat_t *l, const gnd_t *g) { l->gnd = g; }

static void push(lat_t *l, const lat_out_t *o)
{
    if ((uint8_t)(l->head - l->tail) >= LAT_OUT_N) { l->tail++; }
    l->out[l->head % LAT_OUT_N] = *o;
    l->head++;
}

bool lat_pop(lat_t *l, lat_out_t *out)
{
    if (l->suppressed || l->head == l->tail) { return false; }
    *out = l->out[l->tail % LAT_OUT_N];
    l->tail++;
    return true;
}

uint8_t lat_ground_class(const lat_t *l, uint8_t id)
{
    return (l->gnd != NULL) ? (uint8_t)gnd_class(l->gnd, id) : (uint8_t)GND_CL_UNKNOWN;
}

bool lat_near_window(const lat_t *l, float margin_m)
{
    if (par()->lat_en < 0.5f) { return false; }       /* D-93: no S2 masking (also with windows left from lat_en 1) */
    for (uint8_t k = 0U; k < l->n; k++) {
        const lm_t *m = &l->lm[l->e[k].idx];
        if (l->e[k].usable && l->ctx.s_seg_m >= m->s_from - margin_m && l->ctx.s_seg_m <= m->s_to + margin_m) { return true; }
    }
    return false;
}

void lat_begin_segment(lat_t *l, const seg_t *sg, const lm_t *lm, uint16_t n_lm)
{
    const gnd_t *g = l->gnd;
    memset(l, 0, sizeof *l);
    l->gnd = g;
    l->lm = lm;
    l->seg = sg;
    if (sg->type != SEG_LINE || (sg->flags & SEG_F_NO_LANDMARKS) != 0U || lm == NULL) { return; }
    const par_t *q = par();
    const float reach = q->lat_r_max;
    for (uint16_t k = 0U; k < sg->lm_count && l->n < LAT_LM_MAX && (uint32_t)sg->lm_first + k < n_lm; k++) {
        const uint16_t i = (uint16_t)(sg->lm_first + k);
        const lm_t *m = &lm[i];
        map_frame_t f;
        map_seg_frame(sg, m->px, m->py, 0.0f, &f);
        /* nominal horizontal distance sensor -> surface: the sensor sits at e_y = lm_y (signed, right < 0) */
        float d = (float)m->side * (f.e_y - q->lm_y);
        if (m->type == LM_POST) { d -= m->r_post; }
        lat_lm_state_t *e = &l->e[l->n++];
        e->idx = i;
        e->usable = (m->side == LAT_SIDE) && d <= reach;
    }
}

/* ---- face -------------------------------------------------------------------------------- */
static void face_finish(lat_t *l, lat_lm_state_t *e)
{
    const par_t *q = par();
    const lm_t *m = &l->lm[e->idx];
    e->done = true;
    e->in_win = false;
    const float n = (float)e->n, span = e->s_max - e->s_min;
    const float det = n * e->sxx - e->sx * e->sx;
    if (e->taint || e->n < (uint16_t)q->lat_n_min || span < q->lat_span_min || !(det > 0.0f)
        || e->th_dev >= LAT_HEAD_DEV_RAD) { return; }
    const float b = (n * e->sxy - e->sx * e->sy) / det;
    const float sse = (e->syy - e->sy * e->sy / n) - b * (e->sxy - e->sx * e->sy / n);
    const float rms = sqrtf(fmaxf(sse, 0.0f) / n);
    if (rms > q->lat_rms_max) { return; }
    const float side = (float)LAT_SIDE;
    const float delta = asinf(clampf(-side * b, -1.0f, 1.0f));
    const float sig_s = m->sigma / span;                       /* survey error over the span (D-89 proposal) */
    float var_d = 12.0f * rms * rms / (n * span * span);
    var_d = fmaxf(var_d, q->lat_sig_face_min * q->lat_sig_face_min) + sig_s * sig_s;
    const float y_bar = e->r0 + e->sy / n;
    const float r_end = y_bar + b * ((e->s_last - e->s0) - e->sx / n);
    push(l, &(lat_out_t){ .kind = LAT_HEADING, .lm = e->idx, .t_us = e->t_last, .s_m = e->s_last,
                          .v = { atan2f(m->ty, m->tx) + delta, 0.0f }, .var = var_d });
    push(l, &(lat_out_t){ .kind = LAT_FACE_RANGE, .lm = e->idx, .t_us = e->t_last, .s_m = e->s_last,
                          .v = { r_end, 0.0f }, .var = rms * rms + m->sigma * m->sigma });
}

static void face_sample(lat_t *l, lat_lm_state_t *e, float r, float s, uint32_t t_us)
{
    if (e->n == 0U) { e->s0 = s; e->r0 = r; e->s_min = e->s_max = s; }
    const float x = s - e->s0, y = r - e->r0;
    e->n++;
    e->sx += x; e->sy += y; e->sxx += x * x; e->sxy += x * y; e->syy += y * y;
    e->s_min = fminf(e->s_min, s);
    e->s_max = fmaxf(e->s_max, s);
    e->s_last = s; e->r_last = r; e->t_last = t_us;
    if (e->n >= (uint16_t)par()->lat_n_max) { face_finish(l, e); }
}

/* ---- post -------------------------------------------------------------------------------- */
static uint32_t t_mid(uint32_t a, uint32_t b) { return a + (uint32_t)((int32_t)(b - a) / 2); }

static void notch_end(lat_t *l, lat_lm_state_t *e, float s_end, uint32_t t_end)
{
    const lm_t *m = &l->lm[e->idx];
    const float s_out = 0.5f * (e->s_last_in + s_end);
    const uint32_t t_out = t_mid(e->t_last_in, t_end);
    const float width = s_out - e->s_in;
    const float expect = 2.0f * m->r_post + 2.0f * e->r_min * tanf(par()->lat_beta);
    if (!(width >= LAT_W_LO * expect && width <= LAT_W_HI * expect)) { return; }
    const par_t *q = par();
    const float side = (float)LAT_SIDE;
    push(l, &(lat_out_t){ .kind = LAT_POINT, .lm = e->idx, .t_us = t_mid(e->t_in, t_out),
                          .s_m = 0.5f * (e->s_in + s_out),
                          .v = { q->lm_x, q->lm_y + side * (e->r_min + m->r_post) },
                          .var = m->sigma * m->sigma });
    e->done = true;
}

static void post_sample(lat_t *l, lat_lm_state_t *e, float r, float s, uint32_t t_us)
{
    const par_t *q = par();
    if (e->in_notch) {
        if (r < e->bg_ref - e->thr) {
            e->r_min = fminf(e->r_min, r);
            e->s_last_in = s; e->t_last_in = t_us;
            return;
        }
        e->in_notch = false;
        e->below = 0U;
        notch_end(l, e, s, t_us);
    } else if (e->bg_n >= LAT_BG_N) {
        float tmp[LAT_BG_N];
        memcpy(tmp, e->bg, sizeof tmp);
        const float bg = gnd_median(tmp, LAT_BG_N);
        const float thr = fminf(q->lat_notch_depth, 0.5f * bg);            /* REQ-LAT-06 */
        if (r < bg - thr) {
            if (e->below == 0U) { e->s_a = s; e->t_a = t_us; e->r_min = r; } else { e->r_min = fminf(e->r_min, r); }
            if (++e->below >= LAT_NOTCH_N) {
                e->in_notch = true;
                e->bg_ref = bg; e->thr = thr;
                e->s_in = e->have_prev ? 0.5f * (e->s_prev + e->s_a) : e->s_a;
                e->t_in = e->have_prev ? t_mid(e->t_prev, e->t_a) : e->t_a;
                e->s_last_in = s; e->t_last_in = t_us;
            }
            return;
        }
        e->below = 0U;                                                     /* a single low sample is dropped */
    }
    e->bg[e->bg_i] = r;
    e->bg_i = (uint8_t)((e->bg_i + 1U) % LAT_BG_N);
    if (e->bg_n < LAT_BG_N) { e->bg_n++; }
    e->s_prev = s; e->t_prev = t_us; e->have_prev = true;
}

/* ---- entry points ------------------------------------------------------------------------ */
void lat_set_ctx(lat_t *l, const lat_ctx_t *c)
{
    l->ctx = *c;
    l->suppressed = fabsf(c->y_off_m) > LAT_Y_OFF_MAX_M || !c->drive;        /* REQ-LAT-03 */
    if (l->suppressed) { l->tail = l->head; }
    for (uint8_t k = 0U; k < l->n; k++) {
        lat_lm_state_t *e = &l->e[k];
        const lm_t *m = &l->lm[e->idx];
        const bool win = e->usable && !e->done && c->s_seg_m >= m->s_from && c->s_seg_m <= m->s_to;
        if (win && !e->in_win) {
            *e = (lat_lm_state_t){ .idx = e->idx, .usable = true, .in_win = true, .th0 = c->theta_rad };
        } else if (!win && e->in_win) {
            if (m->type == LM_FACE) { face_finish(l, e); } else { e->done = true; e->in_win = false; }
            continue;
        }
        if (e->in_win) {
            e->th_dev = fmaxf(e->th_dev, fabsf(wrap_pi(c->theta_rad - e->th0)));
            if (l->suppressed) { e->taint = true; }
        }
    }
}

void lat_on_meas(lat_t *l, uint8_t id, const vl_meas_t *m, float s_enc_m, float roll_rad)
{
    if (id != VL_L1 || m->status != VL_ST_VALID) { return; }
    const float r = m->range_m * cosf(roll_rad);                            /* REQ-LAT-04: horizontal range, tilt 0 */
    if (!(r >= par()->lat_r_min && r <= par()->lat_r_max)) { return; }      /* REQ-LAT-05 */
    for (uint8_t k = 0U; k < l->n; k++) {
        lat_lm_state_t *e = &l->e[k];
        if (!e->in_win || e->taint) { continue; }
        if (l->lm[e->idx].type == LM_FACE) { face_sample(l, e, r, s_enc_m, m->t_us); }
        else { post_sample(l, e, r, s_enc_m, m->t_us); }
    }
}
