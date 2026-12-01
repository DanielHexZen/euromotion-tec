/* replay.c — replay a recorded log through ekf, gnd and lat on the host (spec §14.4, REQ-TST-03), to tune
 * thresholds offline. Library function replay_run(); the command line tool is built with -DREPLAY_MAIN
 * (`make -C test replay`, then `./replay tools/data/<date>/log.txt`, course = course_jardin, or rect10 as second argument).
 *
 * Log format, plain text, one record per line, fields separated by blanks, '#' starts a comment line,
 * blank lines are ignored. Times are the TIM2 microseconds of the vehicle, counts the accumulated wheel-forward
 * counts of enc_read(), angles rad, lengths m:
 *   POSE0 x y theta                       initial pose, before the first ODO (default: course start pose)
 *   SEG   idx                             current course segment (lat_begin_segment follows)
 *   ODO   t_us cntL cntR dpsi             one S_CTRL tick: encoder snapshot and the yaw integral between this
 *                                         and the previous ODO (gyro); "nan" = encoder mode. The first ODO
 *                                         only primes the counts and the time.
 *   VL    t_us id range_m status roll     one VL53L1X result (id = VL_* of vl.h, status 0 = valid, roll of att)
 * Per ODO the order of §5.3 is run: ekf_predict, msn_aid_edges, msn_aid_landmarks, gnd_step. A VL record goes to
 * gnd_on_meas (S2 only) and lat_on_meas (L1 only) at once; S2 is not fed within lat_gnd_mask of a landmark
 * window (D-90), as in the vehicle app. */
#include "replay.h"

#include <string.h>

#include "msn.h"
#include "par.h"

typedef struct {
    ekf_t e; gnd_t g; lat_t l; msn_t m; ekf_bl_t bl[2];
    int32_t c0[2], cnt[2];
    uint32_t t0;
    bool primed;
} rp_t;

static void apply_odo(rp_t *r, uint32_t t_us, const int32_t cnt[2], float dpsi, replay_res_t *res)
{
    const par_t *q = par();
    r->cnt[0] = cnt[0]; r->cnt[1] = cnt[1];
    if (r->primed) {
        const ekf_odo_t u = { .ds_l = (float)ekf_backlash(&r->bl[0], cnt[0] - r->c0[0], (uint32_t)q->odo_backlash_l)
                                      * q->odo_m_per_cnt * q->odo_scale_l,
                              .ds_r = (float)ekf_backlash(&r->bl[1], cnt[1] - r->c0[1], (uint32_t)q->odo_backlash_r)
                                      * q->odo_m_per_cnt * q->odo_scale_r,
                              .dpsi = dpsi, .dt = (float)(uint32_t)(t_us - r->t0) * 1.0e-6f, .t_us = t_us, .still = false };
        ekf_predict(&r->e, &u);
        res->n_edge_events += (uint32_t)(uint8_t)(r->g.ev_head - r->g.ev_tail);
        (void)msn_aid_edges(&r->m, &r->g, &r->e);
        (void)msn_aid_landmarks(&r->m, &r->l, &r->e);
        gnd_step(&r->g, t_us);
    }
    r->c0[0] = cnt[0]; r->c0[1] = cnt[1]; r->t0 = t_us; r->primed = true;
    res->n_odo++;
}

int replay_run(FILE *f, const course_t *c, replay_res_t *res)
{
    static rp_t r;                                   /* ~10 kB: not on the stack */
    memset(&r, 0, sizeof r);
    memset(res, 0, sizeof *res);
    ekf_init(&r.e);
    ekf_reset_pose(&r.e, c->start_x, c->start_y, c->start_theta);
    gnd_init(&r.g);
    lat_init(&r.l);
    lat_bind_gnd(&r.l, &r.g);
    msn_init(&r.m);
    r.m.course = c;
    r.m.mode = MSN_AUTO;
    r.m.st = MSN_AUTO_DRIVE;

    char line[160];
    int n = 0;
    while (fgets(line, sizeof line, f) != NULL) {
        n++;
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r' || line[0] == '\0') { continue; }
        unsigned long t_us;
        long cl, cr, id, st;
        float a, b, d, e;
        unsigned idx;
        if (sscanf(line, "POSE0 %f %f %f", &a, &b, &d) == 3) {
            ekf_reset_pose(&r.e, a, b, d);
        } else if (sscanf(line, "SEG %u", &idx) == 1 && idx < c->n_seg) {
            r.m.seg = (uint16_t)idx;
            res->n_seg++;
        } else if (sscanf(line, "ODO %lu %ld %ld %f", &t_us, &cl, &cr, &a) == 4) {
            apply_odo(&r, (uint32_t)t_us, (int32_t[2]){ (int32_t)cl, (int32_t)cr }, a, res);
        } else if (sscanf(line, "VL %lu %ld %f %ld %f", &t_us, &id, &a, &st, &b) == 5 && id >= 0 && id < (long)VL_N) {
            const vl_meas_t m = { .range_m = a, .status = (uint8_t)st, .signal_kcps = 10.0f, .t_us = (uint32_t)t_us };
            const float s_enc = 0.5f * par()->odo_m_per_cnt * ((float)r.cnt[0] * par()->odo_scale_l + (float)r.cnt[1] * par()->odo_scale_r);
            if (!lat_near_window(&r.l, par()->lat_gnd_mask)) { gnd_on_meas(&r.g, (uint8_t)id, &m, b, 0.0f); }
            lat_on_meas(&r.l, (uint8_t)id, &m, s_enc, b);
            res->n_vl++;
        } else {
            (void)d; (void)e;
            return -n;
        }
    }
    res->x = r.e.x[0]; res->y = r.e.x[1]; res->th = r.e.x[2];
    memcpy(res->n_acc, r.e.n_acc, sizeof res->n_acc);
    memcpy(res->n_rej, r.e.n_rej, sizeof res->n_rej);
    res->cls_s2 = gnd_class(&r.g, VL_S2);
    return n;
}

#ifdef REPLAY_MAIN
int main(int argc, char **argv)
{
    if (argc < 2 || argc > 3) { fprintf(stderr, "usage: replay LOG [rect10]   (default: course_jardin, as flown)\n"); return 2; }
    const course_t *c = (argc == 3 && strcmp(argv[2], "rect10") == 0) ? &course_rect10 : &course_jardin;
    FILE *f = fopen(argv[1], "r");
    if (f == NULL) { perror(argv[1]); return 2; }
    (void)par_init();
    par_set_stationary(true);
    (void)par_set(675U, 1.0f);                     /* lat_en (D-93): replay evaluates the landmarks whatever the vehicle had */
    replay_res_t r;
    const int n = replay_run(f, c, &r);
    (void)fclose(f);
    if (n < 0) { fprintf(stderr, "%s:%d: cannot parse\n", argv[1], -n); return 1; }
    printf("%d lines: %u ODO, %u VL, %u SEG\n", n, r.n_odo, r.n_vl, r.n_seg);
    printf("pose x %.3f y %.3f theta %.3f deg\n", (double)r.x, (double)r.y, (double)(r.th * RAD2DEG_F));
    static const char *NAME[EKF_U_N] = { "zupt", "edge", "face", "heading", "point" };
    for (int t = 0; t < (int)EKF_U_N; t++) {
        printf("%-8s accepted %lu rejected %lu\n", NAME[t], (unsigned long)r.n_acc[t], (unsigned long)r.n_rej[t]);
    }
    return 0;
}
#endif
