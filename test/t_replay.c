/* t_replay — the replay tool of REQ-TST-03 on a synthetic log written by the test itself: a straight drive
 * with a 0.5 deg start heading error and a face beside the track; the replay through ekf, gnd and lat must
 * pull the heading in (landmarks) or leave it (course without landmarks), deterministically. */
#include <math.h>
#include <string.h>

#include "map.h"
#include "par.h"
#include "replay.h"
#include "test.h"

static seg_t g_seg[2];
static lm_t g_lm[1];
static course_t g_course;

static void build(bool with_lm)
{
    memset(g_seg, 0, sizeof g_seg);
    g_seg[0] = (seg_t){ .type = SEG_LINE, .g.line = { 0.0f, 0.0f, 20.0f, 0.0f }, .v_max = 0.3f, .w_left = 0.6f,
                        .w_right = 0.6f, .flags = SEG_F_STOP_AT_END, .lm_count = with_lm ? 1U : 0U };
    g_seg[1] = (seg_t){ .type = SEG_FINISH };
    g_lm[0] = (lm_t){ .type = LM_FACE, .side = -1, .s_from = 2.0f, .s_to = 8.0f, .px = 0.0f,
                      .py = par()->lm_y - 0.2f, .tx = 1.0f, .ty = 0.0f, .sigma = 0.005f };
    g_course = (course_t){ .name = "replay", .seg = g_seg, .n_seg = 2U, .lm = g_lm, .n_lm = with_lm ? 1U : 0U };
}

/* 0.3 m/s, 20 ms ticks, both wheels, perfect gyro (dpsi 0); L1 sees open grass at 0.8 m, from x = 1.5 m the face; S2 sees the ground */
static void write_log(FILE *f, int n_ticks)
{
    const double mpc = (double)par()->odo_m_per_cnt;
    fputs("# synthetic log, REQ-TST-03\nPOSE0 0 0 0.0087266\nSEG 0\n\n", f);
    for (int i = 0; i <= n_ticks; i++) {
        const double x = 0.006 * (double)i;
        const long cnt = (long)floor(x / mpc);
        fprintf(f, "ODO %lu %ld %ld 0\n", (unsigned long)i * 20000UL, cnt, cnt);
        fprintf(f, "VL %lu 6 %.6f 0 0\n", (unsigned long)i * 20000UL, (x >= 1.5) ? 0.2 : 0.8);
        fprintf(f, "VL %lu 7 %.6f 0 0\n", (unsigned long)i * 20000UL, (double)par()->lat_h / sin((double)par()->lat_tilt));
    }
}

void t_replay(void)
{
    (void)par_init();
    par_set_stationary(true);
    CHECK(par_set(675U, 1.0f) == ST_OK);                                 /* lat_en (D-93) */
    replay_res_t a, b;

    REQ("REQ-TST-03: replay of a synthetic log through ekf, gnd and lat; landmarks pull the heading in");
    FILE *f = tmpfile();
    CHECK(f != NULL);
    write_log(f, 900);
    build(true);
    rewind(f);
    CHECK(replay_run(f, &g_course, &a) > 1800);
    CHECK(a.n_odo == 901U && a.n_vl == 1802U && a.n_seg == 1U);
    CHECK(a.n_acc[EKF_U_HEADING] == 1U && a.n_acc[EKF_U_FACE] == 1U);
    CHECK(fabsf(a.th) < 0.15f * DEG2RAD_F);

    REQ("REQ-TST-03: the same log is deterministic; without landmarks the 0.5 deg error stays");
    rewind(f);
    CHECK(replay_run(f, &g_course, &b) > 0);
    CHECK(memcmp(&a, &b, sizeof a) == 0);
    build(false);
    rewind(f);
    CHECK(replay_run(f, &g_course, &b) > 0);
    CHECK(b.n_acc[EKF_U_HEADING] == 0U && fabsf(b.th - 0.0087266f) < 0.05f * DEG2RAD_F);
    CHECK(fabsf(b.x - 5.4f) < 0.05f);                                  /* 900 ticks x 6 mm, odometry */
    (void)fclose(f);

    REQ("REQ-TST-03: a line that does not parse is reported by number, the records before it are applied");
    f = tmpfile();
    fputs("# c\nSEG 0\nODO 0 0 0 0\nODO 20000 94 94 0\nGARBAGE 1 2\nODO 40000 188 188 0\n", f);
    rewind(f);
    build(false);
    CHECK(replay_run(f, &g_course, &a) == -5);
    CHECK(a.n_odo == 2U);
    (void)fclose(f);
}
