/* whl.h — per-wheel controller (spec §7.8). Pure. */
#ifndef WHL_H
#define WHL_H

#include "app_config.h"
#include "units.h"

#define WHL_L 0U
#define WHL_R 1U

#define WHL_ROLLING 0x01U
#define WHL_SAT     0x02U
#define WHL_STALL   0x04U
#define WHL_RUNAWAY 0x08U
#define WHL_TRACK   0x10U

/* Detector thresholds fixed by REQ-WHL-04; persistence is the parameter whl_fault_time. */
#define WHL_STALL_DUTY   0.5f
#define WHL_STALL_V_MPS  0.005f
#define WHL_RUN_DUTY     0.1f
#define WHL_RUN_V_MPS    0.020f

typedef struct {
    float x_ref_m, v_ref_mps, a_ref_mps2;   /* reference from drv                       */
    float v_sync_mps;                       /* L/R coupling term from drv               */
    float x_m, v_mps;                       /* measured                                 */
    float u_bat_v;                          /* filtered pack voltage, < BAT_ABSENT_V = none */
    float dt_s;                             /* from timestamps                          */
    bool  pos_loop;                         /* false: pure speed control                */
} whl_in_t;

typedef struct {
    float   duty_d;                         /* to mot_set()                             */
    float   v_cmd_mps, e_x_m, e_v_mps, integ_d, ff_d;
    uint8_t flags;
} whl_out_t;

typedef struct {
    uint8_t  side;
    float    integ_d;
    bool     rolling;
    uint16_t n_stall, n_runaway, n_track;   /* consecutive control ticks                */
    uint32_t dt_glitch;                     /* REQ-WHL-05 statistics                    */
} whl_t;

void whl_init(whl_t *w, uint8_t side);
void whl_reset(whl_t *w);                   /* integrator 0, detectors cleared          */
void whl_step(whl_t *w, const whl_in_t *in, whl_out_t *out);   /* pure, any context     */
/* dt outside [0.5, 2] x nominal -> nominal (REQ-WHL-05). */
float whl_dt_guard(float dt_s, bool *glitch);

/* ---- speed estimators (spec 7.6.4) ----------------------------------------------------------------- */
/* EST_DIFF, REQ-ENC-05: v <- v + alpha (dx / dt - v) with dx the wheel travel over the control period. drv uses
 * it for the wheel speed. */
float whl_speed_diff(float v_prev, float dx_m, float dt_s, float alpha);

/* EST_MT, REQ-ENC-05: history of the 1 kHz snapshots (count, TIM2 time) of one wheel. Not wired into drv:
 * the control step has only the 50 Hz pair today; the 1 kHz ISR would call whl_mt_push(). */
#define WHL_MT_N 32U                        /* >= the control period in snapshots */
typedef struct {
    int32_t  cnt[WHL_MT_N];
    uint32_t t_us[WHL_MT_N];
    uint8_t  head, n;                       /* next write slot, entries held */
    uint32_t t_chg_us;                      /* snapshot time of the last count change */
    int8_t   dir;                           /* sign of that change, 0 = none seen yet */
} whl_mt_t;

void  whl_mt_init(whl_mt_t *h);
void  whl_mt_push(whl_mt_t *h, int32_t cnt, uint32_t t_us);
/* Speed at the newest snapshot over the window (the control period): first-to-last count change inside it
 * when there are two or more, else m_per_cnt / (time since the last change) with its sign (an upper
 * bound that decays), 0 once that time exceeds enc_mt_zero_s. */
float whl_mt_speed(const whl_mt_t *h, float m_per_cnt, float window_s);

#endif
