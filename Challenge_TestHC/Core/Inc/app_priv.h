/* app_priv.h — state shared by app.c and app_cmd.c (both are the `app` module, REQ-APP-01). */
#ifndef APP_PRIV_H
#define APP_PRIV_H

#include "app_config.h"
#include "att.h"
#include "console.h"
#include "drv.h"
#include "ekf.h"
#include "fwd.h"
#include "gnd.h"
#include "lat.h"
#include "msn.h"
#include "par.h"

#define APP_VERSION  "0.7-phase7"   /* D-100: phase 7 tells itself apart from phase4-telemetry (0.4) */
#define APP_FW_MAJOR 0U
#define APP_FW_MINOR 7U

typedef struct {
    drv_t       drv;
    msn_t       msn;             /* owns the mode (IDLE, BENCH, MANUAL, AUTO, FAULT), D-87         */
    bool        stopping;        /* BENCH: a stop was requested, leave BENCH once the drive rests */
    bool        bench_motion;    /* a console motion command asked msn for BENCH: do not let its entry HOLD cancel it */
    com_port_t  mode_port;       /* port that asked for MANUAL / AUTO: gets the answer             */
    bool        mode_wait;
    float       y_off;           /* msn lateral path offset of the last tick, m (capture set 2)    */
    bool        man_pending;     /* M in IDLE: the command is given to msn once it is in MANUAL     */
    float       man_v, man_w;
    drv_event_t drv_ev_prev;     /* event of the last drv_step, fed to msn in the next tick        */
    bool        sched_ok;
    com_port_t  ol_port;         /* port that owns the open-loop dead-man (REQ-CON-03)             */
    uint32_t    fault_t0_ms;
    uint32_t    tick_hz_x10;     /* measured, REQ-SCH-02                                           */
    uint32_t    cpu_permille;
    uint32_t    boot_status;     /* bit n = init step n failed                                     */
    att_t       att;             /* S_FAST, imu_drain                                              */
    ekf_t       ekf;             /* S_CTRL, first step (D-30)                                      */
    bool        ekf_primed;      /* false: the next S_CTRL only stores the counts (after enc_zero) */
    uint32_t    ekf_cyc_max;     /* cycles of ekf_predict, REQ-NFR-03                              */
    bool        turn_gyro;       /* W: the end angle is checked against the yaw integral           */
    float       turn_target_rad, turn_acc_rad;
    uint8_t     turn_fix;
    gnd_t       gnd;             /* S2 ground class (D-70); fed in S_FAST, read by msn (D-84, D-85)  */
    uint16_t    vl_seq[VL_N];    /* last result consumed per sensor                                */
    lat_t       lat;             /* L1 landmarks (D-90, lat_en D-93); fed and drained in S_CTRL, masks S2 in S_FAST */
    fwd_t       fwd;             /* F1/F2 reflex and speed governor (REQ-FWD-01), read by msn       */
    bool        imus;            /* IMUS stream on USB, one line per S_CTRL (H7, D-74)            */
    float       duty[2];         /* last duty sent to mot_set, for TELEM_FAST                     */
    float       ekf_ds[2], ekf_dpsi;   /* last EKF odometry input, for capture set 1 (NAN: no gyro) */
    uint32_t    stack_free;      /* bytes never touched since boot, S_SLOW                        */
    bool        vls;             /* VLS stream on USB, one line per S2 result (H9b/H9, D-79)      */
    struct {                     /* LATCAL (REQ-VL-10): S2 slant ranges over 1 s                  */
        bool       on;
        com_port_t port;
        uint32_t   t0_us;
        uint8_t    n;
        float      r[64];
    } latcal;
} app_state_t;

extern app_state_t g_app;

/* Turn-in-place rate: the wheels use the D speed and ramp; there is no separate turn-rate
 * parameter before nav (phase 3). omega = v_nom / (b/2). */
static inline float app_turn_w(const par_t *q) { return q->drv_v_nom / (0.5f * q->odo_wheelbase); }

void        app_cmd_exec(const con_cmd_t *c);                 /* app_cmd.c */
void        app_print_status(com_port_t p);                   /* app_cmd.c */
const char *app_mode_name(void);                              /* app.c     */
bool        app_clear_faults(void);                           /* app.c: true if now out of FAULT */
void        app_stop(void);                                   /* app_cmd.c: s, STOP frame      */
st_t        app_mode_req(uint8_t mode, com_port_t p, bool *wait);   /* app_cmd.c: 0 IDLE .. 3 AUTO */

#endif
