/* app_priv.h — state shared by app.c and app_cmd.c (both are the `app` module, REQ-APP-01). */
#ifndef APP_PRIV_H
#define APP_PRIV_H

#include "att.h"
#include "console.h"
#include "drv.h"
#include "ekf.h"
#include "fwd.h"
#include "gnd.h"
#include "par.h"

/* Phase-0 modes. msn (phase 3) takes this over and adds MANUAL and AUTO. */
typedef enum { APP_IDLE = 0, APP_BENCH, APP_FAULT } app_mode_t;

typedef struct {
    drv_t       drv;
    app_mode_t  mode;
    bool        stopping;        /* BENCH: a stop was requested, leave BENCH once the drive rests */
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
    gnd_t       gnd;             /* S2 ground class (D-70); fed in S_FAST, display only until msn */
    uint16_t    vl_seq[VL_N];    /* last result consumed per sensor                                */
    fwd_t       fwd;             /* F1/F2 reflex (REQ-FWD-01); brakes BENCH moves if P637 (D-83)   */
    float       reflex_r0_m;     /* forward range when the reflex braked; NAN = no reflex stop     */
    bool        imus;            /* IMUS stream on USB, one line per S_CTRL (H7, D-74)            */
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
void        app_enter_fault(reaction_t r);                    /* app.c     */
const char *app_mode_name(void);                              /* app.c     */
bool        app_clear_faults(void);                           /* app.c: true if now out of FAULT */

#endif
