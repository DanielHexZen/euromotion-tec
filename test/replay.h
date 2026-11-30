/* replay.h — offline replay of a recorded log through ekf, gnd and lat (spec §14.4, REQ-TST-03). Format: replay.c. */
#ifndef REPLAY_H
#define REPLAY_H

#include <stdint.h>
#include <stdio.h>

#include "ekf.h"
#include "gnd.h"
#include "map.h"

typedef struct {
    unsigned n_odo, n_vl, n_seg;          /* records applied                            */
    float    x, y, th;                    /* EKF pose after the last record             */
    uint32_t n_acc[EKF_U_N], n_rej[EKF_U_N];
    uint32_t n_edge_events;               /* gnd edge events seen (before msn_aid_edges) */
    gnd_class_t cls_s2;                   /* published S2 class after the last record    */
} replay_res_t;

/* Replays the log in f on course c (landmarks and segments of c; AUTO and DRIVE are assumed). Parameters are
 * the caller's (par_init() first). Returns the number of lines read, or -(line number) of the first line
 * that does not parse; *res is filled up to that line. */
int replay_run(FILE *f, const course_t *c, replay_res_t *res);

#endif
