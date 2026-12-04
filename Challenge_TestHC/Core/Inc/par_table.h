/* par_table.h — the single parameter list (REQ-PAR-01/02, spec §10).
 * X(id, name, default, unit, min, max, flags)   flags: PAR_L live, PAR_S stationary only.
 * IDs are never reused (REQ-PAR-05). Groups join this list as their phase arrives. */
#ifndef PAR_TABLE_H
#define PAR_TABLE_H

#define PAR_L 1U
#define PAR_S 2U

/* D-97: vehicle value; the host tests model an ideal gyro and build with 0 (test/Makefile). */
#ifndef ODO_CRAB
#define ODO_CRAB (-8.4e-3f)       /* D-109: leg 1 taped 15/45/70/130 mm right at 2/4/8/16 m */
#endif
#ifndef EKF_BG_DRIVE
#define EKF_BG_DRIVE (-1.31e-3f)   /* D-108: -1.4e-3 + 8.6e-5 from three AUTO leg-1 runs */
#endif

#define PAR_TABLE(X) \
    /* 10.1 actuation and wheel control */ \
    X(100, mot_d_max,        1.0f,      "-",       0.5f,    1.0f,   PAR_L) \
    X(101, mot_d_min,        0.0f,      "-",       0.0f,    0.2f,   PAR_L) \
    X(102, mot_slew_ol,      2.0f,      "1/s",     0.5f,    10.0f,  PAR_L) \
    X(110, whl_kp_v,         0.45f,     "1/(m/s)", 0.0f,    5.0f,   PAR_L) \
    X(111, whl_ki_v,         8.98f,     "1/m",     0.0f,    100.0f, PAR_L) \
    X(112, whl_i_max,        0.30f,     "-",       0.0f,    1.0f,   PAR_L) \
    X(113, whl_kp_x,         2.0f,      "1/s",     0.0f,    10.0f,  PAR_L) \
    X(114, whl_v_corr_max,   0.10f,     "m/s",     0.0f,    0.3f,   PAR_L) \
    X(115, whl_tau_m,        0.04975f,   "s",       0.0f,    0.5f,   PAR_L) \
    X(116, whl_ks_l,         0.0524f,   "-",       0.0f,    0.5f,   PAR_L) \
    X(117, whl_kv_l,         1.3605f,   "1/(m/s)", 0.5f,    3.0f,   PAR_L) \
    X(118, whl_ks_r,         0.0612f,   "-",       0.0f,    0.5f,   PAR_L) \
    X(119, whl_kv_r,         1.3077f,   "1/(m/s)", 0.5f,    3.0f,   PAR_L) \
    X(120, whl_ksb_l,        0.1100f,   "-",       0.0f,    0.6f,   PAR_L) \
    X(121, whl_ksb_r,        0.1350f,   "-",       0.0f,    0.6f,   PAR_L) \
    X(122, whl_v_moving,     0.008f,    "m/s",     0.002f,  0.05f,  PAR_L) \
    X(123, whl_v_stopped,    0.003f,    "m/s",     0.001f,  0.02f,  PAR_L) \
    X(124, whl_v_zero,       0.002f,    "m/s",     0.0f,    0.01f,  PAR_L) \
    X(125, whl_speed_alpha,  0.5f,      "-",       0.05f,   1.0f,   PAR_L) \
    X(126, whl_fault_time,   0.6f,      "s",       0.2f,    3.0f,   PAR_L) \
    X(127, whl_track_max,    0.04f,     "m",       0.01f,   0.2f,   PAR_L) \
    X(128, whl_ff_norm_en,   0.0f,      "bool",    0.0f,    1.0f,   PAR_S) \
    X(129, whl_ff_u_ref,     12.0f,     "V",       9.0f,    13.0f,  PAR_S) \
    X(150, drv_pos_tol,      0.002f,    "m",       0.0005f, 0.02f,  PAR_L) \
    X(151, drv_v_settle,     0.020f,    "m/s",     0.005f,  0.1f,   PAR_L) \
    X(152, drv_settle_timeout, 1.0f,    "s",       0.2f,    5.0f,   PAR_L) \
    X(153, drv_k_sync,       3.0f,      "1/s",     0.0f,    20.0f,  PAR_L) \
    X(154, drv_v_max,        0.45f,     "m/s",     0.1f,    0.6f,   PAR_L) \
    X(155, drv_w_max,        2.5f,      "rad/s",   0.5f,    4.0f,   PAR_L) \
    X(156, drv_a_max,        0.3f,      "m/s2",    0.05f,   1.0f,   PAR_L) \
    X(157, drv_a_stop,       0.5f,      "m/s2",    0.1f,    2.0f,   PAR_L) \
    X(158, drv_alpha_max,    3.0f,      "rad/s2",  0.5f,    10.0f,  PAR_L) \
    X(159, drv_v_whl_max,    0.45f,     "m/s",     0.1f,    0.6f,   PAR_L) \
    X(160, drv_e_ref_max,    0.05f,     "m",       0.01f,   0.2f,   PAR_L) \
    X(161, drv_v_nom,        0.30f,     "m/s",     0.02f,   0.6f,   PAR_L) \
    X(162, drv_t_acc,        1.0f,      "s",       0.05f,   5.0f,   PAR_L) \
    X(163, drv_t_dec,        1.0f,      "s",       0.05f,   5.0f,   PAR_L) \
    /* 10.2 odometry and battery */ \
    X(200, odo_m_per_cnt,    6.35444e-5f,"m",       5.0e-5f, 8.0e-5f,PAR_S) \
    X(201, odo_scale_l,      1.00084f,  "-",       0.95f,   1.05f,  PAR_S) \
    X(202, odo_scale_r,      0.99916f,  "-",       0.95f,   1.05f,  PAR_S) \
    X(203, odo_wheelbase,    0.21926f,  "m",       0.15f,   0.35f,  PAR_S) \
    X(204, odo_backlash_l,   0.0f,      "counts",  0.0f,    200.0f, PAR_S) \
    X(205, odo_backlash_r,   0.0f,      "counts",  0.0f,    200.0f, PAR_S) \
    X(206, enc_mt_zero_s,    0.1f,      "s",       0.02f,   1.0f,   PAR_L) \
    X(207, odo_crab,         ODO_CRAB,  "rad",     -0.05f,  0.05f,  PAR_S) /* D-109: course over ground minus heading, [VERIFY] */ \
    X(300, bat_ratio,        5.7f,      "-",       4.0f,    8.0f,   PAR_S) \
    X(301, bat_tau,          0.2f,      "s",       0.05f,   5.0f,   PAR_L) \
    X(302, bat_warn_v,       10.5f,     "V",       9.5f,    12.0f,  PAR_L) \
    X(303, bat_cut_v,        10.0f,     "V",       9.5f,    11.5f,  PAR_L) \
    /* 10.2 imu */ \
    X(400, imu_tc1,          0.0f,      "rad/s/K", -1.0e-3f, 1.0e-3f, PAR_S) \
    X(401, imu_tc2,          0.0f,      "rad/s/K2",-1.0e-4f, 1.0e-4f, PAR_S) \
    X(402, imu_gz_scale,     0.9907f,   "-",       0.95f,   1.05f,  PAR_S) \
    X(403, imu_timeout,      0.020f,    "s",       0.005f,  0.2f,   PAR_L) \
    X(404, imu_extrap_max,   0.002f,    "s",       0.0f,    0.005f, PAR_L) \
    X(405, imu_jump_max,     1.745f,    "rad/s",   0.1f,    10.0f,  PAR_L) \
    X(406, imu_spi_div,      16.0f,     "-",       2.0f,    256.0f, PAR_L) \
    /* 10.2 attitude filter */ \
    X(410, att_tau,          1.0f,      "s",       0.1f,    10.0f,  PAR_L) \
    X(411, att_acc_gate,     0.1f,      "g",       0.02f,   0.5f,   PAR_L) \
    /* 10.3 estimator */ \
    X(500, ekf_kd,           1.0e-4f,   "m",       1.0e-6f, 1.0e-2f,PAR_L) \
    X(501, ekf_slip_infl,    100.0f,    "-",       1.0f,    1.0e4f, PAR_L) \
    X(502, ekf_slip_thr,     0.15f,     "rad/s",   0.02f,   1.0f,   PAR_L) \
    X(503, ekf_gyro_nd,      2.6e-4f,   "rad/s/rtHz", 1.0e-6f, 1.0e-2f, PAR_L) \
    X(504, ekf_gyro_sf,      0.003f,    "-",       0.0f,    0.05f,  PAR_L) \
    X(505, ekf_q_bg,         1.0e-10f,  "(rad/s)2/s", 1.0e-14f, 1.0e-6f, PAR_L) \
    X(506, ekf_q_s,          1.0e-9f,   "1/s",     0.0f,    1.0e-5f,PAR_L) \
    X(507, ekf_q_th_enc,     1.0e-4f,   "rad2/m",  1.0e-6f, 1.0e-2f,PAR_L) \
    X(508, ekf_zupt_floor,   4.6e-5f,   "rad/s",   0.0f,    1.0e-3f,PAR_L) \
    X(509, ekf_zupt_T,       1.0f,      "s",       0.2f,    5.0f,   PAR_L) \
    X(510, ekf_still_s,      0.2f,      "s",       0.05f,   2.0f,   PAR_L) \
    X(511, ekf_gate1,        9.0f,      "-",       1.0f,    100.0f, PAR_L) \
    X(512, ekf_gate2,        9.21f,     "-",       1.0f,    100.0f, PAR_L) \
    X(513, ekf_sig_edge,     0.02f,     "m",       0.005f,  0.2f,   PAR_L) \
    X(514, ekf_sig_post,     0.03f,     "m",       0.005f,  0.3f,   PAR_L) \
    X(515, ekf_edge_skip,    0.25f,     "m",       0.0f,    1.0f,   PAR_L) \
    X(516, ekf_bg_conv,      6.0e-5f,    "rad/s",   1.0e-5f, 1.0e-2f,PAR_L) /* D-100 */ \
    X(517, ekf_p0_xy,        0.01f,     "m",       1.0e-3f, 1.0f,   PAR_S) \
    X(518, ekf_p0_th,        0.0087f,   "rad",     1.0e-3f, 0.5f,   PAR_S) \
    X(519, ekf_p0_bg,        0.087f,    "rad/s",   1.0e-4f, 0.1f,   PAR_S) \
    X(520, ekf_p0_s,         0.005f,    "-",       1.0e-4f, 0.1f,   PAR_S) \
    X(521, ekf_sf_corr,      6.2832f,   "rad",     0.1f,    100.0f, PAR_L) \
    X(522, ekf_slip_T,       0.04f,     "s",       0.02f,   0.5f,   PAR_L) \
    X(523, ekf_bg_drive,     EKF_BG_DRIVE,"rad/s",   -1.0e-2f, 1.0e-2f,PAR_L) /* D-97: extra gyro offset while driving, [VERIFY] */ \
    X(524, ekf_gate_edge,    100.0f,    "-",       1.0f,    1000.0f,PAR_L) /* D-101: NIS gate of edge updates on edging/drop/wall boundaries (10 sigma) */ \
    /* 10.4 sensors (D-70: G1-G4 not fitted, gnd runs on S2) */ \
    X(600, vl_tb_ms,         20.0f,     "ms",      20.0f,   100.0f, PAR_S) \
    X(601, vl_imp_ms,        20.0f,     "ms",      20.0f,   200.0f, PAR_S) \
    X(602, vl_poll_ms,       5.0f,      "ms",      2.0f,    20.0f,  PAR_S) \
    X(603, vl_timeout,       0.2f,      "s",       0.05f,   1.0f,   PAR_L) \
    /* phase 6 ROI zones of F1/F2 (D-6xx proposal): ULD centre SPAD of the 8 x 16 ROI, [VERIFY] on the vehicle */ \
    X(604, vl_zone_l,        167.0f,    "SPAD",    0.0f,    255.0f, PAR_S) \
    X(605, vl_zone_c,        199.0f,    "SPAD",    0.0f,    255.0f, PAR_S) \
    X(606, vl_zone_r,        231.0f,    "SPAD",    0.0f,    255.0f, PAR_S) \
    X(607, vl_off_f1,        0.0f,      "m",       -0.05f,  0.05f,  PAR_L) \
    X(608, vl_off_f2,        0.017f,    "m",       -0.05f,  0.05f,  PAR_L) \
    X(609, vl_off_s2,        0.0f,      "m",       -0.05f,  0.05f,  PAR_L) \
    X(614, gnd_d_drop,       0.03f,     "m",       0.01f,   0.1f,   PAR_L) \
    X(615, gnd_d_up,         0.02f,     "m",       0.01f,   0.1f,   PAR_L) \
    X(616, gnd_sd_grass,     0.008f,    "m",       0.001f,  0.05f,  PAR_L) \
    X(617, gnd_sig_grass,    0.0f,      "kcps",    0.0f,    100.0f, PAR_L) \
    X(618, gnd_sd_n,         5.0f,      "-",       3.0f,    15.0f,  PAR_S) \
    X(619, gnd_n_deb,        2.0f,      "-",       1.0f,    5.0f,   PAR_L) \
    X(620, gnd_interlock_bench, 0.0f,   "bool",    0.0f,    1.0f,   PAR_L) \
    X(621, gnd_ey_max,       0.15f,     "m",       0.05f,   0.5f,   PAR_L) \
    X(622, gnd_edge_d,       0.0f,      "m",       0.0f,    0.6f,   PAR_L) \
    X(630, fwd_x,            0.20f,     "m",       0.0f,    0.4f,   PAR_S) /* [MEASURE] */ \
    X(631, fwd_y,            0.08f,     "m",       0.0f,    0.2f,   PAR_S) /* [MEASURE] */ \
    X(632, fwd_t_lat,        0.10f,     "s",       0.02f,   0.5f,   PAR_L) \
    X(633, fwd_a_brake,      0.5f,      "m/s2",    0.1f,    3.0f,   PAR_L) \
    X(634, fwd_margin,       0.15f,     "m",       0.05f,   0.5f,   PAR_L) \
    X(635, fwd_slow_range,   0.6f,      "m",       0.3f,    2.0f,   PAR_L) /* D-100 */ \
    X(636, fwd_v_slow,       0.25f,     "m/s",     0.05f,   0.45f,  PAR_L) \
    X(637, fwd_reflex_bench, 0.0f,      "bool",    0.0f,    1.0f,   PAR_L) \
    X(638, fwd_zone_ang,     0.118f,    "rad",     0.02f,   0.3f,   PAR_S) /* zone bearing off the boresight, [VERIFY] D-6xx proposal */ \
    X(639, fwd_alias_r,      0.0f,      "m",       0.0f,    0.5f,   PAR_L) /* D-105: valid F1/F2 reading below this with signal < 640 is a wrap: free; 0 = off */ \
    X(640, fwd_alias_sig,    5000.0f,   "kcps",    0.0f,    60000.0f, PAR_L) /* D-105 [MEASURE]: signal of a real target at fwd_alias_r */ \
    X(650, lat_x,            0.0f,      "m",       -0.3f,   0.3f,   PAR_S) \
    X(651, lat_y,            0.215f,    "m",       0.0f,    0.3f,   PAR_S) /* D-95: veh_w/2 + 0.040 (over the wheel), [VERIFY] */ \
    X(652, lat_r_min,        0.05f,     "m",       0.04f,   0.5f,   PAR_L) \
    X(653, lat_r_max,        1.2f,      "m",       0.3f,    3.0f,   PAR_L) \
    X(654, lat_n_min,        50.0f,     "-",       10.0f,   400.0f, PAR_L) \
    X(655, lat_n_max,        400.0f,    "-",       50.0f,   1000.0f,PAR_S) \
    X(656, lat_span_min,     1.0f,      "m",       0.3f,    5.0f,   PAR_L) \
    X(657, lat_rms_max,      0.03f,     "m",       0.005f,  0.1f,   PAR_L) \
    X(658, lat_notch_depth,  0.15f,     "m",       0.05f,   1.0f,   PAR_L) \
    X(659, lat_sig_face_min, 8.7e-4f,   "rad",     0.0f,    0.01f,  PAR_L) \
    X(660, veh_w,            0.35f,     "m",       0.2f,    0.5f,   PAR_S) /* [MEASURE] */ \
    X(661, veh_rear,         0.20f,     "m",       0.05f,   0.4f,   PAR_S) \
    X(670, lat_tilt,         0.5236f,   "rad",     0.0f,    0.7f,   PAR_S) /* D-96: 30 deg, measured 2026-12-02 */ \
    X(671, lat_h,            0.088f,    "m",       0.03f,   0.4f,   PAR_S) /* D-96: measured 2026-12-02 */ \
    X(672, lat_beta,         0.131f,    "rad",     0.05f,   0.25f,  PAR_S) \
    X(674, lat_gnd_mask,     0.5f,      "m",       0.0f,    2.0f,   PAR_L) \
    X(675, lat_en,           0.0f,      "bool",    0.0f,    1.0f,   PAR_S) /* D-93: L1 landmarks and S2 masking (phase 5) */ \
    X(680, lm_x,             0.0f,      "m",       -0.3f,   0.3f,   PAR_S) \
    X(681, lm_y,             0.0f,      "m",       -0.3f,   0.3f,   PAR_S) \
    X(682, lm_h,             0.175f,    "m",       0.05f,   0.5f,   PAR_S) /* D-95: measured 2026-12-02 */ \
    /* 10.5 guidance, evasion and mission */ \
    X(700, nav_wn,           1.5f,      "rad/s",   0.3f,    3.0f,   PAR_L) \
    X(701, nav_zeta,         0.7f,      "-",       0.3f,    1.5f,   PAR_L) \
    X(702, nav_v_min,        0.05f,     "m/s",     0.01f,   0.2f,   PAR_L) \
    X(703, nav_a_acc,        0.3f,      "m/s2",    0.05f,   1.0f,   PAR_L) \
    X(704, nav_a_dec,        0.3f,      "m/s2",    0.05f,   1.0f,   PAR_L) \
    X(705, nav_w_max,        1.0f,      "rad/s",   0.2f,    2.5f,   PAR_L) \
    X(706, nav_final_dist,   0.30f,     "m",       0.1f,    1.0f,   PAR_L) \
    X(707, nav_turn_w,       0.8f,      "rad/s",   0.1f,    2.5f,   PAR_L) \
    X(708, nav_turn_ta,      0.4f,      "s",       0.1f,    2.0f,   PAR_L) \
    X(709, nav_turn_k,       2.0f,      "1/s",     0.0f,    10.0f,  PAR_L) \
    X(710, nav_turn_tol,     0.0035f,   "rad",     0.0005f, 0.05f,  PAR_L) \
    X(750, evd_margin,       0.10f,     "m",       0.0f,    0.5f,   PAR_L) \
    X(751, evd_obs_extra,    0.10f,     "m",       0.0f,    0.5f,   PAR_L) \
    X(752, evd_edge_margin,  0.05f,     "m",       0.0f,    0.3f,   PAR_L) \
    X(753, evd_obs_depth,    0.5f,      "m",       0.1f,    2.0f,   PAR_L) \
    X(754, evd_vy_out,       0.15f,     "m/s",     0.02f,   0.3f,   PAR_L) \
    X(755, evd_vy_back,      0.08f,     "m/s",     0.02f,   0.3f,   PAR_L) \
    X(756, evd_ay,           0.3f,      "m/s2",    0.05f,   1.0f,   PAR_L) \
    X(757, evd_wp_guard,     1.5f,      "m",       0.0f,    5.0f,   PAR_L) \
    X(758, evd_back_m,       0.0f,      "m",       0.0f,    2.0f,   PAR_L) /* back-off before EVADE, [DECIDE] D-6xx proposal; 0 = spec as written */ \
    X(759, evd_en,           0.0f,      "bool",    0.0f,    1.0f,   PAR_S) /* D-93: AUTO_EVADE (phase 6); 0 = wait in OBST_WAIT as phase 3 */ \
    X(760, evd_fly_range,    0.0f,      "m",       0.0f,    1.3f,   PAR_L) /* D-103: > 0: plan the evasion while driving when an obstacle is nearer; no stop, no back-off */ \
    X(761, evd_blk_s,        3.0f,      "s",       0.5f,    30.0f,  PAR_L) /* D-104: EVADE held at v = 0 this long -> OBST_STOP, [DECIDE] */ \
    X(800, msn_init_min_s,   20.0f,     "s",       1.0f,    60.0f,  PAR_L) /* D-100 */ \
    X(801, msn_init_max_s,   60.0f,     "s",       5.0f,    300.0f, PAR_L) /* D-100 */ \
    X(802, msn_preturn_s,    1.0f,      "s",       0.0f,    5.0f,   PAR_L) \
    X(803, msn_obst_wait_s,  3.0f,      "s",       0.0f,    60.0f,  PAR_L) \
    X(804, msn_rec_back_m,   0.10f,     "m",       0.02f,   0.5f,   PAR_L) \
    X(805, msn_rec_bias_m,   0.05f,     "m",       0.0f,    0.2f,   PAR_L) \
    X(806, msn_noref_dist,   30.0f,     "m",       5.0f,    200.0f, PAR_L) \
    X(807, msn_sig_lat_max,  0.30f,     "m",       0.05f,   2.0f,   PAR_L) \
    X(808, msn_v_degraded,   0.30f,     "m/s",     0.05f,   0.45f,  PAR_L) /* D-98: = Jardín v_max, no slow-down */ \
    X(809, msn_man_v_max,    0.40f,     "m/s",     0.05f,   0.6f,   PAR_L) \
    X(810, msn_man_w_max,    1.5f,      "rad/s",   0.2f,    2.5f,   PAR_L) \
    X(811, msn_man_timeout,  0.5f,      "s",       0.2f,    2.0f,   PAR_L) \
    X(812, msn_allow_nosensors, 0.0f,   "bool",    0.0f,    1.0f,   PAR_S) \
    X(813, msn_allow_bench_supply, 0.0f,"bool",    0.0f,    1.0f,   PAR_S) \
    X(814, msn_wp_hold,      10.5f,     "s",       10.0f,   30.0f,  PAR_S) \
    X(815, msn_edge_psi_max, 0.35f,     "rad",     0.05f,   1.0f,   PAR_L) /* D-101: steeper than this at an expected edge trips */ \
    X(816, msn_edge_t_max,   3.0f,      "s",       0.5f,    10.0f,  PAR_L) /* D-101: expected edge held longer than this trips */ \
    X(817, msn_edge_bias_m,  0.20f,     "m",       0.0f,    0.5f,   PAR_L) /* D-101: path shifted away while S2 touches an expected edge */ \
    /* 10.5 communication */ \
    X(900, com_vid,          66.0f,     "-",       1.0f,    254.0f, PAR_S) \
    X(901, com1_mode,        0.0f,      "enum",    0.0f,    1.0f,   PAR_S) /* D-93: 0 text until H11b, then 1 binary */ \
    X(902, tlm_period_ms,    100.0f,    "ms",      50.0f,   1000.0f,PAR_L) \
    X(903, tlm_air_max_ms,   55.0f,     "ms",      20.0f,   90.0f,  PAR_L) \
    X(904, con_deadman_s,    2.0f,      "s",       0.5f,    10.0f,  PAR_L) \
    X(905, wdg_enable,       1.0f,      "bool",    0.0f,    1.0f,   PAR_S)

#endif
