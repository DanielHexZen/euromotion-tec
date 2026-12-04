# auto-test-3 (2026-12-03)

- build: 857f80d fw 0.7 (phase7, 179 parameters)
- started 20:05:55, length 308 s
- port `usb` (usb, 115200 Bd): mode at end bin; HELLO fw 0.7 hash 857f80d course ''

## Link statistics `usb`

```
frames ok 2964 (unknown type or length 0); dropped: crc 0, cobs 2, oversize 0, runt 0, vid 0
per type: ack 7, event 40, hello 2, telem_fast 2623, telem_slow 292
seq: received 2964, lost 0, duplicates 0, resets/reordered 0, frame loss 0.00 % (excluding resets)
```

## `L` dump (parameters, from the console transcripts)

```
 15.001 #define PAR_mot_d_max 1.00000e+00f

 15.004 #define PAR_mot_d_min 0.0f

 15.007 #define PAR_mot_slew_ol 2.00000e+00f

 15.010 #define PAR_whl_kp_v 4.50000e-01f

 15.013 #define PAR_whl_ki_v 8.98000e+00f

 15.016 #define PAR_whl_i_max 3.00000e-01f

 15.019 #define PAR_whl_kp_x 2.00000e+00f

 15.024 #define PAR_whl_v_corr_max 1.00000e-01f

 15.027 #define PAR_whl_tau_m 4.97500e-02f

 15.030 #define PAR_whl_ks_l 5.24000e-02f

 15.033 #define PAR_whl_kv_l 1.36050e+00f

 15.036 #define PAR_whl_ks_r 6.12000e-02f

 15.039 #define PAR_whl_kv_r 1.30770e+00f

 15.042 #define PAR_whl_ksb_l 1.10000e-01f

 15.045 #define PAR_whl_ksb_r 1.35000e-01f

 15.049 #define PAR_whl_v_moving 8.00000e-03f

 15.052 #define PAR_whl_v_stopped 3.00000e-03f

 15.055 #define PAR_whl_v_zero 2.00000e-03f

 15.059 #define PAR_whl_speed_alpha 5.00000e-01f

 15.063 #define PAR_whl_fault_time 6.00000e-01f

 15.067 #define PAR_whl_track_max 4.00000e-02f

 15.069 #define PAR_whl_ff_norm_en 0.0f

 15.073 #define PAR_whl_ff_u_ref 1.20000e+01f

 15.076 #define PAR_drv_pos_tol 2.00000e-03f

 15.080 #define PAR_drv_v_settle 2.00000e-02f

 15.083 #define PAR_drv_settle_timeout 1.00000e+00f

 15.087 #define PAR_drv_k_sync 3.00000e+00f

 15.090 #define PAR_drv_v_max 4.50000e-01f

 15.094 #define PAR_drv_w_max 2.50000e+00f

 15.097 #define PAR_drv_a_max 3.00000e-01f

 15.100 #define PAR_drv_a_stop 5.00000e-01f

 15.103 #define PAR_drv_alpha_max 3.00000e+00f

 15.108 #define PAR_drv_v_whl_max 4.50000e-01f

 15.111 #define PAR_drv_e_ref_max 5.00000e-02f

 15.114 #define PAR_drv_v_nom 3.00000e-01f

 15.117 #define PAR_drv_t_acc 1.00000e+00f

 15.120 #define PAR_drv_t_dec 1.00000e+00f

 15.124 #define PAR_odo_m_per_cnt 6.35444e-05f

 15.127 #define PAR_odo_scale_l 1.00084e+00f

 15.131 #define PAR_odo_scale_r 9.99160e-01f

 15.134 #define PAR_odo_wheelbase 2.19260e-01f

 15.137 #define PAR_odo_backlash_l 0.0f

 15.140 #define PAR_odo_backlash_r 0.0f

 15.143 #define PAR_enc_mt_zero_s 1.00000e-01f

 15.147 #define PAR_bat_ratio 5.70000e+00f

 15.150 #define PAR_bat_tau 2.00000e-01f

 15.153 #define PAR_bat_warn_v 1.05000e+01f

 15.157 #define PAR_bat_cut_v 1.00000e+01f

 15.159 #define PAR_imu_tc1 0.0f

 15.161 #define PAR_imu_tc2 0.0f

 15.164 #define PAR_imu_gz_scale 9.90700e-01f

 15.168 #define PAR_imu_timeout 2.00000e-02f

 15.172 #define PAR_imu_extrap_max 2.00000e-03f

 15.175 #define PAR_imu_jump_max 1.74500e+00f

 15.179 #define PAR_imu_spi_div 1.60000e+01f

 15.182 #define PAR_att_tau 1.00000e+00f

 15.185 #define PAR_att_acc_gate 1.00000e-01f

 15.188 #define PAR_ekf_kd 1.00000e-04f

 15.191 #define PAR_ekf_slip_infl 1.00000e+02f

 15.195 #define PAR_ekf_slip_thr 1.50000e-01f

 15.198 #define PAR_ekf_gyro_nd 2.60000e-04f

 15.201 #define PAR_ekf_gyro_sf 3.00000e-03f

 15.205 #define PAR_ekf_q_bg 1.00000e-10f

 15.208 #define PAR_ekf_q_s 1.00000e-09f

 15.211 #define PAR_ekf_q_th_enc 1.00000e-04f

 15.215 #define PAR_ekf_zupt_floor 4.60000e-05f

 15.218 #define PAR_ekf_zupt_T 1.00000e+00f

 15.222 #define PAR_ekf_still_s 2.00000e-01f

 15.225 #define PAR_ekf_gate1 9.00000e+00f

 15.228 #define PAR_ekf_gate2 9.21000e+00f

 15.232 #define PAR_ekf_sig_edge 2.00000e-02f

 15.235 #define PAR_ekf_sig_post 3.00000e-02f

 15.239 #define PAR_ekf_edge_skip 2.50000e-01f

 15.242 #define PAR_ekf_bg_conv 6.00000e-05f

 15.245 #define PAR_ekf_p0_xy 1.00000e-02f

 15.248 #define PAR_ekf_p0_th 8.70000e-03f

 15.251 #define PAR_ekf_p0_bg 8.70000e-02f

 15.254 #define PAR_ekf_p0_s 5.00000e-03f

 15.258 #define PAR_ekf_sf_corr 6.28320e+00f

 15.261 #define PAR_ekf_slip_T 4.00000e-02f

 15.264 #define PAR_ekf_bg_drive -1.40000e-03f

 15.269 #define PAR_ekf_gate_edge 1.00000e+02f

 15.272 #define PAR_vl_tb_ms 2.00000e+01f

 15.275 #define PAR_vl_imp_ms 2.00000e+01f

 15.278 #define PAR_vl_poll_ms 5.00000e+00f

 15.281 #define PAR_vl_timeout 2.00000e-01f

 15.284 #define PAR_vl_zone_l 1.67000e+02f

 15.288 #define PAR_vl_zone_c 1.99000e+02f

 15.291 #define PAR_vl_zone_r 2.31000e+02f

 15.294 #define PAR_vl_off_f1 0.0f

 15.297 #define PAR_vl_off_f2 1.70000e-02f

 15.299 #define PAR_vl_off_s2 0.0f

 15.303 #define PAR_gnd_d_drop 3.00000e-02f

 15.306 #define PAR_gnd_d_up 2.00000e-02f

 15.310 #define PAR_gnd_sd_grass 8.00000e-03f

 15.313 #define PAR_gnd_sig_grass 0.0f

 15.316 #define PAR_gnd_sd_n 5.00000e+00f

 15.319 #define PAR_gnd_n_deb 2.00000e+00f

 15.323 #define PAR_gnd_interlock_bench 0.0f

 15.326 #define PAR_gnd_ey_max 1.50000e-01f

 15.328 #define PAR_gnd_edge_d 0.0f

 15.332 #define PAR_fwd_x 2.00000e-01f

 15.334 #define PAR_fwd_y 8.00000e-02f

 15.339 #define PAR_fwd_t_lat 1.00000e-01f

 15.340 #define PAR_fwd_a_brake 5.00000e-01f

 15.343 #define PAR_fwd_margin 1.50000e-01f

 15.348 #define PAR_fwd_slow_range 6.00000e-01f

 15.351 #define PAR_fwd_v_slow 2.50000e-01f

 15.353 #define PAR_fwd_reflex_bench 0.0f

 15.357 #define PAR_fwd_zone_ang 1.18000e-01f

 15.361 #define PAR_fwd_alias_r 0.0f

 15.363 #define PAR_fwd_alias_sig 5.00000e+03f

 15.365 #define PAR_lat_x 0.0f

 15.370 #define PAR_lat_y 2.15000e-01f

 15.371 #define PAR_lat_r_min 5.00000e-02f

 15.375 #define PAR_lat_r_max 1.20000e+00f

 15.377 #define PAR_lat_n_min 5.00000e+01f

 15.381 #define PAR_lat_n_max 4.00000e+02f

 15.384 #define PAR_lat_span_min 1.00000e+00f

 15.389 #define PAR_lat_rms_max 3.00000e-02f

 15.391 #define PAR_lat_notch_depth 1.50000e-01f

 15.395 #define PAR_lat_sig_face_min 8.70000e-04f

 15.399 #define PAR_veh_w 3.50000e-01f

 15.401 #define PAR_veh_rear 2.00000e-01f

 15.404 #define PAR_lat_tilt 5.23600e-01f

 15.407 #define PAR_lat_h 8.80000e-02f

 15.410 #define PAR_lat_beta 1.31000e-01f

 15.413 #define PAR_lat_gnd_mask 5.00000e-01f

 15.415 #define PAR_lat_en 0.0f

 15.417 #define PAR_lm_x 0.0f

 15.419 #define PAR_lm_y 0.0f

 15.422 #define PAR_lm_h 1.75000e-01f

 15.425 #define PAR_nav_wn 1.50000e+00f

 15.428 #define PAR_nav_zeta 7.00000e-01f

 15.431 #define PAR_nav_v_min 5.00000e-02f

 15.434 #define PAR_nav_a_acc 3.00000e-01f

 15.438 #define PAR_nav_a_dec 3.00000e-01f

 15.441 #define PAR_nav_w_max 1.00000e+00f

 15.445 #define PAR_nav_final_dist 3.00000e-01f

 15.448 #define PAR_nav_turn_w 8.00000e-01f

 15.451 #define PAR_nav_turn_ta 4.00000e-01f

 15.455 #define PAR_nav_turn_k 2.00000e+00f

 15.459 #define PAR_nav_turn_tol 3.50000e-03f

 15.462 #define PAR_evd_margin 1.00000e-01f

 15.465 #define PAR_evd_obs_extra 1.00000e-01f

 15.469 #define PAR_evd_edge_margin 5.00000e-02f

 15.472 #define PAR_evd_obs_depth 5.00000e-01f

 15.476 #define PAR_evd_vy_out 1.50000e-01f

 15.479 #define PAR_evd_vy_back 8.00000e-02f

 15.482 #define PAR_evd_ay 3.00000e-01f

 15.486 #define PAR_evd_wp_guard 1.50000e+00f

 15.488 #define PAR_evd_back_m 0.0f

 15.490 #define PAR_evd_en 0.0f

 15.493 #define PAR_evd_fly_range 0.0f

 15.496 #define PAR_evd_blk_s 3.00000e+00f

 15.501 #define PAR_msn_init_min_s 2.00000e+01f

 15.504 #define PAR_msn_init_max_s 6.00000e+01f

 15.508 #define PAR_msn_preturn_s 1.00000e+00f

 15.511 #define PAR_msn_obst_wait_s 3.00000e+00f

 15.515 #define PAR_msn_rec_back_m 1.00000e-01f

 15.519 #define PAR_msn_rec_bias_m 5.00000e-02f

 15.523 #define PAR_msn_noref_dist 3.00000e+01f

 15.526 #define PAR_msn_sig_lat_max 3.00000e-01f

 15.530 #define PAR_msn_v_degraded 3.00000e-01f

 15.533 #define PAR_msn_man_v_max 4.00000e-01f

 15.537 #define PAR_msn_man_w_max 1.50000e+00f

 15.541 #define PAR_msn_man_timeout 5.00000e-01f

 15.544 #define PAR_msn_allow_nosensors 0.0f

 15.548 #define PAR_msn_allow_bench_supply 0.0f

 15.551 #define PAR_msn_wp_hold 1.05000e+01f

 15.555 #define PAR_msn_edge_psi_max 3.50000e-01f

 15.559 #define PAR_msn_edge_t_max 3.00000e+00f

 15.562 #define PAR_msn_edge_bias_m 2.00000e-01f

 15.566 #define PAR_com_vid 6.60000e+01f

 15.569 #define PAR_com1_mode 0.0f

 15.572 #define PAR_tlm_period_ms 1.00000e+02f

 15.576 #define PAR_tlm_air_max_ms 5.50000e+01f

 15.579 #define PAR_con_deadman_s 2.00000e+00f

 15.582 #define PAR_wdg_enable 1.00000e+00f

```

## Tape and findings (added 2026-12-03)

- Start from IDLE (pose 0), paused 75 s at x = 9.3 m (84–159 s), continued.
- End of leg 1 (16.45 m): **180 mm right** of the end point; EKF y −2 mm (not observed).
- End of leg 2: **1.19 m right** of the turning point; EKF on the corner point (25.971 / −9.523 m), heading −45.0 ± 0.3° all along leg 2. If all from the 45° corner: about 3.9–4.5° too far (EKF turned 44.3°); the `W` test (gyro scale ≈ 0.3 %) contradicts a scale error of that size, so `imu_gz_scale` stays until leg 2 is taped at 0/4/8 m.
- 1.6 m into leg 2: `AUTO_RECOVER` with S2 right `NOMINAL` (already near the right edge).
- Leg 3 ≈ 13.3 m: S2 right `TOO_CLOSE` at the rubber joint, 3× RECOVER (≈ 14° left each), `F_GND_INTERLOCK` 0x11. D-101 is in `857f80d` but leg 3 had no boundary yet.
- Lateral offsets taped afterwards (path line → right edge, leg 3): grass 2.000 m, rubber joint 2.085 m, bin faces 1.285 m; the joint ends 2 m before the corner.
