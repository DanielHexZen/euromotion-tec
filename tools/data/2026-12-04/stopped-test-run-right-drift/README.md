# stopped-test-run-right-drift (2026-12-04)

- build: b21df3c fw 0.7 (phase7, 180 parameters)
- started 14:32:18, length 172 s
- port `usb` (usb, 115200 Bd): mode at end bin; HELLO fw 0.7 hash b21df3c course ''

## Link statistics `usb`

```
frames ok 1679 (unknown type or length 0); dropped: crc 1, cobs 0, oversize 0, runt 0, vid 0
per type: ack 2, event 20, hello 1, param_val 22, telem_fast 1471, telem_slow 163
seq: received 1679, lost 0, duplicates 0, resets/reordered 0, frame loss 0.00 % (excluding resets)
```

## `L` dump (parameters, from the console transcripts)

```
 10.972 #define PAR_mot_d_max 1.00000e+00f

 10.974 #define PAR_mot_d_min 0.0f

 10.978 #define PAR_mot_slew_ol 2.00000e+00f

 10.981 #define PAR_whl_kp_v 4.50000e-01f

 10.984 #define PAR_whl_ki_v 8.98000e+00f

 10.987 #define PAR_whl_i_max 3.00000e-01f

 10.990 #define PAR_whl_kp_x 2.00000e+00f

 10.994 #define PAR_whl_v_corr_max 1.00000e-01f

 10.998 #define PAR_whl_tau_m 4.97500e-02f

 11.000 #define PAR_whl_ks_l 5.24000e-02f

 11.004 #define PAR_whl_kv_l 1.36050e+00f

 11.007 #define PAR_whl_ks_r 6.12000e-02f

 11.010 #define PAR_whl_kv_r 1.30770e+00f

 11.013 #define PAR_whl_ksb_l 1.10000e-01f

 11.016 #define PAR_whl_ksb_r 1.35000e-01f

 11.019 #define PAR_whl_v_moving 8.00000e-03f

 11.023 #define PAR_whl_v_stopped 3.00000e-03f

 11.026 #define PAR_whl_v_zero 2.00000e-03f

 11.030 #define PAR_whl_speed_alpha 5.00000e-01f

 11.033 #define PAR_whl_fault_time 6.00000e-01f

 11.037 #define PAR_whl_track_max 4.00000e-02f

 11.040 #define PAR_whl_ff_norm_en 0.0f

 11.043 #define PAR_whl_ff_u_ref 1.20000e+01f

 11.047 #define PAR_drv_pos_tol 2.00000e-03f

 11.050 #define PAR_drv_v_settle 2.00000e-02f

 11.054 #define PAR_drv_settle_timeout 1.00000e+00f

 11.058 #define PAR_drv_k_sync 3.00000e+00f

 11.061 #define PAR_drv_v_max 4.50000e-01f

 11.064 #define PAR_drv_w_max 2.50000e+00f

 11.067 #define PAR_drv_a_max 3.00000e-01f

 11.071 #define PAR_drv_a_stop 5.00000e-01f

 11.074 #define PAR_drv_alpha_max 3.00000e+00f

 11.078 #define PAR_drv_v_whl_max 4.50000e-01f

 11.082 #define PAR_drv_e_ref_max 5.00000e-02f

 11.085 #define PAR_drv_v_nom 3.00000e-01f

 11.089 #define PAR_drv_t_acc 1.00000e+00f

 11.091 #define PAR_drv_t_dec 1.00000e+00f

 11.095 #define PAR_odo_m_per_cnt 6.35444e-05f

 11.098 #define PAR_odo_scale_l 1.00084e+00f

 11.101 #define PAR_odo_scale_r 9.99160e-01f

 11.105 #define PAR_odo_wheelbase 2.19260e-01f

 11.108 #define PAR_odo_backlash_l 0.0f

 11.111 #define PAR_odo_backlash_r 0.0f

 11.114 #define PAR_enc_mt_zero_s 1.00000e-01f

 11.118 #define PAR_odo_crab -8.40000e-03f

 11.121 #define PAR_bat_ratio 5.70000e+00f

 11.124 #define PAR_bat_tau 2.00000e-01f

 11.127 #define PAR_bat_warn_v 1.05000e+01f

 11.130 #define PAR_bat_cut_v 1.00000e+01f

 11.133 #define PAR_imu_tc1 0.0f

 11.135 #define PAR_imu_tc2 0.0f

 11.139 #define PAR_imu_gz_scale 9.90700e-01f

 11.142 #define PAR_imu_timeout 2.00000e-02f

 11.146 #define PAR_imu_extrap_max 2.00000e-03f

 11.149 #define PAR_imu_jump_max 1.74500e+00f

 11.153 #define PAR_imu_spi_div 1.60000e+01f

 11.156 #define PAR_att_tau 1.00000e+00f

 11.159 #define PAR_att_acc_gate 1.00000e-01f

 11.162 #define PAR_ekf_kd 1.00000e-04f

 11.165 #define PAR_ekf_slip_infl 1.00000e+02f

 11.169 #define PAR_ekf_slip_thr 1.50000e-01f

 11.172 #define PAR_ekf_gyro_nd 2.60000e-04f

 11.175 #define PAR_ekf_gyro_sf 3.00000e-03f

 11.179 #define PAR_ekf_q_bg 1.00000e-10f

 11.182 #define PAR_ekf_q_s 1.00000e-09f

 11.185 #define PAR_ekf_q_th_enc 1.00000e-04f

 11.189 #define PAR_ekf_zupt_floor 4.60000e-05f

 11.193 #define PAR_ekf_zupt_T 1.00000e+00f

 11.195 #define PAR_ekf_still_s 2.00000e-01f

 11.200 #define PAR_ekf_gate1 9.00000e+00f

 11.202 #define PAR_ekf_gate2 9.21000e+00f

 11.205 #define PAR_ekf_sig_edge 2.00000e-02f

 11.209 #define PAR_ekf_sig_post 3.00000e-02f

 11.212 #define PAR_ekf_edge_skip 2.50000e-01f

 11.216 #define PAR_ekf_bg_conv 6.00000e-05f

 11.219 #define PAR_ekf_p0_xy 1.00000e-02f

 11.222 #define PAR_ekf_p0_th 8.70000e-03f

 11.225 #define PAR_ekf_p0_bg 8.70000e-02f

 11.228 #define PAR_ekf_p0_s 5.00000e-03f

 11.232 #define PAR_ekf_sf_corr 6.28320e+00f

 11.235 #define PAR_ekf_slip_T 4.00000e-02f

 11.238 #define PAR_ekf_bg_drive -1.31000e-03f

 11.242 #define PAR_ekf_gate_edge 1.00000e+02f

 11.245 #define PAR_vl_tb_ms 2.00000e+01f

 11.248 #define PAR_vl_imp_ms 2.00000e+01f

 11.251 #define PAR_vl_poll_ms 5.00000e+00f

 11.254 #define PAR_vl_timeout 2.00000e-01f

 11.258 #define PAR_vl_zone_l 1.67000e+02f

 11.261 #define PAR_vl_zone_c 1.99000e+02f

 11.264 #define PAR_vl_zone_r 2.31000e+02f

 11.267 #define PAR_vl_off_f1 0.0f

 11.270 #define PAR_vl_off_f2 1.70000e-02f

 11.272 #define PAR_vl_off_s2 0.0f

 11.275 #define PAR_gnd_d_drop 3.00000e-02f

 11.279 #define PAR_gnd_d_up 2.00000e-02f

 11.282 #define PAR_gnd_sd_grass 8.00000e-03f

 11.285 #define PAR_gnd_sig_grass 0.0f

 11.288 #define PAR_gnd_sd_n 5.00000e+00f

 11.291 #define PAR_gnd_n_deb 2.00000e+00f

 11.294 #define PAR_gnd_interlock_bench 0.0f

 11.298 #define PAR_gnd_ey_max 1.50000e-01f

 11.300 #define PAR_gnd_edge_d 0.0f

 11.303 #define PAR_fwd_x 2.00000e-01f

 11.306 #define PAR_fwd_y 8.00000e-02f

 11.309 #define PAR_fwd_t_lat 1.00000e-01f

 11.312 #define PAR_fwd_a_brake 5.00000e-01f

 11.315 #define PAR_fwd_margin 1.50000e-01f

 11.319 #define PAR_fwd_slow_range 6.00000e-01f

 11.323 #define PAR_fwd_v_slow 2.50000e-01f

 11.326 #define PAR_fwd_reflex_bench 0.0f

 11.329 #define PAR_fwd_zone_ang 1.18000e-01f

 11.332 #define PAR_fwd_alias_r 0.0f

 11.335 #define PAR_fwd_alias_sig 5.00000e+03f

 11.338 #define PAR_lat_x 0.0f

 11.340 #define PAR_lat_y 2.15000e-01f

 11.344 #define PAR_lat_r_min 5.00000e-02f

 11.347 #define PAR_lat_r_max 1.20000e+00f

 11.350 #define PAR_lat_n_min 5.00000e+01f

 11.353 #define PAR_lat_n_max 4.00000e+02f

 11.357 #define PAR_lat_span_min 1.00000e+00f

 11.361 #define PAR_lat_rms_max 3.00000e-02f

 11.364 #define PAR_lat_notch_depth 1.50000e-01f

 11.368 #define PAR_lat_sig_face_min 8.70000e-04f

 11.371 #define PAR_veh_w 3.50000e-01f

 11.374 #define PAR_veh_rear 2.00000e-01f

 11.377 #define PAR_lat_tilt 5.23600e-01f

 11.380 #define PAR_lat_h 8.80000e-02f

 11.383 #define PAR_lat_beta 1.31000e-01f

 11.387 #define PAR_lat_gnd_mask 5.00000e-01f

 11.389 #define PAR_lat_en 0.0f

 11.391 #define PAR_lm_x 0.0f

 11.393 #define PAR_lm_y 0.0f

 11.396 #define PAR_lm_h 1.75000e-01f

 11.399 #define PAR_nav_wn 1.50000e+00f

 11.402 #define PAR_nav_zeta 7.00000e-01f

 11.405 #define PAR_nav_v_min 5.00000e-02f

 11.409 #define PAR_nav_a_acc 3.00000e-01f

 11.412 #define PAR_nav_a_dec 3.00000e-01f

 11.415 #define PAR_nav_w_max 1.00000e+00f

 11.419 #define PAR_nav_final_dist 3.00000e-01f

 11.422 #define PAR_nav_turn_w 8.00000e-01f

 11.425 #define PAR_nav_turn_ta 4.00000e-01f

 11.429 #define PAR_nav_turn_k 2.00000e+00f

 11.432 #define PAR_nav_turn_tol 3.50000e-03f

 11.436 #define PAR_evd_margin 1.00000e-01f

 11.440 #define PAR_evd_obs_extra 4.20000e-01f

 11.443 #define PAR_evd_edge_margin 5.00000e-02f

 11.446 #define PAR_evd_obs_depth 3.00000e-01f

 11.451 #define PAR_evd_vy_out 2.00000e-01f

 11.455 #define PAR_evd_vy_back 2.00000e-01f

 11.458 #define PAR_evd_ay 5.00000e-01f

 11.461 #define PAR_evd_wp_guard 1.50000e+00f

 11.463 #define PAR_evd_back_m 0.0f

 11.465 #define PAR_evd_en 1.00000e+00f

 11.469 #define PAR_evd_fly_range 1.20000e+00f

 11.473 #define PAR_evd_blk_s 3.00000e+00f

 11.476 #define PAR_msn_init_min_s 2.00000e+01f

 11.482 #define PAR_msn_init_max_s 6.00000e+01f

 11.483 #define PAR_msn_preturn_s 1.00000e+00f

 11.487 #define PAR_msn_obst_wait_s 3.00000e+00f

 11.491 #define PAR_msn_rec_back_m 1.00000e-01f

 11.494 #define PAR_msn_rec_bias_m 5.00000e-02f

 11.498 #define PAR_msn_noref_dist 3.00000e+01f

 11.502 #define PAR_msn_sig_lat_max 3.00000e-01f

 11.507 #define PAR_msn_v_degraded 3.00000e-01f

 11.508 #define PAR_msn_man_v_max 4.00000e-01f

 11.513 #define PAR_msn_man_w_max 1.50000e+00f

 11.517 #define PAR_msn_man_timeout 5.00000e-01f

 11.520 #define PAR_msn_allow_nosensors 0.0f

 11.523 #define PAR_msn_allow_bench_supply 0.0f

 11.527 #define PAR_msn_wp_hold 1.05000e+01f

 11.531 #define PAR_msn_edge_psi_max 3.50000e-01f

 11.534 #define PAR_msn_edge_t_max 3.00000e+00f

 11.539 #define PAR_msn_edge_bias_m 2.00000e-01f

 11.542 #define PAR_com_vid 6.60000e+01f

 11.547 #define PAR_com1_mode 0.0f

 11.547 #define PAR_tlm_period_ms 1.00000e+02f

 11.552 #define PAR_tlm_air_max_ms 5.50000e+01f

 11.554 #define PAR_con_deadman_s 2.00000e+00f

 11.558 #define PAR_wdg_enable 1.00000e+00f

```

## Parameters changed in this session (params_changed.csv)

| t [s] | port | id | name | old | new | read back | ok |
|---|---|---|---|---|---|---|---|
| 34.1 | usb | 759 | evd_en | 1 | 1 | 1 | yes |
| 38.6 | usb | 759 | evd_en | 1 | 1 | 1 | yes |
| 39.9 | usb | 751 | evd_obs_extra | 0.419999987 | 0.05 | 0.0500000007 | yes |
| 39.9 | usb | 753 | evd_obs_depth | 0.300000012 | 0.2 | 0.200000003 | yes |
| 39.9 | usb | 754 | evd_vy_out |  | 0.2 | 0.200000003 | yes |
| 39.9 | usb | 755 | evd_vy_back | 0.200000003 | 0.2 | 0.200000003 | yes |
| 39.9 | usb | 756 | evd_ay | 0.5 | 0.5 |  | NO |
| 39.9 | usb | 760 | evd_fly_range | 1.20000005 | 0.8 |  | NO |
