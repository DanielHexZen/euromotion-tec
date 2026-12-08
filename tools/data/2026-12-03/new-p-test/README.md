# new-p-test (2026-12-03)

- build: 93a5de3 fw 0.7 (phase7, 179 parameters)
- started 20:54:54, length 233 s
- port `usb` (usb, 115200 Bd): mode at end bin; HELLO fw 0.7 hash 93a5de3 course ''

## Link statistics `usb`

```
frames ok 2173 (unknown type or length 0); dropped: crc 0, cobs 3, oversize 0, runt 0, vid 0
per type: ack 3, event 21, hello 2, telem_fast 1932, telem_slow 215
seq: received 2173, lost 94, duplicates 0, resets/reordered 0, frame loss 4.15 % (excluding resets)
```

## `L` dump (parameters, from the console transcripts)

```
 25.387 #define PAR_mot_d_max 1.00000e+00f

 25.389 #define PAR_mot_d_min 0.0f

 25.392 #define PAR_mot_slew_ol 2.00000e+00f

 25.395 #define PAR_whl_kp_v 4.50000e-01f

 25.398 #define PAR_whl_ki_v 8.98000e+00f

 25.402 #define PAR_whl_i_max 3.00000e-01f

 25.405 #define PAR_whl_kp_x 2.00000e+00f

 25.408 #define PAR_whl_v_corr_max 1.00000e-01f

 25.412 #define PAR_whl_tau_m 4.97500e-02f

 25.415 #define PAR_whl_ks_l 5.24000e-02f

 25.418 #define PAR_whl_kv_l 1.36050e+00f

 25.421 #define PAR_whl_ks_r 6.12000e-02f

 25.424 #define PAR_whl_kv_r 1.30770e+00f

 25.427 #define PAR_whl_ksb_l 1.10000e-01f

 25.430 #define PAR_whl_ksb_r 1.35000e-01f

 25.433 #define PAR_whl_v_moving 8.00000e-03f

 25.437 #define PAR_whl_v_stopped 3.00000e-03f

 25.440 #define PAR_whl_v_zero 2.00000e-03f

 25.444 #define PAR_whl_speed_alpha 5.00000e-01f

 25.447 #define PAR_whl_fault_time 6.00000e-01f

 25.451 #define PAR_whl_track_max 4.00000e-02f

 25.454 #define PAR_whl_ff_norm_en 0.0f

 25.458 #define PAR_whl_ff_u_ref 1.20000e+01f

 25.461 #define PAR_drv_pos_tol 2.00000e-03f

 25.464 #define PAR_drv_v_settle 2.00000e-02f

 25.468 #define PAR_drv_settle_timeout 1.00000e+00f

 25.472 #define PAR_drv_k_sync 3.00000e+00f

 25.475 #define PAR_drv_v_max 4.50000e-01f

 25.478 #define PAR_drv_w_max 2.50000e+00f

 25.482 #define PAR_drv_a_max 3.00000e-01f

 25.485 #define PAR_drv_a_stop 5.00000e-01f

 25.488 #define PAR_drv_alpha_max 3.00000e+00f

 25.492 #define PAR_drv_v_whl_max 4.50000e-01f

 25.496 #define PAR_drv_e_ref_max 5.00000e-02f

 25.499 #define PAR_drv_v_nom 3.00000e-01f

 25.502 #define PAR_drv_t_acc 1.00000e+00f

 25.505 #define PAR_drv_t_dec 1.00000e+00f

 25.509 #define PAR_odo_m_per_cnt 6.35444e-05f

 25.512 #define PAR_odo_scale_l 1.00084e+00f

 25.516 #define PAR_odo_scale_r 9.99160e-01f

 25.519 #define PAR_odo_wheelbase 2.19260e-01f

 25.522 #define PAR_odo_backlash_l 0.0f

 25.525 #define PAR_odo_backlash_r 0.0f

 25.528 #define PAR_enc_mt_zero_s 1.00000e-01f

 25.532 #define PAR_bat_ratio 5.70000e+00f

 25.535 #define PAR_bat_tau 2.00000e-01f

 25.538 #define PAR_bat_warn_v 1.05000e+01f

 25.541 #define PAR_bat_cut_v 1.00000e+01f

 25.544 #define PAR_imu_tc1 0.0f

 25.546 #define PAR_imu_tc2 0.0f

 25.549 #define PAR_imu_gz_scale 9.90700e-01f

 25.553 #define PAR_imu_timeout 2.00000e-02f

 25.557 #define PAR_imu_extrap_max 2.00000e-03f

 25.560 #define PAR_imu_jump_max 1.74500e+00f

 25.563 #define PAR_imu_spi_div 1.60000e+01f

 25.566 #define PAR_att_tau 1.00000e+00f

 25.570 #define PAR_att_acc_gate 1.00000e-01f

 25.573 #define PAR_ekf_kd 1.00000e-04f

 25.576 #define PAR_ekf_slip_infl 1.00000e+02f

 25.580 #define PAR_ekf_slip_thr 1.50000e-01f

 25.583 #define PAR_ekf_gyro_nd 2.60000e-04f

 25.586 #define PAR_ekf_gyro_sf 3.00000e-03f

 25.589 #define PAR_ekf_q_bg 1.00000e-10f

 25.593 #define PAR_ekf_q_s 1.00000e-09f

 25.596 #define PAR_ekf_q_th_enc 1.00000e-04f

 25.600 #define PAR_ekf_zupt_floor 4.60000e-05f

 25.603 #define PAR_ekf_zupt_T 1.00000e+00f

 25.606 #define PAR_ekf_still_s 2.00000e-01f

 25.609 #define PAR_ekf_gate1 9.00000e+00f

 25.613 #define PAR_ekf_gate2 9.21000e+00f

 25.616 #define PAR_ekf_sig_edge 2.00000e-02f

 25.620 #define PAR_ekf_sig_post 3.00000e-02f

 25.623 #define PAR_ekf_edge_skip 2.50000e-01f

 25.627 #define PAR_ekf_bg_conv 6.00000e-05f

 25.630 #define PAR_ekf_p0_xy 1.00000e-02f

 25.633 #define PAR_ekf_p0_th 8.70000e-03f

 25.636 #define PAR_ekf_p0_bg 8.70000e-02f

 25.639 #define PAR_ekf_p0_s 5.00000e-03f

 25.643 #define PAR_ekf_sf_corr 6.28320e+00f

 25.646 #define PAR_ekf_slip_T 4.00000e-02f

 25.649 #define PAR_ekf_bg_drive -1.31000e-03f

 25.653 #define PAR_ekf_gate_edge 1.00000e+02f

 25.656 #define PAR_vl_tb_ms 2.00000e+01f

 25.660 #define PAR_vl_imp_ms 2.00000e+01f

 25.663 #define PAR_vl_poll_ms 5.00000e+00f

 25.666 #define PAR_vl_timeout 2.00000e-01f

 25.669 #define PAR_vl_zone_l 1.67000e+02f

 25.673 #define PAR_vl_zone_c 1.99000e+02f

 25.682 #define PAR_vl_zone_r 2.31000e+02f

 25.682 #define PAR_vl_off_f1 0.0f

 25.683 #define PAR_vl_off_f2 1.70000e-02f

 25.684 #define PAR_vl_off_s2 0.0f

 25.689 #define PAR_gnd_d_drop 3.00000e-02f

 25.690 #define PAR_gnd_d_up 2.00000e-02f

 25.694 #define PAR_gnd_sd_grass 8.00000e-03f

 25.697 #define PAR_gnd_sig_grass 0.0f

 25.700 #define PAR_gnd_sd_n 5.00000e+00f

 25.703 #define PAR_gnd_n_deb 2.00000e+00f

 25.707 #define PAR_gnd_interlock_bench 0.0f

 25.711 #define PAR_gnd_ey_max 1.50000e-01f

 25.713 #define PAR_gnd_edge_d 0.0f

 25.716 #define PAR_fwd_x 2.00000e-01f

 25.718 #define PAR_fwd_y 8.00000e-02f

 25.723 #define PAR_fwd_t_lat 1.00000e-01f

 25.725 #define PAR_fwd_a_brake 5.00000e-01f

 25.729 #define PAR_fwd_margin 1.50000e-01f

 25.732 #define PAR_fwd_slow_range 6.00000e-01f

 25.735 #define PAR_fwd_v_slow 2.50000e-01f

 25.738 #define PAR_fwd_reflex_bench 0.0f

 25.741 #define PAR_fwd_zone_ang 1.18000e-01f

 25.744 #define PAR_fwd_alias_r 0.0f

 25.747 #define PAR_fwd_alias_sig 5.00000e+03f

 25.751 #define PAR_lat_x 0.0f

 25.752 #define PAR_lat_y 2.15000e-01f

 25.755 #define PAR_lat_r_min 5.00000e-02f

 25.759 #define PAR_lat_r_max 1.20000e+00f

 25.762 #define PAR_lat_n_min 5.00000e+01f

 25.765 #define PAR_lat_n_max 4.00000e+02f

 25.769 #define PAR_lat_span_min 1.00000e+00f

 25.772 #define PAR_lat_rms_max 3.00000e-02f

 25.776 #define PAR_lat_notch_depth 1.50000e-01f

 25.780 #define PAR_lat_sig_face_min 8.70000e-04f

 25.782 #define PAR_veh_w 3.50000e-01f

 25.785 #define PAR_veh_rear 2.00000e-01f

 25.789 #define PAR_lat_tilt 5.23600e-01f

 25.791 #define PAR_lat_h 8.80000e-02f

 25.794 #define PAR_lat_beta 1.31000e-01f

 25.798 #define PAR_lat_gnd_mask 5.00000e-01f

 25.800 #define PAR_lat_en 0.0f

 25.802 #define PAR_lm_x 0.0f

 25.804 #define PAR_lm_y 0.0f

 25.807 #define PAR_lm_h 1.75000e-01f

 25.810 #define PAR_nav_wn 1.50000e+00f

 25.813 #define PAR_nav_zeta 7.00000e-01f

 25.816 #define PAR_nav_v_min 5.00000e-02f

 25.819 #define PAR_nav_a_acc 3.00000e-01f

 25.823 #define PAR_nav_a_dec 3.00000e-01f

 25.826 #define PAR_nav_w_max 1.00000e+00f

 25.830 #define PAR_nav_final_dist 3.00000e-01f

 25.833 #define PAR_nav_turn_w 8.00000e-01f

 25.836 #define PAR_nav_turn_ta 4.00000e-01f

 25.839 #define PAR_nav_turn_k 2.00000e+00f

 25.843 #define PAR_nav_turn_tol 3.50000e-03f

 25.847 #define PAR_evd_margin 1.00000e-01f

 25.850 #define PAR_evd_obs_extra 1.00000e-01f

 25.854 #define PAR_evd_edge_margin 5.00000e-02f

 25.857 #define PAR_evd_obs_depth 5.00000e-01f

 25.860 #define PAR_evd_vy_out 1.50000e-01f

 25.864 #define PAR_evd_vy_back 8.00000e-02f

 25.867 #define PAR_evd_ay 3.00000e-01f

 25.870 #define PAR_evd_wp_guard 1.50000e+00f

 25.873 #define PAR_evd_back_m 0.0f

 25.875 #define PAR_evd_en 0.0f

 25.878 #define PAR_evd_fly_range 0.0f

 25.881 #define PAR_evd_blk_s 3.00000e+00f

 25.885 #define PAR_msn_init_min_s 2.00000e+01f

 25.889 #define PAR_msn_init_max_s 6.00000e+01f

 25.893 #define PAR_msn_preturn_s 1.00000e+00f

 25.896 #define PAR_msn_obst_wait_s 3.00000e+00f

 25.900 #define PAR_msn_rec_back_m 1.00000e-01f

 25.903 #define PAR_msn_rec_bias_m 5.00000e-02f

 25.907 #define PAR_msn_noref_dist 3.00000e+01f

 25.911 #define PAR_msn_sig_lat_max 3.00000e-01f

 25.915 #define PAR_msn_v_degraded 3.00000e-01f

 25.918 #define PAR_msn_man_v_max 4.00000e-01f

 25.922 #define PAR_msn_man_w_max 1.50000e+00f

 25.925 #define PAR_msn_man_timeout 5.00000e-01f

 25.929 #define PAR_msn_allow_nosensors 0.0f

 25.933 #define PAR_msn_allow_bench_supply 0.0f

 25.936 #define PAR_msn_wp_hold 1.05000e+01f

 25.940 #define PAR_msn_edge_psi_max 3.50000e-01f

 25.943 #define PAR_msn_edge_t_max 3.00000e+00f

 25.947 #define PAR_msn_edge_bias_m 2.00000e-01f

 25.951 #define PAR_com_vid 6.60000e+01f

 25.953 #define PAR_com1_mode 0.0f

 25.957 #define PAR_tlm_period_ms 1.00000e+02f

 25.960 #define PAR_tlm_air_max_ms 5.50000e+01f

 25.964 #define PAR_con_deadman_s 2.00000e+00f

 25.967 #define PAR_wdg_enable 1.00000e+00f

```
