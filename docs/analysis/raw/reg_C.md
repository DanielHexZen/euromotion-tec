> **Raw extraction, not reviewed.** Produced by a subagent from: FIRMWARE_SPEC.md §18.2 D-80 … D-109 (schema: `schema.md`). Statuses and contradictions here are the extractor's reading; the reviewed results are in `../PROBLEM_REGISTER.md` and `../CLAIMS_REVIEW.md`, and claims found wrong are listed in `../CLAIMS_REVIEW.md` §4.

# Problem register C: docs/FIRMWARE_SPEC.md §18.2, D-80..D-109 (lines 2365-2394; D-n is on line 2285+n)

### i16 saturation of capture-set-1 `bg` by the H7 gyro bias
- Sources: FIRMWARE_SPEC.md:2365 (D-80 item 3), `t_tlm_cap`
- Phase / date: 4 / 2026-11-26
- Observation: H7 bias of -2.4 °/s (-0.042 rad/s) saturates i16 at 1e-6 (range ±0.033 rad/s).
- Hypotheses: unit too fine for the observed bias [CONFIRMED, arithmetic in source]
- Fix / action: `bg` in 1e-5 rad/s, now ±0.33 rad/s.
- Verification: covered by `t_tlm`, `t_tlm_cap` (per D-80 general line); no vehicle run recorded.
- Status: FIXED-UNVERIFIED (phase 4 not flashed at the time)
- Limitations / residuals: coarser resolution; revert to 1e-6 "if the bias is calibrated out before the EKF".
- Contradictions: none.

### Phase-4 spec gaps on a branch without phase 3 (D-80 items 1,2,4-12; D-88; D-89)
- Sources: :2365 (D-80), :2373 (D-88), :2374 (D-89)
- Phase / date: 4 / 2026-11-26, 2026-11-29
- Observation: §7.22, §7.25, §8 silent or unmeetable on `phase4-telemetry` (no phase 3): `mode`/`state` content, `wp` "none" value, `e_y` outside AUTO, `ambient` unit, meaning of 4 class nibbles under D-70, `h` for non-tilted sensors, `CAPDUMP` not written, text output on BINARY port, radio reply slot, etc.
- Hypotheses: none (these are gap-filling choices, no cause analysis).
- Fix / action: smallest consistent choices; placeholders until merge (mode IDLE 0/BENCH 1/FAULT 4, `GND_UNKNOWN`, fwd 255, capture sets 2/3 `ST_NODEV`); D-88 added phase-3 fields; D-89 added capture sets 2 `NAV`, 3 `VL` (signal and ambient in 1/8 kcps, range saturates 65535 mm, `h` = r·sin(`lat_tilt`+roll) for S2, 0 else), `gs_log.py` writes `cap_nav.csv`, `cap_vl.csv`. Download via `CAP_GET` with `gs_log.py --cmd CAPGET=0,65535`.
- Verification: `t_tlm`, `t_tlm_cap`, `t_link`, `t_con`, `gs_log.py` selftest (compares tables with `msn.h`, `gnd.h`, `sys_fault.h`, `tlm.h`); "H11b" listed as next gate; no vehicle result recorded.
- Status: FIXED-UNVERIFIED (host only; H11b/H11 pending)
- Limitations / residuals: 5 ms guard stays constant; `CAPDUMP` (§9) not written; D-88 said capture sets 2/3 "still open", closed by D-89; `evade` flag 0 until `evd`.
- Contradictions: D-88 (:2373) "Still open from D-80 item 2: capture sets 2 and 3" vs D-89 (:2374) "closes it" (sequential, not a real conflict).

### Corrupted IMU temperature readings (-33 °C, 1279 °C) would step ω_z
- Sources: :2366 (D-81), REQ-IMU-03, `imu_temp_reject` in `imu_yaw.c`, `t_imu_yaw`
- Phase / date: 2 / 2026-11-27 (H7 log of 2026-11-26)
- Observation: H7 log showed corrupted temperature readings -33 °C and 1279 °C, same byte corruption as D-77. With `imu_tc1/tc2` ≠ 0 each would put a step into ω_z.
- Hypotheses: byte corruption on the IMU read [CONFIRMED as symptom, cause see next entry]; die temperature changes < 1 K per 1.2 ms so a larger step is a glitch [UNTESTED-ASSUMED, physical argument only]
- Fix / action: reading outside -40…85 °C replaced by last good; step > 1 K replaced up to 3 times in a row then accepted; counted in `glitch`. `allan.py` drops corrupted readings with same rule, fits ω_z = c0 + c1·ΔT + c2·ΔT² (linear below 5 K span, nothing below 2 K), prints P400/P401 as increments. `imu_tc1/tc2` stay 0 until warm-up log from cold has span ≥ 2 K.
- Verification: `t_imu_yaw`; no vehicle run recorded.
- Status: FIXED-UNVERIFIED (temperature model itself not enabled)
- Limitations / residuals: temperature coefficients not yet fitted (need cold warm-up log).
- Contradictions: none.

### IMU SPI byte corruption persists (0.2 % of samples)
- Sources: :2367 (D-82), refs D-77, D-81; `PHASE2_IMU_EKF.md`
- Phase / date: 2 / 2026-11-27
- Observation: byte corruption on IMU read persists: 0.2 % of samples, temperature and gyro y/z high bytes.
- Hypotheses: SPI clock too fast [OPEN, "the cause is open; SPI clock is the cheapest variable"]; other causes not named.
- Fix / action: P406 `imu_spi_div` (default 16 = 5.6 MHz) runtime SPI1 prescaler (clear SPE, write BR bits with IRQ masked and `s_busy` false; powers of two 2…256 only); split counters on `IMU` line 2 `glitch G/T spi D`. Rule: if T drops to ~0 at /64, keep /64 (burst 86 µs vs 21 µs in 1.2 ms period) and change default.
- Verification: `t_imu_yaw` tests `imu_spi_br_bits`; A/B result not recorded in this range.
- Status: OPEN (diagnostic tool added, cause unresolved; glitch filters D-77/D-81 mitigate)
- Limitations / residuals: filter-only mitigation.
- Contradictions: none.

### Forward reflex unavailable for H10 before `msn` wired
- Sources: :2368 (D-83), :2372 (D-87 item 3), H10, P637 `fwd_reflex_bench`
- Phase / date: 3 / 2026-11-28
- Observation: H10 needs the reflex at 0.1-0.45 m/s on the vehicle but `msn` not wired and MANUAL capped at 0.40 m/s.
- Hypotheses: n/a
- Fix / action: P637 (default 0): in forward BENCH move (mean speed > 10 mm/s) `fwd_reflex()` calls `drv_brake()`, `EV_REFLEX`, prints `REFLEX v= r= d_stop=` / `REFLEX STOP r0= r=`. Moved into `msn` BENCH case by D-87 (`reflex_bench()` in `app.c` removed).
- Verification: none recorded in this range for H10 (open gate per CLAUDE.md).
- Status: FIXED-UNVERIFIED (H10 open)
- Limitations / residuals: default 0 so calibration near walls or with a low sensor seeing the floor not stopped; `F_FWD_STALE` and governor unused until msn runs (then live per D-87).
- Contradictions: none.

### Ground interlock lost with reduced sensor set (no G1-G4, no left sensor)
- Sources: :2369 (D-84), amended by D-101; OQ-12(1), D-70, D-75 item 7
- Phase / date: 3 / 2026-11-28
- Observation: with only S2 (right) one footprint cannot tell NOMINAL from TOO_CLOSE by position; left side has no sensor.
- Hypotheses: EKF cross-track bound can substitute for left side [UNTESTED-ASSUMED at that time; later SIL, see D-98/D-101].
- Fix / action: right side from S2 class (PATH far, GRASS nominal, EDGE_UP/DROP too close); P621 `gnd_ey_max` 0.15 m `[MEASURE]` placeholder on |e_y| of the estimate in AUTO_DRIVE/FINAL/RECOVER; reaction AUTO_RECOVER (3 per segment) then `F_GND_INTERLOCK`.
- Verification: SIL (D-86), later D-98/D-101.
- Status: MITIGATED (placeholder value; later amended)
- Limitations / residuals: estimate σ_perp can reach 9 cm early (D-44); not active in MANUAL/BENCH; on kerb/edging-type reference boundary nominal state puts EDGE_UP in footprint, "needs BND_GRASS-like placement or a later refinement".
- Contradictions: none.

### S2 blind zone vs D-15 path-to-boundary distance
- Sources: :2370 (D-85), :2380 (D-95), :2381 (D-96), :2376 (D-91)
- Phase / date: 3 / 2026-11-28 (updated 2026-11-29, 12-01/02)
- Observation: D-15 puts path line 0.20 m from reference edge, but S2 at `lat_y` 0.175 m with footprint centre 0.261 m out sees the boundary only when path line is `lat_y + D_obs` = 0.436 m from it; at 0.20 m the boundary is in the sensor's blind zone, S2 never sees PATH beside it.
- Hypotheses: observation point = beam-axis footprint centre `lat_h/tan(lat_tilt)` [UNTESTED-ASSUMED; "real transition point comes from H9b"]
- Fix / action: P622 `gnd_edge_d` (0 = beam axis), P650/651; σ = P513 `ekf_sig_edge` 0.02 m placeholder; `course_rect10.c` NOT changed (team decision); SIL uses S2 placement. Placement later: 0.436 (D-85) → 0.50 (D-91, lat_h 0.0865, 15°) → 0.538 (D-95, lat_y 0.215) → 0.367 m (D-96, 30°, lat_h 0.088, D_obs 0.152).
- Verification: SIL only; H9b outstanding.
- Status: MITIGATED (placement still "the team's decision before H12"; H9b open)
- Limitations / residuals: σ and `D_obs` `[MEASURE]`, final from H9b.
- Contradictions: D-85 (:2370) 0.436 m; D-91 (:2376) ≈ 0.50 m; D-95 (:2380) 0.538 m; D-96 (:2381) 0.367 m (successive updates). Also D-95 alternatives column says "keep `lat_y` 0.175 m until `veh_w` is measured" while D-95 adopts 0.215 m.

### SIL: waypoint errors 10-17 cm and interlock trips from grass noise
- Sources: :2371 (D-86), :2383 (D-98), :2386 (D-101)
- Phase / date: 3 / 2026-11-28
- Observation: with SIL world values the estimate and true waypoint errors are 10-17 cm (estimate and truth agree within 1 cm); with grass range noise 70 mm (σ_h 18 mm) the course trips the interlock twice; with 40 mm one of eight seeds trips once (EDGE_UP from quiet window with a low sample).
- Hypotheses: error is unobserved start heading plus along-track scale, outside reach of edge aiding [UNTESTED-ASSUMED from SIL breakdown, source asserts]; grass scatter decides whether the interlock needs a persistence time [OPEN, H9]
- Fix / action: gate criterion: course finished, no AUTO_RECOVER/fault, every true waypoint error < 20 cm; 5/15 cm limits of §14.2 stay `[VERIFY]` (D-44). Landmarks come with phase 5.
- Verification: `test/sim_vehicle.c` seed 12345, with and without box on leg 1 (`make -C test`); all world values are SIL assumptions.
- Status: MITIGATED (SIL gate only; persistence time not added)
- Limitations / residuals: wheel backlash and roll not modelled; 15/5 cm limits not met.
- Contradictions: none.

### Open items after `msn` wired (D-87)
- Sources: :2372 (D-87), CLAUDE.md "Open: ... `F_GND_STALE` for S2"
- Phase / date: 3 / 2026-11-28
- Observation: `F_GND_STALE` for S2 (REQ-GND-04, D-75 item 7) not implemented, so the D-84 interlock is blind with a stale S2; R3 for `F_VL_BUS1/2` in AUTO not implemented (`vl.c` still raises R1); spec disagreement: §9 says console dead-man 2 s for `M`, REQ-MSN-03 says `msn_man_timeout` 0.5 s.
- Hypotheses: stale-S2 stop could trip on invalid grass statuses [UNTESTED-ASSUMED]
- Fix / action: 0.5 s implemented, `M` must be repeated at 2 Hz or faster; F_GND_STALE waits for H9 data.
- Verification: none ("not run on the vehicle yet").
- Status: OPEN (F_GND_STALE, R3 VL bus); MITIGATED (M timeout choice)
- Limitations / residuals: no binary protocol (`DRIVE`) on this branch.
- Contradictions: spec §9 (2 s) vs REQ-MSN-03 (0.5 s) quoted at :2372; D-88 item 6 later adds `DRIVE` → `msn_manual` in `phase4`.

### F2 range offset; `lat_h` too small; S2 saturated by sunlight (first vehicle readings)
- Sources: :2376 (D-91), `6f69484`, H9, H9b
- Phase / date: 3 / 2026-11-29
- Observation: (1) against box at 20/30/40/50 cm F1 read -2/-1/+2/-13 mm, F2 -19/-18/-16/-24 mm (constant F2 deficit ≈ 17 mm). (2) `lat_h` of S2 measured 86-87 mm; old value classified flat floor as DROP. (3) Indoors with sunlight S2 reports status 2 (signal fail, `sig` 176-848 kcps vs ≈ 15 000 for F1/F2) almost continuously; shading from above gives valid ranges.
- Hypotheses: -1 to -2 cm at 50 cm is a reference error [UNTESTED-ASSUMED]; F2 offset is per-unit constant [CONFIRMED by 4 distances]; sunlight (ambient) on S2 [CONFIRMED by hand-shading test]; F1/F2 inside body see no direct light [UNTESTED-ASSUMED].
- Fix / action: per-unit offsets P607 `vl_off_f1`, P608 `vl_off_f2` (0.017 m), P609 `vl_off_s2` added in `vl.c`; `lat_h` default 0.0865 m (beam meets path at 0.323 m, footprint 20.9-65.7 cm, flat slant range 334 mm); mechanical hoods over S2 and L1 clearing ±15.5° around beam axis (emitter cone ≈ ±13.5° + 2°); fallback longer timing budget (600 `vl_tb_ms`). No L1 offset before phase 5.
- Verification: bench only; "H9 outdoors at noon decides".
- Status: FIXED-UNVERIFIED (offsets, `lat_h`); OPEN (sunlight, depends on hoods/H9)
- Limitations / residuals: §7.13.4 table stays as the 7 cm design case; hood spec stricter than REQ-VL-09.
- Contradictions: CLAUDE.md says "S2/L1 hoods" as bench finding D-91; `lat_h` later changed to 0.088 (D-96). Slant range 334 mm (D-91) vs measured 158-162 mm with old parameters in D-96 (see that entry).

### Jardín course leg 4 misread; circuit did not close
- Sources: :2379 (D-94), REQ-MAP-03, `COURSE_SURVEY.md` §3
- Phase / date: 7 / 2026-12-01
- Observation: sheet's leg 4 (32.025 m) was a misread, Google Maps ≈ 37 m; with nominal corners circuit missed start by 4.97 m, with 37.025 m by 0.23 m.
- Hypotheses: misread leg length [CONFIRMED via Maps]; remaining residual from a likely angle error at corner 3→4 / added paving at end of section 3 [UNTESTED-ASSUMED, `[VERIFY]`]
- Fix / action: leg 4 = 36.784 m and corner 3→4 = 89.48° fitted so circuit closes; `map_course()` returns `course_jardin` (`MAP_COURSE`); no waypoints/boundaries/landmarks yet.
- Verification: closure by construction; tape or Maps check of leg 4 and drive log pending.
- Status: MITIGATED (fitted values)
- Limitations / residuals: values `[VERIFY]`.
- Contradictions: none.

### S2/L1 mounting values wrong or mistyped
- Sources: :2380 (D-95)
- Phase / date: 7 / 2026-12-01/02
- Observation: S2 sticks out 40 mm beyond vehicle outer edge above right wheel (first entered as 40 mm inside, corrected by team 2026-12-02); "L1 sits at 17.2 mm" was a typo for height 175 mm.
- Hypotheses: "17.2 mm" as lateral offset [REJECTED, asked back]; typo for height [CONFIRMED by team]
- Fix / action: P651 `lat_y` = `veh_w`/2 + 0.040 = 0.215 m (`[VERIFY]` because `veh_w` (660, 0.35) still `[MEASURE]`); P682 `lm_h` = 0.175 m (was 0.20); `lm_x`, `lm_y` (680, 681) still `[MEASURE]`.
- Verification: none recorded.
- Status: FIXED-UNVERIFIED
- Limitations / residuals: `lat_y` follows `veh_w`; ray stays above bin bottom ≈ 150 mm (F-10).
- Contradictions: see S2 blind zone entry; "keep `lat_y` 0.175 m" listed as the rejected alternative.

### S2 classified the flat path as EDGE_UP after remount (tilt/height)
- Sources: :2381 (D-96), refs D-79, D-91, REQ-VL-10, REQ-LAT-07
- Phase / date: 7 / 2026-12-02
- Observation: vehicle read 158-162 mm slant range with old parameters; expected `lat_h/sin θ` = 176 mm; classified flat path as EDGE_UP (h = 158·sin 15° = 41 mm against h0 86.5 mm).
- Hypotheses: parameters no longer match mounting after remount (S2 88 mm high, 30° depression) [CONFIRMED by numbers]; IMU soft-mount roll ≈ 5° enters θ_eff [OPEN]
- Fix / action: P670 `lat_tilt` = 0.5236 rad (was 0.262), P671 `lat_h` = 0.088 m; `D_obs` = 0.152 m; SIL grass model now height roughness 1.04 cm; `t_gnd`, `t_edge_aid` updated.
- Verification: host tests; `LATCAL` on flat ground to check θ within 1° still open.
- Status: FIXED-UNVERIFIED
- Limitations / residuals: steeper angle shortens slant range (helps against sunlight, H9b).
- Contradictions: D-91 (:2376) predicted flat slant range 334 mm at 15°, 0.0865 m (lat_h/sin15° = 334) while the vehicle read 158-162 mm; D-96 attributes this to remount (different geometry), not an error in D-91.

### Gyro offset while driving (ZUPT-blind)
- Sources: :2382 (D-97), :2393 (D-108), :2394 (D-109), Auto-test2.log
- Phase / date: 7 / 2026-12-02
- Observation: four `D5000` runs on soft mount, EKF cross-track minus taped offset: +5, +47, +117, +78 mm (mean 62 mm); first AUTO run: `nav` held EKF heading within 0.5° each leg but vehicle drifted left by several metres on the 150 s of leg 3. e = 2·0.062/(5·17.7) = 1.4e-3 rad/s (0.08 °/s).
- Hypotheses: extra clockwise rate while driving that ZUPT cannot see [CONFIRMED indirectly: with wheels lifted rate stayed ≤ 0.02 °/s, bench 2026-12-01]; offset may depend on speed and surface [OPEN]; better mount [OPEN, "outcome open"]
- Fix / action: P523 `ekf_bg_drive` = -1.4e-3 rad/s added to `b_g` in prediction, slip residual and `w_meas` while `still` false; host tests build with `-DEKF_BG_DRIVE=0.0f`.
- Verification: `t_ekf_pred` driving/standstill split; vehicle: later runs (D-100, D-108).
- Status: FIXED-VERIFIED partly (refined by D-108, residual drift then 0.005 °/s); see D-108.
- Limitations / residuals: one constant; spread ±50 mm per 5 m stays; aiding remains the way to close a lap. Encoders saw 33° of false turn on leg 1 from slip (alternative: weight encoder heading on straights).
- Contradictions: bench rate ≤ 0.02 °/s with wheels lifted vs 0.08 °/s needed while driving (explained as drive-induced); P523 -1.4e-3 here vs -1.31e-3 in D-108.

### `ekf_bg_drive` over-corrected; leg 1 ended right with y_EKF ≈ 0
- Sources: :2393 (D-108)
- Phase / date: 7 / 2026-12-03
- Observation: every AUTO leg 1 with wheels on the bar ended to the right while EKF held y ≈ 0. `AUTO-8-16m` 8/32 mm at 8/16 m → 7.5e-5 rad/s; `AUTO-8-16m-2` 40/105 mm → 11.7e-5 (plus 0.20° alignment); `auto-run-1` 30 mm at 16.45 m → 6.7e-5; mean 8.6e-5 rad/s (0.005 °/s), spread ±2.7e-5 (±12 mm at 16 m). v = 0.30 m/s.
- Hypotheses: residual rate error ω_d with y = ω_d·s²/(2v) [CONFIRMED by pure-quadratic fit of 8/32 mm]; wheel-size difference [REJECTED: gyro loop means no AUTO heading drift, only steering share]; `auto-test-3` (180 mm, 40e-5) as same type [REJECTED: only run with 75 s pause at 9.3 m, five times the others]
- Fix / action: P523 -1.4e-3 → -1.31e-3 rad/s.
- Verification: planned "leg-1 test at 4/8/12/16 m"; result is D-109 (linear drift, so not a rate error).
- Status: FIXED-UNVERIFIED (3 runs, all to the right)
- Limitations / residuals: three runs only; alternative -1.24e-3 if `auto-test-3` included.
- Contradictions: D-109 (:2394) says "ω_d ≈ 0, D-108 kept" after D-108 – consistent.

### Crab angle: constant direction error on leg 1
- Sources: :2394 (D-109), `new-p-test`, `t_ekf_pred`, `t_nav_line`
- Phase / date: 7 / 2026-12-04
- Observation: AUTO leg 1 after D-108, taped 15/45/70/130 mm right at 2/4/8/16 m, linear in s (0.43/0.64/0.50/0.47°); EKF heading within ±0.3°.
- Hypotheses: rate error [REJECTED: linear in s, ω_d ≈ 0]; floor cross slope [REJECTED/UNTESTED: "no visible cross slope"; reversing leg 1 proposed as test]; glitch filter dropping 0.5° [REJECTED: needs ≈ 140 °/s]; tyre sideslip from left/right asymmetry (duty ≈ 478/450 at same speed) or axle skew to chassis edge [OPEN, not separated]
- Fix / action: P207 `odo_crab` = -8.4e-3 rad (LS slope 8.4 mm/m; right negative), added to φ in EKF position prediction (§7.17.2) and in `nav_follow` before `map_seg_frame`; heading-based checks keep body heading. Without the nav part a steady offset k_ψ·crab/k_y ≈ 2 mm would stay.
- Verification: `t_ekf_pred`, `t_nav_line` (host); "not flashed" per CLAUDE.md; no vehicle result.
- Status: FIXED-UNVERIFIED
- Limitations / residuals: one constant, same sign when reversing; run-to-run spread (30 mm to 180 mm at 16 m) stays; may depend on speed or load.
- Contradictions: none.

### Degraded slow-down stretches leg 3; SIL ZUPT at corner trips `gnd_ey_max`
- Sources: :2383 (D-98)
- Phase / date: 7 / 2026-12-02
- Observation: on leg 3 of Auto-test2 slow-down to 0.20 m/s stretched 34 m to 150 s and the cross-track error with it. In the Jardín SIL the ZUPT at a corner after a long leg re-estimates `b_g` and shifts EKF pose by ≈ 0.2 m; next LINE starts with |e_y| > P621 0.15 m → AUTO_RECOVER and `F_GND_INTERLOCK` (0x11); trips on 5 of 6 seeds at 0.30 m/s and 3 of 6 at 0.20 m/s.
- Hypotheses: heading error grows with time not distance (D-97) [CONFIRMED by Auto-test2 leg 3]; ZUPT bias/pose covariance coupling shifts the pose [UNTESTED-ASSUMED, SIL observation]
- Fix / action: P808 `msn_v_degraded` 0.20 → 0.30 m/s (equal to course `v_max`; flag still raised, no slowdown); `t_msn` sets 0.20. Idea for corner problem: "no bound check in the first metre after a TURN" (not done).
- Verification: none recorded for the 0.30 setting on vehicle; SIL keeps 0.20.
- Status: MITIGATED (slow-down); OPEN (corner ZUPT pose shift/interlock trip; "older than D-98")
- Limitations / residuals: revisit when aiding is on.
- Contradictions: default 0.30 vs SIL/`t_msn` 0.20 ("keep typing P808 after every reset" in alternatives column, :2383).

### Tooling gaps: pose and VL survey data (D-92, D-99)
- Sources: :2377 (D-92), :2384 (D-99)
- Phase / date: 7 / 2026-11-30, 2026-12-02
- Observation: phase-4 telemetry not commissioned and radio loses characters outdoors; boundary/landmark positions missing; `VLS` streams S2 only and without pose; radio transmissions disturb IMU (2026-12-02).
- Hypotheses: radio transmission disturbs IMU [UNTESTED-ASSUMED, "2026-12-02" observation, no evidence recorded]
- Fix / action: `a` prints `POSE t x y th` every 250 ms (`con_print_pose`); third line `VL F1 .. F2 .. L1 .. S2 .. <class>` (`con_print_vl`, ~50 B/period); `tools/track_plot.py`; log over USB; `#` operator-note lines.
- Verification: used on vehicle (D-94/D-100 logs); no formal check.
- Status: FIXED-VERIFIED (functional, used in field logs)
- Limitations / residuals: USB only recommended.
- Contradictions: none.

### AUTO start too early; F1/F2 see the ground
- Sources: :2385 (D-100), part1-and-turn.log, AUTO-8-16m*.log
- Phase / date: 7 / 2026-12-02
- Observation: (1) INIT waited 3 s standstill and σ_bg < 0.02 °/s, one ZUPT after a reset satisfies; run ended 0.88 m right on leg 1 (one accepted ZUPT); runs with ≥ 20 s ended 0.16-0.28 m, aligned with wheels on straight bar 3-10 cm (8 mm/32 mm and 40 mm/105 mm at 8/16 m; 0.004-0.007 °/s residual drift, ≤ 0.2° alignment). (2) F1/F2 see the ground with lower edge of 8×16 ROI at ≈ 0.7 m (valid status at dusk), held governor at 0.25 m/s on every leg.
- Hypotheses: insufficient bias convergence [CONFIRMED by 0.88 m vs 3-10 cm]; ROI sees ground [CONFIRMED, status valid]
- Fix / action: P800 `msn_init_min_s` 20 s, P516 `ekf_bg_conv` 6e-5 rad/s (≈ 20 ZUPTs), P801 `msn_init_max_s` 60 s; standstill clock from last wheel motion; P635 `fwd_slow_range` 0.6 m until sensors tilted up.
- Verification: field runs; `t_msn`, `t_fwd`, `t_fwd_zones` host tests; SIL keeps old INIT.
- Status: FIXED-VERIFIED for INIT (3-10 cm runs); MITIGATED for F1/F2 (sensors not tilted up)
- Limitations / residuals: values typed after every reset ("keep typing them" - not compiled as defaults? source says "New defaults"); sensors to be tilted up.
- Contradictions: "New defaults" (:2385) vs alternatives column "keep typing them" and "typed after every reset" - unclear whether defaults compiled.

### Right drift onto raised rubber joint ends run (interlock trip)
- Sources: :2386 (D-101), AUTO-check-VL.log
- Phase / date: 7 / 2026-12-03
- Observation: right drift brought S2 onto raised rubber joint of leg 3 (from 10.41 m) in every run; EDGE_UP tripped interlock, fault 0x11. In SIL with edge 0.5 m beyond S2 placement and 3° start error, `ekf_gate1` rejected all 4 contacts and vehicle bounced off the edge without learning.
- Hypotheses: drift is heading/crab (see D-97/108/109) [partly CONFIRMED later]; gate too tight for first contact after long unaided drive [CONFIRMED in SIL]
- Fix / action: right TOO_CLOSE on LINE with edging/kerb_drop/step_drop/wall boundary does not trip while heading ≤ P815 `msn_edge_psi_max` 20° towards edge and contact < P816 `msn_edge_t_max` 3 s; P817 `msn_edge_bias_m` 0.20 m left shift (fades over 2 m); right bound at `w_right` + `gnd_ey_max`; own NIS gate P524 `ekf_gate_edge` = 100 (10σ).
- Verification: `t_msn`, `t_ekf_gate` (8σ edge rejected by gate1, taken by edge gate); SIL "rect10 drifting onto a raised edge" and "drifting left, raised edge at the corners": 7 of 7 seeds, no trip, no rejected update. Vehicle: "not flashed" per CLAUDE.md.
- Status: FIXED-UNVERIFIED (host/SIL)
- Limitations / residuals: spurious EDGE_UP (a foot) can pull estimate by up to its innovation; leg-3 split of `course_jardin` open (waits for lateral offsets); angle rule one-sided; heading error unknown to EKF caught only by time limit and reflex.
- Contradictions: CLAUDE.md says leg 3 carries taped boundaries since 2026-12-03 "not flashed yet"; D-101 says split "waits for the lateral offsets" (:2386) - spec text outdated or partial.

### F1/F2 status 4 and 7 treated as unknown, AUTO faults in room
- Sources: :2387 (D-102), `t_fwd`
- Phase / date: 6/7 / 2026-12-03 classroom
- Observation: in short distance mode room walls at 2-5 m give status 7 (wrapped) or 4 (phase out of bounds) with meaningless short range (F1 129 mm st 7, F2 17 mm st 4 with nothing within 1 m); both sensors went stale after `vl_timeout`, `F_FWD_STALE` (0x10) after obstacle stop and back-off.
- Hypotheses: wraparound beyond unambiguous range [CONFIRMED]; longer `vl_timeout` as cure [REJECTED: no valid sample arrives]; long distance mode [REJECTED: slower, ambient-sensitive outdoors]
- Fix / action: `fwd_on_meas` maps 2, 4, 7 to free (∞); 1 and rest stay unknown.
- Verification: `t_fwd` checks 4/7 free, 1 unknown; later classroom evasion runs.
- Status: FIXED-VERIFIED (partly; see D-104/105 side effects)
- Limitations / residuals: after D-102 a free sample sets jump filter previous raw to infinity, so first finite sample after it is never jump-checked (D-104 open point 2).
- Contradictions: none.

### Evasion required stop, wait and back-off (assessment demo)
- Sources: :2388 (D-103), `t_msn` `evade_flying`
- Phase / date: 6 / 2026-12-03
- Observation: stop, wait 3 s and back off 0.8 m before every evasion "is not the behaviour to be assessed".
- Hypotheses: n/a
- Fix / action: P760 `evd_fly_range` (default 0 = D-93 behaviour); with `evd_en` 1 and > 0, plan as soon as an obstacle point is nearer than it, enter EVADE at speed. Geometry: ≈ 0.46 m offset right, ≈ 0.6 m travel to clear a 0.3 m box at 0.25 m/s, `evd_vy_out` 0.15, `evd_ay` 0.3.
- Verification: `t_msn` `evade_flying`; classroom run showed new problems (D-104).
- Status: FIXED-UNVERIFIED on vehicle (host test only, classroom exposed further issues)
- Limitations / residuals: outdoors F1/F2 read ground at ≈ 0.7 m (D-100) and would trigger; indoor use until sensors tilted up; reflex and `front_blocked` stay as safety net.
- Contradictions: none.

### Flying evasion hangs beside the box (phantom readings, endless hold)
- Sources: :2389 (D-104), `tools/data/2026-12-3/test-auto-evade*.log`
- Phase / date: 6 / 2026-12-03 classroom
- Observation: vehicle reached 0.455 m offset beside box and stood with v = 0 and jittering wheels, no fault: F1/F2 read 0.07-0.15 m, st 0 and st 7 alternating, ≈ 2300 kcps (same signal as real box at 1.1 m); `front_blocked` held v at 0, 60° exit (`MSN_EVADE_PSI_MAX`) never reached.
- Hypotheses: short-mode wraparounds of a bright target beyond range (ceiling lamp straight behind the box), partly not flagged st 7 [UNTESTED-ASSUMED; reasoning: real target at 0.1 m would return far more signal]
- Fix / action: P761 `evd_blk_s`: `front_blocked` true without break longer than it → AUTO_OBST_STOP. Chain afterwards: OBST_WAIT, new EVADE after `msn_obst_wait_s`, turn in place to 60°, OBST_STOP, OBST_WAIT while phantom stays.
- Verification: `t_msn` `evade_blocked_timeout` (phantom 0.1 m: v = 0 up to `evd_blk_s`, then OBST_STOP; 20 s: OBST_WAIT).
- Status: MITIGATED (ends the hold, "does not get past a phantom")
- Limitations / residuals: open (1) phantom itself → D-105; (2) jump-filter hole after D-102 (first finite sample after a free one accepted unchecked).
- Contradictions: none.

### Near F1/F2 readings with far-target signal (phantoms)
- Sources: :2390 (D-105), `t_fwd`
- Phase / date: 6 / 2026-12-03 classroom
- Observation: unflagged wraparounds come as st 0 at 0.07-0.15 m with ≈ 2300 kcps (box at 1.1 m gave that); phantom ≈ 2600 kcps.
- Hypotheses: wrap of D-102 type, unflagged [UNTESTED-ASSUMED, inferred from signal level ∝ 1/r²]; minimum range alone or ignoring st 0 below `fwd_margin` [REJECTED: would also drop a bright real target close in]
- Fix / action: P639 `fwd_alias_r` (default 0 = off, suggested 0.2) and P640 `fwd_alias_sig` (5000 kcps, `[MEASURE]`): st 0 nearer than P639 with signal below P640 → free. Procedure: hold box ≈ 0.1 m, read `sig` with `VL`, set 640 about half of that and above ≈ 2600.
- Verification: `t_fwd` (off: 0.10 m/2300 kcps brakes; 639 0.2: free and not stale; 20000 kcps brakes; 0.30 m kept); no vehicle verification recorded.
- Status: FIXED-UNVERIFIED (default off, P640 unmeasured)
- Limitations / residuals: dark, matt or oblique real target nearer than 639 with signal < 640 is not seen (except it would have been seen earlier while approaching, not when entering from the side).
- Contradictions: signal 2300 kcps for box at 1.1 m (D-104/105) vs ≈ 15 000 kcps for F1/F2 in D-91 (:2376) (different target/conditions, unclear).

### EVADE → DRIVE hand-over trips cross-track bound
- Sources: :2391 (D-106), `tools/data/2026-12-3/test-auto-evade4-short-path.log`
- Phase / date: 6 / 2026-12-03 classroom
- Observation: with `evd_vy_back` 0.2 m/s and `evd_ay` 0.5 m/s² `y_off` reached 0 while vehicle still lagged ≈ 0.2 m beside path (heading 46° at stop); DRIVE bound `gnd_ey_max` 0.15 m tripped → RECOVER, back-off 0.1 m, still outside → `F_GND_INTERLOCK`.
- Hypotheses: offset profile faster than nav can follow [CONFIRMED by log]
- Fix / action: EVADE → DRIVE needs `!evd_active` and |e_y − bias| < `gnd_ey_max`/2; no cross-track bound inside EVADE. Classroom set 754 0.2, 755 0.2, 756 0.5, 760 0.8 (751 0.05, 753 0.2) passes a 0.2 m box ≥ 4 cm clear, back on path < 1.3 m after face (kinematic model).
- Verification: `t_msn` `evade_fast_return` (failed before the change); not on vehicle after change (unclear).
- Status: FIXED-UNVERIFIED
- Limitations / residuals: alternatives rejected: larger `gnd_ey_max` (weakens left bound), slower profiles only.
- Contradictions: none.

### Version ambiguity: two builds both reported fw 0.4
- Sources: :2392 (D-107)
- Phase / date: 7 / 2026-12-03
- Observation: `phase7-integration` and `phase4-telemetry` both said 0.4, so a log could not tell them apart without the git hash; gates H11b and edge survey need live view and log in one place.
- Hypotheses: n/a
- Fix / action: `APP_VERSION` "0.7-phase7", `HELLO` fw 0.7 (next flash); `tools/gs_gui.py` (build detection from `HELLO` git hash, parameter panel/log/presets, H11b runner, map tagger, capture tab, gate evaluation H12/H14/H15, G-1…G-26 in `GS_GUI_PLAN.md`).
- Verification: first used on vehicle over USB 2026-12-03 (per CLAUDE.md, logging ok).
- Status: FIXED-UNVERIFIED for version (not flashed per spec text); GUI used
- Limitations / residuals: radio binary mode only on request; H11b still open.
- Contradictions: CLAUDE.md says "phase 7 reports fw 0.7 from the next flash on" - consistent.

### Process deviation: phases switched by parameters, not FEAT_* builds
- Sources: :2378 (D-93)
- Phase / date: 7 / 2026-11-30
- Observation: deviation from CLAUDE.md rule "behind its FEAT_* switch"; binary radio not commissioned (H11b).
- Hypotheses: n/a (design/process)
- Fix / action: P759 `evd_en`, P675 `lat_en` (`FEAT_LAT` removed), P901 `com1_mode` default 0 (radio TEXT) until H11b; all S params, default 0 so phase-3 behaviour after boot.
- Verification: `t_msn` (`evade_off`), `t_lm_aid`, `t_lat_tilt`, `t_link`; SIL with all off and with each on.
- Status: MITIGATED (recorded deviation)
- Limitations / residuals: build switches remain FEAT_IMU, FEAT_VL, FEAT_CAPTURE, FEAT_FWD_ZONES (0); `com1_mode` stays 0 until H11b.
- Contradictions: §8.1 said BINARY from phase 4 vs default 0 here; CLAUDE.md "FEAT_*" rule explicitly deviated.

### Bin faces seen as EDGE_UP by S2; landmark sensor change
- Sources: :2375 (D-90)
- Phase / date: 3/5 / 2026-11-29
- Observation: a bin face beside the vehicle reads EDGE_UP and would trip the D-84 interlock; errors left by SIL (D-86): cross-track and heading.
- Hypotheses: tilted S2 sees a face only within about 0.26 m and then as a ground step [UNTESTED-ASSUMED, geometry]
- Fix / action: landmarks = waste bins only (`LM_FACE`, side = -1); L1 horizontal, perpendicular right is the landmark sensor (P680/681 position `[MEASURE]`, P682 height; P683 `lm_yaw` retired); S2 masked within P674 `lat_gnd_mask` 0.5 m `[MEASURE]` of a landmark window; REQ-LAT-04/05 reduced, REQ-LAT-07 stays with S2.
- Verification: none recorded in this range (`lat_en` 0 by default per D-93).
- Status: FIXED-UNVERIFIED
- Limitations / residuals: L1 distance mode and ROI `[DECIDE]` (OQ-12 (4)); bins must lie within `lat_r_max` and be taller than `lm_h` plus spot radius.
- Contradictions: D-90 `lm_h` "below the bin top"; D-95 sets 0.175 m (consistent).
