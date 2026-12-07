> **Raw extraction, not reviewed.** Produced by a subagent from: FIRMWARE_SPEC.md §18.2 D-56 … D-79 (schema: `schema.md`). Statuses and contradictions here are the extractor's reading; the reviewed results are in `../PROBLEM_REGISTER.md` and `../CLAIMS_REVIEW.md`, and claims found wrong are listed in `../CLAIMS_REVIEW.md` §4.

# Register B: FIRMWARE_SPEC.md §18.2 rows D-56..D-79 (lines 2337-2364)

### Phase 2 started before H6 passed (caster slip at leg starts)
- Sources: FIRMWARE_SPEC.md:2337 (D-56); refs D-55, H6
- Phase / date: 1 to 2, 2026-11-20
- Observation: H6 failed only on caster slip at the start of legs (D-55); odometry "good to 20–50 mm on a 2 m square without a caster event".
- Hypotheses:
  - Caster slip at leg starts causes H6 failure [UNTESTED-ASSUMED in this row; evidence referenced to D-55 only]
  - Straight scale, wheel ratio, effective wheelbase are measured and compiled, so gap is not a parameter [UNTESTED-ASSUMED]
- Fix / action: team decision: start phase 2 (IMU/EKF) on the vehicle; gyro seen as independent of casters and observing exactly that error. Fallback: "stop phase 2 on the vehicle until UMBmark and H6 are repeated".
- Verification: none recorded
- Status: OPEN (H6 still not passed)
- Limitations / residuals: remaining H6 gap is mechanical; UMBmark and H6 to be repeated after caster service.
- Contradictions: none within rows (D-72 at 2357 confirms H6 still open).

### H3 `sync_max` above 3 mm on reversal and turn
- Sources: FIRMWARE_SPEC.md:2338 (D-53); H3 (§14.3); commit a17bfac
- Phase / date: 0, 2026-11-17
- Observation: `D-500` `sync_max` 6.1 mm; `W90` 4.3 and 3.1 mm in 2 of 5 runs (limit 3 mm); `W90` L ends 0.04–0.14 mm outside 2 mm. Forward `D300/D1000/D5000` keep `sync_max` 2.3–3.8 mm. On `D-500` old firmware ends R −4.3…−4.6 mm vs new −1.6 mm; both lose about 4 % ground distance on reversal.
- Hypotheses:
  - Caster swivel and wheel slip when wheels start in a new direction (mechanics, not the restructure) [CONFIRMED by team test: with casters aligned backwards ground distance improves about 10 mm]
  - Phase-0 restructure regression [REJECTED: old firmware ends further from target on D-500]
- Fix / action: accepted for phase 0 (waiver); revisit in phase 1 (reverse scale, UMBmark turns) and with heading controller.
- Verification: no baseline exists (old firmware prints no `sync_max`, no `W` command).
- Status: MITIGATED (accepted deviation)
- Limitations / residuals: exceedance remains; no baseline for comparison.
- Contradictions: none.

### Compiler warnings in generated HAL and wrong optimisation levels
- Sources: FIRMWARE_SPEC.md:2339 (D-52); REQ-ARC-04, REQ-NFR-01; commits 8c4a225, a17bfac
- Phase / date: 0, 2026-11-17
- Observation: `stm32f4xx_hal_flash_ex.c` gave three `-Wunused-parameter` warnings (`Banks`) under `-Wextra`. CubeIDE had no optimisation for Debug (`-O0`) and `-Os` for Release; `-O0` builds failed REQ-NFR-01 (tick ISR 2.6 µs, 1.2–1.3 µs after the fix).
- Hypotheses: generated code cannot be hand-edited so warning source is vendor code [CONFIRMED by nature of the file]; wrong build config caused NFR failure [CONFIRMED, tick ISR time after fix 1.2–1.3 µs]
- Fix / action: `-Wno-unused-parameter` for `Drivers` folder in both configs (8c4a225); Debug `-Og`, Release `-O2` (a17bfac).
- Verification: tick ISR measured 1.2–1.3 µs after fix.
- Status: FIXED-VERIFIED
- Limitations / residuals: user code keeps all warnings.
- Contradictions: none.

### USART1 19200 Bd before H11 (process deviation from D-35)
- Sources: FIRMWARE_SPEC.md:2340 (D-51); commit f126577; D-35, H2, H11
- Phase / date: 0, 2026-11-17
- Observation: baud set to 19200 in CubeMX by team before the H11 gate (D-35 says switch only after H11). Radio checks (HELLO, `p`, `I`, `s`, replug) were done at 9600 and must be repeated at 19200; `I` with 5 lines over radio still open in H2.
- Hypotheses: none about cause; team decision
- Fix / action: both HC-12 set `AT+B19200`; fallback: if H11 fails at 19200, `.ioc` back to 9600.
- Verification: "radio link at 19200 tested per team report" (not logged).
- Status: MITIGATED (deviation accepted; H11 pending)
- Limitations / residuals: `I` with 5 lines over radio open in H2; airtimes halve.
- Contradictions: row states "stay at 9600 until H11" as the alternative while the decision is to go to 19200 (deviation from D-35 by design).

### `W<deg>` has no gyro turn mode in `drv` (spec gap)
- Sources: FIRMWARE_SPEC.md:2342 (D-57); §9, §7.9, D-68
- Phase / date: 2, 2026-11 (before 2026-11-20)
- Observation: §9 says "gyro-controlled" but §7.9 has no gyro turn mode.
- Hypotheses: n/a (spec gap)
- Fix / action: encoder turn (`drv_turn_enc`) plus up to 2 correction turns while residual `target − Σdψ` ≥ 1.0° (was 0.5°), 0.3 s ramp (D-68); `#define`s in `app.c` `[DECIDE]`.
- Verification: see D-68, D-66 (W90 over-correction found on vehicle).
- Status: FIXED-UNVERIFIED (workaround; proper gyro turn mode not built)
- Limitations / residuals: alternative "add a gyro turn mode to `drv`" remains.
- Contradictions: none.

### IMU DRDY latch could stop stream (timeout/R1 handling)
- Sources: FIRMWARE_SPEC.md:2344 (D-59); REQ-IMU-06, §11
- Phase / date: 2, 2026-11
- Observation: without a re-kick one lost DRDY edge would stop the sample stream for good; §11 wants R3 only in AUTO (no AUTO mode yet; R3 would stop BENCH moves).
- Hypotheses: lost EXTI edge leaves DRDY latched [UNTESTED-ASSUMED, no log cited]
- Fix / action: timeout from last DRDY capture raises `F_IMU_TIMEOUT` with R1 override; `main` re-kicks one SPI read every `imu_timeout`.
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: R3 once AUTO exists.
- Contradictions: none.

### Console `r` (`enc_zero`) count jump entering EKF
- Sources: FIRMWARE_SPEC.md:2345 (D-60)
- Phase / date: 2, 2026-11
- Observation: count jump would enter prediction as motion.
- Hypotheses: [UNTESTED-ASSUMED] (design reasoning)
- Fix / action: `r` skips one EKF step.
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: none stated.
- Contradictions: none.

### Diverged EKF prediction could reach guidance
- Sources: FIRMWARE_SPEC.md:2348 (D-63)
- Phase / date: 2, 2026-11
- Observation: health check only after update would let a diverged prediction reach guidance for one period.
- Hypotheses: [UNTESTED-ASSUMED]
- Fix / action: health check also after predict: non-finite state or P_xx > 25 m² -> degraded -> `F_EKF`.
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: none.
- Contradictions: none.

### Branch firmware is phase-2 firmware in every build (traceability)
- Sources: FIRMWARE_SPEC.md:2349 (D-64); tag `phase0`
- Phase / date: 2, 2026-11
- Observation: EKF step, `att_init`, IWDG run in every build, also `FEAT_IMU` 0 (encoder-heading mode, `dpsi` = NAN); no `FEAT_EKF` switch.
- Hypotheses: n/a
- Fix / action: accepted; phase-1 calibration runs must use firmware at tag `phase0`/main until H6 passes.
- Verification: none recorded
- Status: MITIGATED (procedural)
- Limitations / residuals: a second switch would add an untested build variant (alternative: add `FEAT_EKF`).
- Contradictions: D-72 (2357) says UMBmark was "repeated with `FEAT_IMU` 0" without stating which firmware build; unclear whether it complied with this rule.

### Gyro bias on real LSM6DS3: every ZUPT failed, EKF heading drifted, W90 over-corrected
- Sources: FIRMWARE_SPEC.md:2351 (D-66); D-57, tests `t_ekf_static`, `t_ekf_sf_q`
- Phase / date: 2, 2026-11-20
- Observation: at rest board reads 5.3 / −4.6 / −2.4 °/s (x/y/z); datasheet zero-rate offset ±10 °/s; 5σ of old initial σ (0.5 °/s). Every ZUPT failed 3σ gate (d² ≈ 22 > 9), bias stayed 0, EKF heading drifted 2.4 °/s, `W90` over-corrected by about 6°.
- Hypotheses: initial σ too small for sensor offset spread [CONFIRMED: with 5 °/s first ZUPT accepted, bias learnt in about 1 s per `t_ekf_static` 2.6 °/s case]; `W` correction summed raw gyro instead of bias-corrected [CONFIRMED by code change]
- Fix / action: `ekf_p0_bg` 0.5 -> 5 °/s; `W` subtracts `x[3]`; `t_ekf_sf_q` pins old σ.
- Verification: host test `t_ekf_static`; vehicle result not stated in this row (but see D-67).
- Status: FIXED-UNVERIFIED (partly superseded by D-67 on vehicle)
- Limitations / residuals: an IMU with small offset works with either value.
- Contradictions: row says bias "learnt in about 1 s" (host test), but D-67 (2352) says on the vehicle the first ZUPT after boot learnt the wrong bias (−5.6 / −6.8 vs raw −2.75 / −2.33 °/s).

### First ZUPT after boot learnt wrong bias; EKF locked out
- Sources: FIRMWARE_SPEC.md:2352 (D-67); `t_ekf_static`; `EKF_ZUPT_REOPEN`
- Phase / date: 2, 2026-11-20
- Observation: first ZUPT after every boot (cold and warm) learnt −5.6 / −6.8 °/s while raw z rate was −2.75 / −2.33 °/s; with σ_bg then at 0.006 °/s every later ZUPT failed the gate.
- Hypotheses: gyro turn-on transient after configure (LSM6DS3 about 70 ms) inside the first 1 s window [UNTESTED-ASSUMED; "Probable cause"]; bias step from temperature (reopen also covers) [UNTESTED-ASSUMED]
- Fix / action: (1) `imu.c` drops all samples of first 0.5 s after `imu_init`; (2) `ekf.c` after `EKF_ZUPT_REOPEN` = 5 rejected ZUPTs clears bias row/column of P and resets σ_bg to `ekf_p0_bg`; counter `n_bg_reopen`.
- Verification: host test `t_ekf_static` (wrong first window, true −2.4 °/s: reopened once, relearnt); D-69 vehicle: "one reopen (D-67), then 44 accepted and 0 rejected".
- Status: FIXED-VERIFIED (vehicle log at D-69)
- Limitations / residuals: cause of wrong first bias only "probable".
- Contradictions: D-66 claims bias learnt in about 1 s once σ=5 °/s; D-67 shows vehicle still failed at boot afterwards.

### `W` correction turns ended without motion; late second jerk
- Sources: FIRMWARE_SPEC.md:2353 (D-68); D-57
- Phase / date: 2, 2026-11-20
- Observation: with 0.5° tolerance almost every `W90` ran both corrections and still ended 0.6° off; each correction used full `drv_t_acc` (about 2 s per correction, seen as late second jerk).
- Hypotheses: drive ends a move at `drv_pos_tol` (2 mm) per wheel = 1.05° at half wheelbase (109.6 mm), so corrections below about 1° produce no real motion [CONFIRMED by arithmetic; no log cited]; full `drv_t_acc` profile for corrections [CONFIRMED by timing observation]
- Fix / action: `TURN_TOL_RAD` 1.0°, `TURN_FIX_T_ACC_S` 0.3 s for corrections; main turn keeps `drv_t_acc`.
- Verification: none recorded in row (team decision).
- Status: FIXED-UNVERIFIED
- Limitations / residuals: corrections between 1.0° and 1.05° still at the drive's limit.
- Contradictions: none.

### Gyro x/y bias corrupted attitude, yaw rate and ZUPT acceptance
- Sources: FIRMWARE_SPEC.md:2354 (D-69); `t_att`, D-67, H7
- Phase / date: 2, 2026-11-20
- Observation: `att.c` integrated raw gyro: x/y bias (5.3 / −4.7 °/s) times `att_tau` gave roll 6.7° / pitch −5.1° on a level floor; yaw projection added −0.55 °/s to yaw rate (learnt `b_g` −3.0 °/s vs raw −2.4) and scaled ω_z by cos 6.7° = 0.993 (0.6° on 90°). With `ekf_zupt_floor` 3.5·10⁻⁵ about 40 % of ZUPTs at rest rejected (σ_bg 0.002 °/s vs real window scatter).
- Hypotheses: unbiased x/y integration [CONFIRMED by numbers]; floor too small vs real scatter [CONFIRMED live: with 2·10⁻⁴ one reopen, then 44 accepted and 0 rejected]
- Fix / action: 0.5 s start-up window also averages gyro x and y; bias subtracted, yaw projection uses corrected y; `ekf_zupt_floor` 2·10⁻⁴ rad/s.
- Verification: `t_att` bias case; live vehicle count 44 accepted / 0 rejected.
- Status: FIXED-VERIFIED (floor value provisional)
- Limitations / residuals: "Provisional until the Allan variance of H7"; z bias stays with EKF.
- Contradictions: row calls floor provisional pending Allan; D-74 (2359) provides `allan.py` for it; CLAUDE.md lists final `ekf_zupt_floor` as still a follow-up from overnight `IMUS` log.

### HC-12 overheating on 3.3 V rail; CH003 no link
- Sources: FIRMWARE_SPEC.md:2356 (D-71); technical reference O-4, D-5
- Phase / date: 2/3, 2026-11-21
- Observation: raising TX power to P8 on AMS1117 3.3 V rail is the O-4 overheating case. Trial on CH003 gave no link although `AT+RX` matched on both modules; loopback (FT232RL, TXD bridged to RXD) passed; CH001 works.
- Hypotheses: AMS1117 overload [UNTESTED-ASSUMED, from technical reference O-4]; CH003 failure cause [OPEN, "not pursued"]
- Fix / action: HC-12 fed from 5 V, both P8 (+20 dBm) on CH001; TXD/RXD/SET stay 3.3 V.
- Verification: CH001 link works on vehicle; loopback test passed.
- Status: MITIGATED
- Limitations / residuals: other teams on default CH001 at 19200 Bd could reach the console; CH003 cause unknown.
- Contradictions: none.

### H6 failure: UMBmark measures caster swing; wheel ratio from straight D5000
- Sources: FIRMWARE_SPEC.md:2357 (D-72); D-55, H6, P200
- Phase / date: 1, 2026-11-21
- Observation: UMBmark repeated with `FEAT_IMU` 0 (10 runs): single runs 190–494 mm, type B +3.6° per leg (left), type A +0.5° per corner; H6 failed. Straight `D2000` aligned start drifted 22 mm left (1.3°). 5 × `D5000` middle lateral offset 124, 128, 122, 97 mm left (one outlier 14 mm). Check after change, 3 × `D5000`: 21 and 17 mm left, one run 95 mm right (outlier of about 100 mm to the right, caster event).
- Hypotheses: legs after a turn add caster error booked as type B [CONFIRMED by straight D2000 drifting only 22 mm]; right wheel rolls 0.21 % more per modelled metre [CONFIRMED by 5×D5000 and check 21/17 mm]; `odo_wheelbase` wrong [REJECTED, rotation test D-55]; `odo_m_per_cnt` wrong [OPEN: +18 mm on 5 m at one length only, offset or scale not separable]; outliers are caster events [UNTESTED-ASSUMED]
- Fix / action: scales 1.00189 / 0.99811 -> 1.00084 / 0.99916 (mean kept); `odo_wheelbase` and `odo_m_per_cnt` unchanged.
- Verification: 3 × `D5000` check: 21 mm and 17 mm left, one run 95 mm right.
- Status: MITIGATED (H6 still open)
- Limitations / residuals: all measurements on smooth lecture-room tiles; task runs on outdoor stone tiles, re-check P200 there; caster outliers persist.
- Contradictions: "UMBmark values of D-55" listed as fallback; row says UMBmark invalid for this chassis.

### VL53L1X data-ready EXTI not wired; spec entry error; polled S2/L1
- Sources: FIRMWARE_SPEC.md:2358 (D-73); REQ-VL-02/03, D-5, D-59, OQ-12
- Phase / date: 3, 2026-11-24 (corrected 2026-11-26)
- Observation: `EXTI15_10_IRQHandler` exists and EXTI15_10 enabled, but `HAL_GPIO_EXTI_Callback` not implemented, so PA12/PA15 unused; first version of entry wrongly said the handler was missing. Timestamp uncertainty ±2.5 ms (≈ 0.8 mm at 0.3 m/s) with polling. ULD `SetInterMeasurementInMs` computes in `double` (vendor code).
- Hypotheses: n/a (implementation state)
- Fix / action: poll all sensors; three bus recoveries in 1 s raise `F_VL_BUS2` with R1 until `msn` exists; ULD v3.5.5; `vl_imp_ms` = `vl_tb_ms` = 20 ms kept `[VERIFY]`; ROIs `[DECIDE]`.
- Verification: none recorded
- Status: MITIGATED (polling workaround; EXTI open)
- Limitations / residuals: EXTI callback needs read of data-ready (only for lateral landmark timing); `double` exception to §6.1; `[VERIFY]` values open.
- Contradictions: entry itself records an earlier wrong statement ("was missing"), corrected 2026-11-26.

### H7 noise parameters needed but capture sets unavailable (tooling)
- Sources: FIRMWARE_SPEC.md:2359 (D-74); `tools/allan.py`; OQ-11
- Phase / date: 2, 2026-11-25
- Observation: capture sets 0/1 need `tlm` and `proto` (phase 4); H7 and noise parameters needed now.
- Hypotheses: n/a
- Fix / action: console `IMUS` (USB only, about 2 kB/s) plus `allan.py` producing `ekf_gyro_nd`, `ekf_zupt_floor`, `ekf_q_bg`; refuses below 600 s, > 1 % missing windows, or movement.
- Verification: none recorded in row (H7 log used in D-77/D-78).
- Status: FIXED-UNVERIFIED for final parameter values
- Limitations / residuals: capture set 0 at 833 Hz when `tlm` exists.
- Contradictions: none.

### Phase-3 host modules: spec contradictions and test rig limits
- Sources: FIRMWARE_SPEC.md:2360 (D-75); §7.18.4, §7.18.5, D-15, D-68, D-70, OQ-12; test `t_nav_turn`
- Phase / date: 3, 2026-11-25
- Observation: spec leaves open or contradicts itself (rect10 reference-side width 0.20 m vs `w ≥ 0.25`; TURN preceded by STOP_AT_END; ARC `s` stateless only for sweeps < π; `course_gen.py` not written). `t_nav_turn` asserts 0.35° instead of 0.2° because turns end by 2 s give-up at 0.27–0.30° in host rig.
- Hypotheses: stiction hunting of `whl` at standstill [UNTESTED-ASSUMED, "as D-68"]
- Fix / action: smallest consistent choices (9 items); msn raises no `F_GND_STALE`; `interlock` stays false; nothing wired into `app.c`.
- Verification: host tests only.
- Status: FIXED-UNVERIFIED
- Limitations / residuals: item 9: zero-command hold in `drv` VEL or relaxed REQ-NAV-03 after vehicle check; `drv_state_name` has no VEL entry; no timeout if drv never reports DONE in RECOVER/FINAL.
- Contradictions: none.

### IMU corrupted gyro reads (glitch spikes)
- Sources: FIRMWARE_SPEC.md:2362 (D-77); P405 `imu_jump_max`; `t_imu_yaw`; H7
- Phase / date: 2, 2026-11-25
- Observation: H7 standstill log: 31 y and 16 z samples in 1524 s (0 on x) with about +17 000 LSB (+300 °/s) on one axis, one sample each; each z event added about +0.35° to yaw integral and spoiled one ZUPT window. Only axes with a negative rest value hit.
- Hypotheses: corrupted SPI reads, not motion [CONFIRMED by physical argument, vehicle cannot change rate by 100 °/s in 1.2 ms]; SPI clock /16 too fast [OPEN: "cause is still open"; team kept /16, short direct wires]
- Fix / action: drop sample if raw differs from last accepted by more than `imu_jump_max` (P405, 100 °/s) on any axis; after 3 rejections in a row accept as new reference; `imu_glitch_reject` in `imu_yaw.c`; `IMU` shows `glitch`.
- Verification: `t_imu_yaw` host test.
- Status: MITIGATED (root cause open)
- Limitations / residuals: cause open; SPI clock unchanged.
- Contradictions: fallback "`imu_jump_max` = 10 (filter effectively off)": a 10 °/s limit would make the filter tighter, not off (unclear/likely typo). Log length 1524 s here vs 2226 s H7 log in D-78 (2363): different spans of same H7 log or different logs, unclear.

### DRDY rate 820.85 Hz vs nominal 833 Hz (H7 rate criterion)
- Sources: FIRMWARE_SPEC.md:2363 (D-78); REQ-IMU-01, H7
- Phase / date: 2, 2026-11-25
- Observation: measured 820.85 Hz (−1.46 % vs 833 Hz) from board sample counter and TIM2 over 2226 s; H7 criterion was ±0.1 %.
- Hypotheses: property of LSM6DS3 internal oscillator [UNTESTED-ASSUMED, no second reference clock used]
- Fix / action: accepted; criterion changed to rate stable over log, no gaps, deviation documented.
- Verification: H7 standstill log; integration uses TIM2 timestamps so no effect; yaw ring 32 samples = 39 ms at 821 Hz and `imu_timeout` 20 ms still fit.
- Status: MITIGATED (accepted deviation; gate criterion relaxed)
- Limitations / residuals: ±0.1 % would need external IMU clock.
- Contradictions: D-74 (2359) states τ₀ = 20 ms and 833 Hz as the nominal; fine. Compare log length with D-77 (1524 s vs 2226 s).
