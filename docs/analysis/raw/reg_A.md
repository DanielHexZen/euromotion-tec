> **Raw extraction, not reviewed.** Produced by a subagent from: FIRMWARE_SPEC.md §18.1 and §18.2 D-1 … D-55 (schema: `schema.md`). Statuses and contradictions here are the extractor's reading; the reviewed results are in `../PROBLEM_REGISTER.md` and `../CLAIMS_REVIEW.md`, and claims found wrong are listed in `../CLAIMS_REVIEW.md` §4.

# Register A: docs/FIRMWARE_SPEC.md §18.1 (2267-2278) and §18.2 D-1..D-55 (2286-2336)
Line rule: D-n is on line 2285+n for n<=49 (D-54 = 2335, D-55 = 2336). All paths are docs/FIRMWARE_SPEC.md.

### IMU part unobtainable, LSM6DSV replaced by LSM6DS3 (noise, ODR, WHO_AM_I)
- Sources: FIRMWARE_SPEC.md:2327 (D-42), :2295 (D-10), :2267 (OQ-1), :2315 (D-30)
- Phase / date: phase 2; 2026-11-11 (variant confirmed), OQ-1 closed 2026-11-20
- Observation: "the LSM6DSV is not obtainable". LSM6DS3 has no 960 Hz ODR (12.5 ... 833 / 1666 Hz), WHO_AM_I 0x69 (was 0x70). Gyro noise "about 7 against 2.8 mdps/√Hz [VERIFY]".
- Hypotheses:
  - [UNTESTED-ASSUMED] `ekf_gyro_nd` default "is probably optimistic" (datasheet noise ratio, marked [VERIFY]); "the Allan measurement decides".
  - [UNTESTED-ASSUMED] 833 Hz keeps the 1 kHz drain valid; yaw ring 32 samples = 37.2 ms (31 periods) covers one 20 ms period plus 2 ms extrapolation. No measurement cited.
  - [UNTESTED-ASSUMED] LSM6DS3TR-C (WHO_AM_I 0x6A) rejected by the probe; the board is [VERIFY].
- Fix / action: backend `imu_lsm6ds3.h/.c`, ODR 833 Hz, register map rewritten (CTRL1_XL 0x10 ... STATUS_REG 0x1E), probe accepts only 0x69. Alternative 1666 Hz needs ring 64 (31/1666 Hz = 18.6 ms too short) and doubles SPI/DMA load.
- Verification: OQ-1 closed 2026-11-20 "the mounted breakout board reads WHO_AM_I 0x69 over SPI1" (:2267). Noise and heading accuracy "must be re-checked": none recorded in these rows.
- Status: FIXED-VERIFIED (identity); noise/heading accuracy OPEN
- Limitations / residuals: "heading accuracy estimates based on the LSM6DSV must be re-checked"; all `[MEASURE]` defaults unchanged; SPI max 10 MHz [VERIFY].
- Contradictions: D-10 (:2295) names "LSM6DSV default at 960 Hz"; D-30 (:2315) says "960 Hz in version 1.2" and "833 Hz (D-42, 960 Hz in version 1.2)": consistent only as history. OQ-1 (:2267) header says "Needed by phase 2 (week 7)" but spec §18.1 is still listed as open question with a closed note.

### Phase-2 code leftovers (OQ-11)
- Sources: :2277 (OQ-11); PHASE2_IMU_EKF.md named
- Phase / date: phase 2 bench; date unclear
- Observation: (1) capture sets 0/1 deferred (`tlm`, 48 KB buffer); (2) REQ-IMU-07 "q_θ ×100 on saturation" not wired; (3) §14 `t_att` "rejects 0.3 g" contradicts `att_acc_gate` 0.1; (4) `IMU`/`EKF` console commands print one snapshot, "(1 s)" unclear; (5) no roll/pitch mounting-offset parameter (`att` assumes board level); (6) [VERIFY] at first power-up: §7.11.1 register values, `DRDY_PULSE_CFG_G`, CTRL4_C `I2C_disable` (not set), temperature raw/16 + 25 °C, WHO_AM_I 0x69 vs 0x6A, `IMU_AXIS_MAP` identity [MEASURE].
- Hypotheses: none given; (3) "decide gate or test" [OPEN].
- Fix / action: none in these rows (WHO_AM_I resolved separately, :2267).
- Verification: none recorded
- Status: OPEN (items 1-5); item 6 WHO_AM_I part FIXED-VERIFIED
- Limitations / residuals: see items above; owner team, needed by phase 2 bench.
- Contradictions: `t_att` 0.3 g (§14) vs `att_acc_gate` 0.1 (:2277, internal). Item (1) "capture sets 0/1 deferred" vs D-30 (:2315) "capture set `EST` 50 Hz, 41 s" (different sets, unclear).

### Tilted-only lateral sensors cannot see bench faces / posts (OQ-10, D-46)
- Sources: :2276 (OQ-10), :2331 (D-46), :2278 (OQ-12 item 3,4)
- Phase / date: phase 3; before phase 5, date unclear
- Observation: "tilted beam reaches only `D_far` (34–73 cm at the test angles) and at 7 cm sees only legs of benches"; "flush at 7 cm the beam reaches the path only beyond 53 cm".
- Hypotheses:
  - [UNTESTED-ASSUMED] footprint on boundaries within about 15–35 cm with tilt; pitch irrelevant "because the beam axis is the pitch axis".
  - [OPEN] a second horizontal sensor per side (S3/S4) needed; "[DECIDE] after H9b"; superseded by D-70 (one top sensor L1, horizontal, ≈ 45°).
- Fix / action: D-46 tilt `lat_tilt` (test 13° / 15° / 19°, default 19°), range converted to horizontal range and height with roll compensation, ground class log-only. D-70 (not in my range): S1/S2 reduced, L1 added.
- Verification: none recorded (H9b pending)
- Status: FIXED-UNVERIFIED (design); L1 geometry/mode/ROI OPEN (OQ-12 items 3,4, needed before phase 5)
- Limitations / residuals: "L1 geometry for `lat` (45° view: face fit, post notch, reach); L1 distance mode and ROI" open.
- Contradictions: OQ-10 (:2276) still says `[DECIDE]` and "S3/S4" while "Superseded by D-70" in the same row.

### Reduced sensor set: ground interlock, S2 edge observation, path offset, GRASS transition delay (OQ-12)
- Sources: :2278 (OQ-12), :2300 (D-15)
- Phase / date: phase 3, before H12; D-84/D-85 date unclear
- Observation: with D-70 sensor set the left is blind. Found by `t_gnd`: "a height step raises the spread `σ_h`, so every transition passes through `GRASS` for up to `gnd_sd_n` samples. Events into an edge class keep the time of the step, events back to `PATH` come ≈ 100 ms (≈ 3 cm at 0.3 m/s) late and with `from = GRASS`. Applies to G1–G4 as well". Path-line offset: "0.20 m does not hold, see D-85".
- Hypotheses:
  - [CONFIRMED] spread-based classifier causes the GRASS passage (found by test `t_gnd`).
  - [UNTESTED-ASSUMED] σ of S2 edge events = `ekf_sig_edge` placeholder; final values from H9b.
- Fix / action: D-84 ground interlock (S2 `EDGE_UP`/`DROP` on the right, EKF cross-track limit `gnd_ey_max` for the blind left, placeholder [MEASURE]); D-85 observation point footprint centre at `lat_h / tan(lat_tilt)`, parameter 622. Item (5) no fix named.
- Verification: none recorded in these rows
- Status: MITIGATED (1,2 decided); path offset D-15 for S2 OPEN; item 5 OPEN
- Limitations / residuals: "still open: the path-line offset of D-15 for S2"; ≈ 3 cm late events at 0.3 m/s.
- Contradictions: D-15 (:2300) "Path line placed 0.20 m from the reference edge" vs OQ-12 (:2278) "0.20 m does not hold".

### Radio airtime: CAP_DATA frame too large for payload (D-33)
- Sources: :2318 (D-33), :2270 (OQ-4)
- Phase / date: phase 4; date unclear
- Observation: 4 records of 24 B need 4 + 96 = 100 B > 96 B payload (§8.2). On radio "a full frame is 83–91 bytes ≈ 86.5–94.8 ms, and even one 24 B record (≈ 36.5 ms) does not fit the 55 ms window together with `TELEM_FAST`".
- Hypotheses: [CONFIRMED] arithmetic (size computation); no test cited.
- Fix / action: `n_max = floor((96 − 4) / size)`: 3 of 24 B, 5 of 16 B; `CAP_GET` acked, clipped, end frame n = 0; capture download USB only; radio `CAP_GET` gets `ACK` (`ST_STATE`).
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: no capture over radio (reverse option: one record per frame, 2048 records ≈ 3.4 min).
- Contradictions: none

### Radio events do not fit behind TELEM_FAST at 9600 Bd (D-34, D-35, OQ-4, OQ-5)
- Sources: :2319 (D-34), :2320 (D-35), :2270 (OQ-4), :2271 (OQ-5)
- Phase / date: phase 4; decided 2026-11-11
- Observation: one `EVENT` (17.7 ms) + `TELEM_FAST` (40.6 ms) = 58.3 ms > 55 ms (`tlm_air_max_ms`). Old order (ACK, events, telemetry) "cost a telemetry frame for every event". `TELEM_SLOW` 35 bytes, 42 on the wire ≈ 43.8 ms at 9600 Bd; `ACK` + `TELEM_SLOW` = 54.2 ms ≤ 55 ms.
- Hypotheses:
  - [CONFIRMED] arithmetic of airtimes (no measurement).
  - [UNTESTED-ASSUMED] 19200 Bd gives enough range; "the price is range, hence the condition" -> H11 (< 1 % frame loss at ≤ 30 m) not yet run.
  - [OPEN] whether HC-12 over-the-air rates (15 / 58 / 236 kbit/s, ~5 dB per step) are right: "[VERIFY] against the datasheet".
- Fix / action: priority order ACK/PARAM_VAL, TELEM_FAST, TELEM_SLOW every 10th, then EVENTs; per-port queue depth 16, oldest kept, new dropped, counted in `ev_drop` (u8, offset 34); `tlm_air_max_ms` stays 55; radio events wait until H11 verified at 19200 Bd; planned 19200 Bd (AT+B19200, SET low, PC9; not above 38400). Events reach the ground on USB and `EV` log only until then.
- Verification: none recorded (H11 pending)
- Status: MITIGATED (events not on radio at 9600 Bd)
- Limitations / residuals: OQ-4 replace HC-12 with certified module open; OQ-5 whether PC may receive telemetry in graded AUTO open (`tlm_period_ms` = 0 then); firmware vs bench AT step [DECIDE].
- Contradictions: D-34 (:2319) "events leave the radio only at 19200 Bd ... or `tlm_air_max_ms` ≥ 59" vs D-35 (:2320) "`tlm_period_ms`/`tlm_air_max_ms` defaults unchanged" (consistent, but 55 stays). D-35 "9600 Bd ... is what the hardware runs today (phase 0)".

### Console info lines lost on radio (D-28)
- Sources: :2313 (D-28)
- Phase / date: phase 0; verified on the vehicle 2026-11-09
- Observation: `I` output "~230 bytes; the radio TX buffer holds 128, and `com_write` drops a line that does not fit, so only two lines arrived over the radio (REQ-CON-01)".
- Hypotheses: [CONFIRMED] TX buffer 128 B too small for the whole output (observed on vehicle).
- Fix / action: `I` as chunked console job (`CON_JOB_INFO`), `con_info_line()` in `app_cmd.c`, five lines each ≤ 95 characters.
- Verification: "verified on the vehicle 2026-11-09"
- Status: FIXED-VERIFIED
- Limitations / residuals: memory use and hard-fault record not in `I` (printed once in `HELLO`).
- Contradictions: row says "the four lines are ~230 bytes" but lists "five lines, each at most 95 characters" and D-32 (:2317) "fifth of five lines" (unclear whether the fifth line, added by D-32, postdates the 230 B figure).

### Pure modules could not link on host (D-21)
- Sources: :2306 (D-21), REQ-ARC-02, REQ-APP-01
- Phase / date: phase 0; date unclear
- Observation: `par`/`drv`/`con` depended on `com_uart`/`sys_fault.c`; host tests would not link.
- Hypotheses: [UNTESTED-ASSUMED] dependency inversion is sufficient.
- Fix / action: `par_dump_defines(com_port_t)` -> `par_format_define(i, buf, n)`; `par_set_stationary(bool)`; `drv_out_t.fault` instead of `sys_fault_raise()`; `con_poll()` returns parsed command, `app_cmd.c` executes.
- Verification: none recorded in this row
- Status: FIXED-UNVERIFIED (implied by host build, not stated)
- Limitations / residuals: none
- Contradictions: none

### whl integrator clear order feeding stale integrator (D-22)
- Sources: :2307 (D-22)
- Phase / date: phase 0; date unclear
- Observation: spec §7.8 lists the clear last; "the other order feeds one control tick of stale integrator into a stopped wheel".
- Hypotheses: [UNTESTED-ASSUMED] identical to old `Wheel_Control` is the correct behaviour (no test cited).
- Fix / action: integrator cleared before use when command and reference are both zero (deviation from §7.8).
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: spec §7.8 text vs code differs (recorded here).
- Contradictions: none

### PROBE pin conflict (D-23)
- Sources: :2308 (D-23), :2317 (D-32)
- Phase / date: phase 0
- Observation: §5.6 (PC8 high during `S_CTRL`) and §5.2 step 5 (tick-ISR toggle) "cannot drive one pin".
- Hypotheses: [CONFIRMED] logical pin conflict.
- Fix / action: tick-ISR toggle not implemented; tick-ISR time measured with the cycle counter (D-32).
- Verification: none recorded here
- Status: MITIGATED
- Limitations / residuals: reverse is a second probe pin.
- Contradictions: none

### Boot platform mismatch has no fault code (D-25)
- Sources: :2310 (D-25)
- Phase / date: phase 0
- Observation: "the catalogue has no code for 'CubeMX not regenerated'".
- Hypotheses: n/a
- Fix / action: TIM1 ARR ≠ 8999, TIM6 PSC/ARR ≠ 89/999, TIM2 PSC ≠ 89, clock check all raise `F_CLOCK` (R4).
- Verification: none recorded
- Status: MITIGATED (workaround; `F_PLATFORM` option)
- Limitations / residuals: fault code conflates causes.
- Contradictions: none

### Hard-fault record cannot reliably hold PC/LR (D-26, D-19)
- Sources: :2311 (D-26), :2304 (D-19)
- Phase / date: phase 0
- Observation: "the handler's own prologue shifts the exception frame by an unknown amount, so PC/LR cannot be picked reliably from MSP".
- Hypotheses: [UNTESTED-ASSUMED] prologue shift; no test.
- Fix / action: record holds code, MSP and the first 12 stack words raw (RTC backup registers, D-19).
- Verification: none recorded
- Status: MITIGATED
- Limitations / residuals: PC/LR must be recovered offline; naked-asm entry from `EXC_RETURN` is the alternative.
- Contradictions: none

### Calibration firmware absent; phase 1 dependency on teammate (D-27, D-31, D-47)
- Sources: :2312 (D-27), :2316 (D-31), :2332 (D-47)
- Phase / date: phase 0/1; D-47 date unclear
- Observation: `calib.c` was absent when D-27 was written; phase 1 "must not wait for a teammate's files"; pre-spec code kept under `#if 0` until H3 passes.
- Hypotheses: n/a
- Fix / action: phase 1 on vehicle firmware with host tools `straight_scale.py`, `umbmark.py`, `ffit.py` (D-31); calibration firmware then written (`calib.c`, `calib.h`, `CALIB_README.md`, `tools/calib_host.py`, commands `?`,`s`,`r`,`odo`,`C`,`G`,`B`,`K`,`L`, duty clamp 0.6, stall guard) (D-47). Deferred: `whl_tau_m` (needs 50 Hz capture, phase 2), `odo_backlash_l/r` (phase 5; "Real gear backlash is not observable with motor-side encoders"), `whl_ff_u_ref`/`whl_ff_norm_en` (battery divider not wired).
- Verification: D-47 "not yet run on the vehicle"
- Status: FIXED-UNVERIFIED (calib firmware); deferred items OPEN
- Limitations / residuals: `#if 0` blocks to delete after H3; `app_hw_t.adc1` is `void *` until ADC1 exists.
- Contradictions: D-27 (:2312) "`calib.c` was absent when written (now present, D-47)" vs D-31 (:2316) "the calibration firmware was supplied later (D-47)" (consistent). `U`/`A` return `ERR not available`.

### Schedule slip, serial phase rule replaced (D-29)
- Sources: :2314 (D-29)
- Phase / date: 2026-11-10
- Observation: calendar of version 1.0 had 14 Oct 2026 = week 6; on 2026-11-10 "about week 10"; "phase 0 (planned weeks 6–7) is open because of hardware-side items (H3 baseline, Release build)".
- Hypotheses: [CONFIRMED] hardware-side items block phase 0 (stated).
- Fix / action: two-track order (host track ahead, vehicle track gated).
- Verification: none recorded
- Status: MITIGATED
- Limitations / residuals: "A failed gate is still a finding; phase 0 is still not closed".
- Contradictions: CLAUDE.md says phase 0 closed (outside my sources, not quoted here).

### Lost tick race before WFI; H2 without scope (D-32)
- Sources: :2317 (D-32), REQ-EXE-15, REQ-NFR-05
- Phase / date: phase 0; code 2026-11-10
- Observation: "A plain `__WFI()` after `sys_sched_take()` can lose a tick that fired in between and delay its slots by up to 1 ms ... found by review, never observed". Also oscilloscope on PC8 "not always at hand".
- Hypotheses: [UNTESTED-ASSUMED] race exists (review only); [REJECTED?] none.
- Fix / action: `app_loop()` ends with save/mask interrupts, `if (!sys_sched_pending()) { __WFI(); }`, restore; firmware self-measurement of `S_CTRL` period with TIM2 and tick-ISR body with `DWT->CYCCNT`; new API `sys_sched_pending()`, `sys_sched_stats_peek()`, `sys_sched_stats_reset()`.
- Verification: "Implemented in code 2026-11-10, not yet built for the target nor run on the vehicle"
- Status: FIXED-UNVERIFIED
- Limitations / residuals: TIM2, TIM6 and CPU share one oscillator, mean shows lost ticks not oscillator error; ISR time excludes exception entry/exit and HAL dispatch.
- Contradictions: none

### Kick caused heading errors at start (D-18)
- Sources: :2303 (D-18)
- Phase / date: phase 0/1; date unclear
- Observation: "the kick acted per wheel and caused heading errors at start".
- Hypotheses: [UNTESTED-ASSUMED] per-wheel kick as cause.
- Fix / action: kick removed; breakaway feedforward switching.
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: `KICK` params could be re-added.
- Contradictions: none

### Filter findings F-1, F-2: heading drift at standstill (D-36, D-37)
- Sources: :2321 (D-36), :2322 (D-37)
- Phase / date: phase 2 design (MATLAB study, ~2026-11-11)
- Observation: "60 s standing gives 0.45° heading drift with −dt, 0.00° with 0"; σ(`b_g`) after 3 s 0.0035 °/s instead of 0.0043 °/s when timer starts at 0.
- Hypotheses: [CONFIRMED] θ–`b_g` correlation builds up with −dt (MATLAB); [CONFIRMED] first 0.2 s predicted as motion.
- Fix / action: `F(3,4)` = 0 while `still`; `ekf_init` starts standstill time at `ekf_still_s`.
- Verification: MATLAB study numbers; not vehicle.
- Status: FIXED-UNVERIFIED (simulation)
- Limitations / residuals: none stated
- Contradictions: none

### Filter findings F-3, F-6, F-7, F-8: scale-factor noise, correction leak, unbounded Ψ, float accumulation (D-38, D-39, D-40, D-41)
- Sources: :2323 (D-38), :2324 (D-39), :2325 (D-40), :2326 (D-41)
- Phase / date: phase 2 design (MATLAB); date unclear
- Observation: F-3 `(ekf_gyro_sf·Δθ)²` gives 0.027° at 50 Hz and 0.014° at 200 Hz for one 90° turn against a true 0.27°. F-6 back-shift leak 19.9 mm (0 with correction). F-7 ZUPT bias error 1.9·10⁻⁵ rad/s at Ψ = 0, 9.4·10⁻⁵ at 100 rad, 8.7·10⁻³ at 1000 rad (convergence limit `ekf_bg_conv` 3.5·10⁻⁴ rad/s). F-8 "50 × 0.02f = 0.99999958f < 1.0f": ZUPT one step later in float32.
- Hypotheses: all [CONFIRMED] in MATLAB/float analysis.
- Fix / action: `Q_θθ += ekf_gyro_sf²·ekf_sf_corr·|Δθ|`, parameter 521 `ekf_sf_corr` (2π rad, [DECIDE], "a modelling choice, not a measurement"); pose history stores `pose − corr`; Ψ re-based at |Ψ| > 8 rad (design choice); standstill time and ZUPT window in integer microseconds.
- Verification: simulation only
- Status: FIXED-UNVERIFIED
- Limitations / residuals: `ekf_sf_corr` 2π unmeasured; threshold 8 rad arbitrary.
- Contradictions: finding numbers F-4, F-5 not in my range (unclear).

### Slip detector too slow at 50 Hz (D-43)
- Sources: :2328 (D-43)
- Phase / date: phase 2 design; simulation
- Observation: "3 steps at 50 Hz are 60 ms"; of 35 slip events 3 steps at 50 Hz detect 27 (delay ≤ 61 ms, ≤ 9.1 mm), 2 steps detect 33 (≤ 41 ms, ≤ 6.1 mm), 3 steps at 200 Hz detect 35 (15 ms, 3.1 mm). No false episode at any count; no-slip residual 0.055 rad/s at 50 Hz vs 0.142 rad/s at 200 Hz.
- Hypotheses: [CONFIRMED] in MATLAB.
- Fix / action: `ekf_slip_T` = 0.04 s (parameter 522), time-based.
- Verification: simulation; "[VERIFY] on the vehicle in phase 2"
- Status: FIXED-UNVERIFIED
- Limitations / residuals: 2 of 35 events (at 2 steps/50 Hz) still undetected; vehicle verification open.
- Contradictions: none

### Slip inflation vanishes in in-place turn (D-45, F-11)
- Sources: :2330 (D-45)
- Phase / date: phase 2 design (simulation)
- Observation: in-place turn Δs_e ≈ 0, so old form added no variance. Turn at 0.8 rad/s, one wheel without grip for 300 ms, detected after 41 ms: 13.4 mm error; σ added 0.00 mm (old) vs 15.8 mm (new, error/σ = 0.85). Five detected in-place events (30 to 300 ms) error/σ 0.32–0.85. Across main axis error ≤ 0.12 mm vs σ 0.50 mm.
- Hypotheses: [CONFIRMED] mean absolute wheel travel fixes it (simulation).
- Fix / action: `σ²_ds = ekf_kd·(|ds_l| + |ds_r|)/2·ekf_slip_infl` while `slip`.
- Verification: simulation; "[VERIFY] on the vehicle in phase 2"
- Status: FIXED-UNVERIFIED
- Limitations / residuals: "The simulation has no lateral wheel slip; a sideways slide is not covered by this term."
- Contradictions: none

### SIL accuracy limit 5 cm not met (D-44)
- Sources: :2329 (D-44), :2274 (OQ-7), :2273 (OQ-8)
- Phase / date: SIL (phase 3/7 design); date unclear
- Observation: Monte Carlo `course_rect10` (N = 10): waypoint estimate up to 18.0 cm from truth, true error up to 17.6 cm (week-16 goal ≤ 20 cm met, 15 cm missed). 3 of 30 boundary legs produced no edge event.
- Hypotheses:
  - [CONFIRMED] priors too wide: filter σ at first waypoint 89 mm cross-track (start heading 0.5° over 10 m), 60 mm along-track (scale 0.5 %, `ekf_kd`).
  - [CONFIRMED] with start heading 0.1°, scale 0.1 %, `ekf_kd` 1·10⁻⁵ m and a boundary on every leg maximum was 3.3 cm (N = 3).
- Fix / action: limit not changed; depends on start jig (OQ-8), phase-1 scale calibration, measured `ekf_kd`.
- Verification: simulation only
- Status: OPEN
- Limitations / residuals: OQ-8 jig existence open ("world frame is defined by placement accuracy (≈ 1°)"); OQ-7 waypoint accuracy metric unknown.
- Contradictions: N = 10 vs N = 3 runs differ in sample size (noted by source).

### CSS dropped by headless CubeMX (D-48)
- Sources: :2333 (D-48)
- Phase / date: phase 0/2; 2026-11-18 code written
- Observation: "Headless CubeMX drops `RCC.EnbaleCSS`"; without callback an HSE failure "reaches `NMI_Handler` ... halt; no fault record, looks like a hang".
- Hypotheses: [CONFIRMED] headless CubeMX behaviour (stated).
- Fix / action: team ticked CSS in CubeMX GUI before commit `f126577`; `SystemClock_Config` calls `HAL_RCC_EnableCSS()`; `HAL_RCC_CSSCallback` (`F_CSS`) written in `sys_fault.c`.
- Verification: callback "not run"
- Status: FIXED-UNVERIFIED
- Limitations / residuals: bridge off on HSE loss either way; no fault record until the callback is verified.
- Contradictions: row header says "Phase 2" for callback but D-48 sits among phase-0 decisions (unclear).

### IWDG init not generated by CubeMX (D-49)
- Sources: :2334 (D-49), D-64 (referenced, not in range), REQ-EXE-13
- Phase / date: phase 2; 2026-11-18
- Observation: `.ioc` has IWDG (prescaler 32, reload 100), CubeMX generates `MX_IWDG_Init` but not its call.
- Hypotheses: [UNTESTED-ASSUMED] call omission is acceptable because "a started IWDG cannot be stopped".
- Fix / action: `app_init()` starts it last via `sys_wdg_start()`/`sys_wdg_service()`, `wdg_enable` 905.
- Verification: "not run"
- Status: FIXED-UNVERIFIED
- Limitations / residuals: none
- Contradictions: none

### Wheel-count logging at 50 Hz needs capture; identification route (D-54)
- Sources: :2335 (D-54)
- Phase / date: 2026-11-18
- Observation: "50 Hz logging of the wheel counts needs the CAP timer capture (phase 2); K already records at 50 Hz".
- Hypotheses: n/a
- Fix / action: calibration firmware `X<p> [base_pct] [diff_pct]` excitation tests (`S`, `P`, `N`, `L`/`D`), K recorder generalised (both duties, 520 records).
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: vehicle firmware unchanged.
- Contradictions: none

### Caster slip inflates UMBmark corner error; H6 failed (D-55)
- Sources: :2336 (D-55)
- Phase / date: phase 1; 2026-11-19
- Observation: UMBmark (10 valid runs, tiled floor) 3.1–4.4° over-rotation per corner (P203 0.2108–0.2135), falling over the session; 2 × `W360` / 2 × `W-360` give 1.43° per 90° (P203 0.21926). Verification with new values (4 runs): 20–50 mm return error without caster event, about 300 mm with a caster that hung after a turn (before: 115–1000 mm). "The H6 limit (every run < 10 mm) is not met".
- Hypotheses:
  - [CONFIRMED?] caster swing at start of each leg after a turn: wheels slip, invisible to encoders (asserted; evidence = difference between UMBmark and rotation test, 4 verification runs).
  - [CONFIRMED] E_d 0.996 in every subset, matching straight-line ratio 0.9944.
- Fix / action: P203 `odo_wheelbase` 0.21926 from rotation test; scales from UMBmark. Mechanical: caster service, then 10 verification runs to the mm, then H6 again.
- Verification: 4 runs as above; H6 not met.
- Status: MITIGATED (parameter), root cause OPEN (mechanical)
- Limitations / residuals: "no odometry parameter can absorb it"; H6 repeat pending caster service.
- Contradictions: none
