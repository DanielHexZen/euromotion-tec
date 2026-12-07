> **Raw extraction, not reviewed.** Produced by a subagent from: PHASE2_IMU_EKF, PHASE3_SENSORS, PHASE4_TELEMETRY, NEXT_TESTS (schema: `schema.md`). Statuses and contradictions here are the extractor's reading; the reviewed results are in `../PROBLEM_REGISTER.md` and `../CLAIMS_REVIEW.md`, and claims found wrong are listed in `../CLAIMS_REVIEW.md` §4.

# Register E: PHASE2_IMU_EKF.md (P2), PHASE3_SENSORS.md (P3), PHASE4_TELEMETRY.md (P4), NEXT_TESTS.md (NT)
Line numbers are file lines (docs/ directory).

### IMU SPI read corruption (spikes, +17 000 LSB single samples)
- Sources: P2:17, P2:19, P2:74; D-77 (glitch filter), D-81 (temperature guard), D-82 (A/B test); logs tools/data/2026-11-25/imus.log, allan.txt; tools/data/2026-11-26/allan.txt
- Phase / date: 2, 2026-11-25 / 11-26
- Observation: 31 y and 16 z windows (0 x) carry one corrupted IMU sample each, about +17 000 LSB (+300 °/s), single axis, single 20 ms window. Each z event adds about +0.35° to the yaw integral and spoils one ZUPT window. With filter: "5 spike windows remain (4 y, 1 z, was 47)"; temperature also shows −33 / 1279 °C.
- Hypotheses: [UNTESTED-ASSUMED] corrupted high bytes on the SPI read (signal integrity or a read race), because only axes with a negative rest value are hit (P2:74 "points to"); [OPEN] SPI clock too fast (SPI prescaler /16, A/B test at /64 pending, D-82); [OPEN] cause "open (D-77)".
- Fix / action: glitch filter D-77 (P405, `IMU` shows `glitch G/T`); temperature guard D-81; planned A/B test P406=16 vs 64 (burst 86 µs vs 21 µs, within 1.2 ms sample period).
- Verification: 40 min standstill 2026-11-26 shows 5 windows left instead of 47; A/B test not run.
- Status: MITIGATED
- Limitations / residuals: byte corruption "persists, cause open"; decision rule: if T rate drops to ~0 at /64 keep /64 as default of P406. 
- Contradictions: P2:7 says the final noise parameters are still a follow-up from an overnight log, while P2:17 says "done 2026-11-26" (see noise item); P2:73 "(DRDY rate) PASS" but see DRDY item.

### DRDY rate 820.85 Hz instead of 833 Hz
- Sources: P2:15, P2:72, P2:74, P2:17; D-78
- Phase / date: 2, 2026-11-25 (again 2026-11-26: 820.87 Hz)
- Observation: DRDY rate 820.85 Hz, −1.46 % against 833 Hz (criterion ±0.1 %); earlier manual timing about 808 samples/s (P2:71).
- Hypotheses: [UNTESTED-ASSUMED] LSM6DS3 internal oscillator tolerance (P2:74); reproducible between two days, so not a capture artefact (P2:17).
- Fix / action: criterion changed: "stable, no gaps, deviation documented" (D-78); integration is timestamp-based.
- Verification: two logs agree (820.85 / 820.87 Hz).
- Status: FIXED-VERIFIED (by accepting the deviation; criterion relaxed)
- Limitations / residuals: none stated.
- Contradictions: P2:5/P2:72 headline criterion "DRDY rate = ODR +/- 0.1 %" is ticked [x] although the measured value is outside it (only passes via D-78).

### ZUPT rejected, gyro bias not learnt after boot (D-66, D-67, D-68, D-69)
- Sources: P2:71; D-66, D-67, D-68, D-69; log tools/data/2026-11-20/phase2_imu.log; commit 2a7f495, 83eb182
- Phase / date: 2, 2026-11-20
- Observation: gyro at rest 5.3 / −4.6 / −2.4 °/s; EKF bias stayed 0 because every ZUPT was rejected. After D-66 first ZUPT learnt −5.6 °/s (cold) / −6.8 °/s (warm reset) against raw −2.75 / −2.33 and locked out; `W90` over-estimated (95.2 of 90) and turned back. After D-67: ZUPT acc 36 rej 27 with σ_bg 0.002 °/s. After D-68: learnt bias −3.0 against raw −2.4. Roll/pitch at rest 6.2° / −5.0° (earlier 6.7° / −5.1°).
- Hypotheses: [CONFIRMED] initial σ_bg too small/ZUPT gating (fixed by D-66); [CONFIRMED] bias learnt too early while cold gyro settles (D-67, IMU settle 0.5 s, reopen after 5 rejected ZUPTs; after D-68 first ZUPT −2.61 vs raw −2.42); [CONFIRMED] `ekf_zupt_floor` too optimistic (live P508=2e-4: one reopen, then 44 accepted, 0 rejected); [CONFIRMED] att.c integrated the gyro without bias, so roll/pitch were x/y bias times `att_tau`, not the mounting; leaked w_y into yaw rate (D-69); after D-69 roll 1.17° / pitch −0.09°, bg −2.42 vs raw z −2.28.
- Fix / action: D-66, D-67 (settle 0.5 s, reopen after 5), D-68 (correction tolerance 1.0°, 0.3 s ramp, P508=2e-4 live), D-69 (att bias); flashed on 2a7f495.
- Verification: `W90` gyro 89.8 / 89.9 of 90.0; `W360` 360.9 and 360.4 of 360.0, correction turn 0.62 s; ZUPT 11 rejected right after boot then only accepted (acc 6 → 21). Visual; "small residual remains (not measured)".
- Status: FIXED-VERIFIED (bench, informal)
- Limitations / residuals: residual not measured; first ZUPT after boot still rejected 11 times; bias not settled right after boot (see turn item).
- Contradictions: none.

### Gyro scale 0.8 % too high (imu_gz_scale) and first turn after flash off
- Sources: P2:76, P2:15; log tools/data/2026-11-25/spin_H7.log; commit fe22ea5; D-78 related
- Phase / date: 2, 2026-11-25
- Observation: P402 1.0: W3600 32–36° short, W-3600 25° short. 0.9918: 262 / 247 mm short (3.75° / 3.53°). 0.9908: 37 / 21 mm short (0.53° / 0.30°). Default set to 0.9907. The first W3600 after flash ended 230 mm (3.3°) off against 37 mm minutes later.
- Hypotheses: [CONFIRMED] gyro reads about 0.8 % too much (scale fit converges; encoder turn nearly exact, so the gyro correction "turned the error in"); [CONFIRMED-by-observation] bias not settled right after boot (σ_bg starts at 5 °/s, D-66; cold gyro).
- Fix / action: `imu_gz_scale` 402 = 0.9907 compiled; run rule: ≥ 5 min powered and ≥ 30 s still before a turn; for AUTO check `msn` waits for `ekf_bg_conv`.
- Verification: confirming pair at 0.9907 "passed, team report 2026-11-25, offsets not recorded"; bias part (o+ − o-)/2 ≤ 0.1°.
- Status: FIXED-VERIFIED (offsets of the confirming pair not recorded)
- Limitations / residuals: "step is below the measurement resolution"; whether `msn` waits for `ekf_bg_conv` was left as a check item (AUTO later uses 20 s standstill, NT:31).
- Contradictions: NT:22 (T4) says the 45° AUTO corner still turns too far and `imu_gz_scale` must be set to 0.9907·(1+δ/45°), implying 0.9907 does not hold in AUTO, while P2:15/76 say 10-turn spin passed.

### Gyro noise parameters differ between nights
- Sources: P2:17, P2:74; tools/data/2026-11-25/allan.txt, 2026-11-26/allan.txt; D-74
- Phase / date: 2, 2026-11-25/26
- Observation: z N 8.5 mdps/√Hz on the 25th (`ekf_gyro_nd` 1.48e-4, with --despike) vs 14.8 mdps/√Hz on the 26th (2.6e-4); bias instability 4.3 mdps at 309 s vs 4.9 mdps at 62 s; floor 2.6 mdps → `ekf_zupt_floor` 4.6e-5.
- Hypotheses: [UNTESTED-ASSUMED] "noisier place or vibration"; larger value taken.
- Fix / action: `ekf_gyro_nd` 2.6e-4, `ekf_zupt_floor` 4.6e-5, `ekf_q_bg` 1e-10 confirmed (K² 9.8e-11).
- Verification: 40 min log without gaps; watch ZUPT acc/rej with new values (no result recorded).
- Status: FIXED-UNVERIFIED (values passed H7/H8 per NT:48; overnight log skipped)
- Limitations / residuals: temperature span 0.6 K gives no coefficient; overnight log still wanted.
- Contradictions: P2:7 "one follow-up: final noise parameters from the overnight IMUS log" and CLAUDE.md vs P2:17 "done 2026-11-26" (40 min, not overnight) vs NT:48 skipping the overnight log.

### Temperature model not calibrated (REQ-IMU-03)
- Sources: P2:18; D-81
- Phase / date: 2, 2026-11-25/26
- Observation: coefficients `imu_tc1/2` = 0; temperature span 0.6 K in logs; corrupted temperature readings (−33 / 1279 °C).
- Hypotheses: [UNTESTED-ASSUMED] EKF re-learns bias at every standstill, so low priority.
- Fix / action: guard against corrupted readings (D-81); procedure: vehicle unpowered ≥ 2 h, ≥ 45 min standing, `allan.py` fits tc1/tc2.
- Verification: none recorded.
- Status: OPEN
- Limitations / residuals: matters only for long drives without stops.
- Contradictions: none.

### Encoder-only UMBmark/H6 no longer valid with gyro turns
- Sources: P2:20, P2:71; D-72, D-56, D-57, D-68
- Phase / date: 2, 2026-11-20
- Observation: with `FEAT_IMU` 1 the `W` turns are gyro-corrected; UMBmark with gyro turns, 3 runs, "return error below 100 mm each (values not recorded)".
- Hypotheses: [CONFIRMED] by design, gyro correction hides encoder odometry errors.
- Fix / action: set `FEAT_IMU` 0 before H6 repeat (D-72); H6 waits for caster service (D-55/D-56).
- Verification: none recorded.
- Status: OPEN (procedure only)
- Limitations / residuals: the 3-run result is traceability-poor (values not recorded; "team report").
- Contradictions: P2:14/CLAUDE.md `FEAT_IMU` 1 committed vs requirement FEAT_IMU 0 for H6 repeat (planned, not a conflict).

### Open Phase-2 spec/code gaps
- Sources: P2:24-30; spec OQ-11
- Phase / date: 2, 2026-11
- Observation: capture sets 0/1 deferred; REQ-IMU-07 "EKF q_θ x100 on saturation" not wired (`ekf_odo_t` has no saturation flag); spec §14 `t_att` "rejects 0.3 g lateral" contradicts `att_acc_gate` 0.1 (0.3 g lateral gives |a| = 1.044 g, passes the gate; test uses 0.5 g); `IMU`/`EKF` print one snapshot, "(1 s)" unclear; `[VERIFY]` register values/CTRL4_C/temperature scaling; `IMU_AXIS_MAP` identity, no roll/pitch mounting-offset parameter.
- Hypotheses: n/a
- Fix / action: test uses 0.5 g; rest awaits spec decision.
- Verification: none recorded
- Status: OPEN
- Limitations / residuals: no mounting-offset parameter (att assumes board level) while roll 1.29–1.36° (P3) and "roll up to 5–8°" (NT:13) were seen later.
- Contradictions: P2:25 capture sets 0/1 "deferred" vs P4:18 sets 0/1 written (later status, outdated list).

### Hard-fault record after every flash
- Sources: P2:71
- Phase / date: 2, 2026-11-20
- Observation: hard-fault record `msp 0x20000BB0`, PC 0x20000000 after every flash, gone after plain reset.
- Hypotheses: [UNTESTED-ASSUMED] ST-LINK flash loader running from SRAM, not the application.
- Fix / action: none needed.
- Verification: none recorded
- Status: WONTFIX (benign by assertion)
- Limitations / residuals: none.
- Contradictions: none.

### F2 range offset (17 mm short) and F1 at 50 cm
- Sources: P3:18, P3:67; D-91; commit 6f69484, 7019e63
- Phase / date: 3, 2026-11-29
- Observation: box at 20/30/40/50 cm: F1 −2/−1/+2/−13 mm, F2 −19/−18/−16/−24 mm.
- Hypotheses: [UNTESTED-ASSUMED] constant sensor offset of F2.
- Fix / action: 608 `vl_off_f2` 0.017.
- Verification: "F2 re-check on 7019e63: matches F1, team report" (no numbers).
- Status: FIXED-VERIFIED (informal)
- Limitations / residuals: F1 −13 mm at 50 cm not discussed (within ±2 cm criterion). 
- Contradictions: none.

### S2 status 2 in indoor sunlight; H9b outdoors failed (S2 blind at 15°)
- Sources: P3:18, P3:68, P3:69 (4a), P3:76; D-79, D-91; log tools/data/2026-11-29/h9b.log; commit 7019e63
- Phase / date: 3, 2026-11-29
- Observation: ambient 6 000–18 000 kcps (indoors ≈ 300). Flat path at expected 334 mm: 2.6 % status 0, 24 % sigma fail, 68 % signal fail (signal ≈ 500 kcps, below ULD limit 1024 kcps). Validity: r ≈ 300 mm ≈ 10 %, ≈ 230 mm ≈ 50 %, < 200 mm 90–100 % (signal 4 000–6 000 kcps). Valid long samples read long (flat r_med 428 mm), so `flat`/`edge_*` show DROP. Close grass z ≈ +25…29 mm spread 3–5 mm → `EDGE_UP` not `GRASS`. Kerb at 145 mm `EDGE_UP` 96 % (pass). Bin legs ≥ 220 mm and `bin_pass`: no `EDGE_UP`, only 10–30 % valid.
- Hypotheses: [CONFIRMED-by-log] too little signal against sunlight at 15° / 334 mm slant range; [OPEN] steeper bracket vs longer timing budget (P600 33 or 50 ms fallback); [OPEN] hood effectiveness (hoods being built, §3 item 4a; REQ-VL-09, hood echo).
- Fix / action: hoods for S2/L1 (D-91, item 4a unticked); decision on steeper bracket (D-79 to revise) open.
- Verification: H9b first run not passed; no rerun recorded.
- Status: OPEN
- Limitations / residuals: grass stands above paving so EDGE_UP expected; H9 (noon/afternoon) not run.
- Contradictions: NT:46 "H9b lateral tilt matrix: Sensor set is fixed (D-70) and S2 reads `PATH` at 155–168 mm" vs P3:18/76 expected flat slant range 334 mm and S2 "nearly blind"; P3:18 "S2 on flat floor `PATH`, `st 0`" vs P3:76 outdoors fail (indoor vs outdoor). Reading 155–168 mm differs from the 334 mm expectation: unclear (not explained).

### LATCAL invalid / roll 1.3° on nominally level floor
- Sources: P3:68, P3:76, NT:13
- Phase / date: 3, 2026-11-29
- Observation: first LATCAL on 7019e63: r 366.0 mm, n 52, tilt 13.67° (lat_tilt 15.01°, roll 1.29°) not valid (wall ≈ 40 cm right inside footprint 20.9–65.7 cm). Outdoor LATCAL: r 319 mm from n 4, tilt 15.73°, roll 1.36°. Expected with roll ≈ 308 mm. NT:13: "roll up to 5–8° was seen: it enters the S2 height".
- Hypotheses: [OPEN] floor vs IMU mounting gives the 1.3° roll; [CONFIRMED] wall pulls median long (first run invalid).
- Fix / action: repeat with ≥ 0.8 m free right; IMU board to be levelled before runs (NT:13).
- Verification: none valid recorded.
- Status: OPEN
- Limitations / residuals: no mounting-offset parameter (see P2 gaps).
- Contradictions: roll 1.3° (P3) vs 5–8° (NT:13).

### H10 reflex: P637 default 0, brake late, governor blind outdoors
- Sources: P3:77-81; D-83; logs tools/data/2026-11-29/h10.log, radio_idle.log
- Phase / date: 3, 2026-11-29
- Observation: first run hit the bag (P637 = 0 default after every reset, not stored). With P637=1: 0.10 m/s brake 164 mm (d_stop 169), rest 155; 0.25 m/s 221 → 196 (d_stop 238); 0.30 m/s 6 runs brake 253–268 (d_stop 267–273), rest 200–240, stopping distance 21–60 mm vs model ≈ 120 mm. Brake comes 4–20 mm after d_stop. Light box: 0.25 m/s brake 235 rest 219; 0.45 m/s brake 364 (d_stop 397), rest 236, stopping distance 128 mm (model ≈ 250 mm). Static in sun: black/white bag at 2/1/0.5 m no valid F1/F2 sample; at 0.25 m F1 8/8 (black), F2 3/8; white bag F1 2/16, F2 4/16; ambient 9 000–20 000 kcps.
- Hypotheses: [CONFIRMED-by-log] black bag in sun first gives a valid range only at ≈ 255–265 mm; at rest 229–240 mm F1/F2 `st 2` again; [UNTESTED-ASSUMED] sunlit white bag raises the ambient (sigma fail).
- Fix / action: set P637=1 per test; reflex now inside `msn`. No param change.
- Verification: H10 criterion (stop before contact at 0.1/0.3/0.45 m/s) "met outdoors, 0.45 m/s with the light box only"; 0.45 m/s black bag not run. Model mismatch (21–60 vs 120 mm; 128 vs 250 mm) unresolved.
- Status: MITIGATED
- Limitations / residuals: speed governor (`fwd_slow_range` 1.0 m) gets no input outdoors; comment-to-block assignment of radio_idle.log "to confirm". NT:20 lists reflex H10 short form as "only safety gate still open"; P3:86-87 item 2 (`msn` rule) unticked.
- Contradictions: P3:80 "H10 criterion met" vs P3:77 item 6 unticked [ ] and NT:20 "still open".

### Radio link: uplink characters lost, downlink corrupted; radio disturbs IMU
- Sources: P3:82, NT:10, NT:45, NT:61, NT:7-13; D-71, D-51
- Phase / date: 3 (2026-11-29), 7 (2026-12-02)
- Observation: uplink characters lost outdoors (once 8 Enter until `D2500` arrived; `D-250` arrived as `D-25`); downlink bytes corrupted when the motors start or stop; ground FTDI VCC 5 V; no foreign traffic with the vehicle off. NT:45: radio "is also the open IMU-interference problem (supply spikes, 220–470 µF, `AT+P4`, or DMA for USART1/SPI1)"; field test 2026-12-02: transmitting HC-12 corrupts IMU.
- Hypotheses: [OPEN] vehicle HC-12 supply (supply spikes), antenna placement; [OPEN] SPI1/USART1 sharing without DMA; [UNTESTED-ASSUMED] 220–470 µF capacitor or `AT+P4` (lower TX power) as remedies.
- Fix / action: AUTO runs log over USB; radio kept in text mode (com1_mode 0).
- Verification: none recorded.
- Status: MITIGATED (avoided, not fixed)
- Limitations / residuals: echo count over distance, separate supply, antenna placement all open; H11b radio part and H11 deferred.
- Contradictions: P4:28 says `com1_mode` 1 default, radio binary from boot, vs NT:12 "check `com1_mode` 0 ... (phase-3 behaviour)" and NT:10 "radio stays in text mode".

### Path-line offset of right boundary for S2 (D-15, D-85)
- Sources: P3:20, P3:90; D-15, D-85, D-95, D-96, D-100
- Phase / date: 3, 2026-11 (OQ-12)
- Observation: course must place the right boundary at `lat_y + D_obs` ≈ 0.367 m (D-85 with `lat_h` 88 mm and 30°, `lat_y` 0.215 m); 0.538 m at 15°; 0.50 m with `lat_y` 0.175 m; 0.436 m at 7 cm. `course_rect10.c` still says 0.20 m; "0.20 m does not hold".
- Hypotheses: [CONFIRMED] by geometry of S2 mounting.
- Fix / action: decide before H12.
- Verification: none.
- Status: OPEN
- Limitations / residuals: several incompatible numbers depending on tilt; NT:25 T7 asks for tape offsets and D-15 semantics of `w_right` (unmeasured default 0.60 m).
- Contradictions: values 0.367/0.538/0.50/0.436 differ by assumed tilt/`lat_y` (P3:90), not reconciled; CLAUDE.md says S2 D-15 offset 0.436 m.

### Phase-3 open code items
- Sources: P3:12, P3:16, P3:20
- Phase / date: 3, 2026-11-29
- Observation: `F_GND_STALE` for S2 and R3 for `F_VL_BUS*` in AUTO not done (D-87 open); L1 geometry at 45°, L1 distance mode and ROI open (OQ-12); `lat` parts REQ-LAT-04/05/06 and REQ-VL-08 untested (no code before phase 5); `t_nav_turn` asserts 0.35° instead of 0.2° (D-75 item 9); SIL grass scatter finding D-86 (rect10 finished in 188 s, true waypoint errors 10.1 / 13.5 / 10.0 cm vs estimate 10.2 / 14.1 / 10.7; box stops 21.6 cm before).
- Hypotheses: n/a
- Fix / action: scheduled for later phases.
- Verification: SIL green on host (criterion < 20 cm).
- Status: OPEN
- Limitations / residuals: SIL is not vehicle evidence.
- Contradictions: P3:13 "Not run on the vehicle" and P3:14 "not flashed" vs P3:18 "7019e63 flashed 2026-11-29" (status table written before flash, stale).

### Phase-3 vehicle checklist items still open (msn wired)
- Sources: P3:56, P3:68, P3:69, P3:70, P3:77, P3:87-90
- Phase / date: 3, 2026-11-29
- Observation: unticked: pull-up resistance check (item 1: 2.2–4.7 kΩ); S2 height/`LATCAL` (4); hoods (4a); H9b (5); H9/H10 (6); `P637` reflex via `msn` (4.2); MANUAL `M` (4.3); AUTO refusals on table (4.4); course boundary (4.5). Phase-0 regression 4.1 passed "team report; end errors not logged".
- Hypotheses: n/a
- Fix / action: n/a
- Verification: phase-0 regression "runs", no numbers.
- Status: OPEN
- Limitations / residuals: pull-ups never measured though boards are in parallel (4 boards of 10 kΩ = 2.5 kΩ).
- Contradictions: CLAUDE.md says phase-0 criterion D300/D1000/D5000 within 2 mm; P3:86 states "end errors not logged".

### Phase 4 telemetry not flashed; H11b/H11 not run
- Sources: P4:7, P4:21-24, P4:57-77, P4:26; D-76, D-80, D-88, D-89, D-107
- Phase / date: 4, 2026-11-29 (status), GUI 2026-12-03
- Observation: packages 1–6 written/host-tested only ("Not flashed, not run on the vehicle"); GUI "host-tested with a simulated vehicle, not used on real ports"; H11b all 10 items unticked; H11 not started and needs the link map by distance in `gs_log.py` (missing).
- Hypotheses: n/a
- Fix / action: phase-3 fields written (D-88, D-89), H11b must be repeated for them; CubeIDE must pick up `Core/Src/tlm.c`.
- Verification: `make -C test` green (`t_all`, `t_link`), `gs_log.py --selftest` ok, ARM build clean; no vehicle result.
- Status: FIXED-UNVERIFIED
- Limitations / residuals: events at 9600 Bd `[DECIDE]` (no event fits behind TELEM_FAST in 55 ms); `[VERIFY]` HC-12 turnaround vs 5 ms guard; ground-station spec open; "Week-10 milestone ... behind schedule" (P4:3); radio part of H11b (steps 4, 7, 9) skipped per NT:44.
- Contradictions: P4:3 "Vehicle work runs ahead of the phase-3 hardware gates by team decision (D-80)" vs CLAUDE.md "vehicle track stays gated". P4:64 notes earlier MODE results (0,0,5,5) predate D-87; now 0,0,0,5,0. P4:28 default `com1_mode` 1 vs NT:12 requirement 0 and CLAUDE.md "`com1_mode` 0 until H11b". NT:19 T1 plans 5 min instead of 15 min for H11b step 2.

### F1/F2 horizontal see ground at ~0.7 m; F2 dropout
- Sources: NT:21, NT:20, NT:60; D-100, D-83
- Phase / date: 7, 2026-12-01/02
- Observation: F1/F2 horizontal at 91 mm height, lower ROI edge sees ground at about 0.7 m, slows governor to 0.25 m/s; F2 dropped out once.
- Hypotheses: [UNTESTED-ASSUMED] ROI geometry (stated in doc); [OPEN] F2 connector fault.
- Fix / action: T3 tilt F1/F2 up 5–6°, then repeat reflex test at 0.3 m/s (planned).
- Verification: none recorded.
- Status: OPEN
- Limitations / residuals: false stops/governor behaviour unknown until tilt done.
- Contradictions: none.

### AUTO 45° corner turns too far; leg 3 ends at raised joint; fault 0x11
- Sources: NT:22, NT:25, NT:37, NT:58, NT:59; D-98, D-101, D-100
- Phase / date: 7, 2026-12-01/03
- Observation: corner turns too far (qualitative, no number here); leg 3 ended at the raised rubber joint in every run; fault 0x11 at start of a leg after a corner: corner re-estimate shifts pose by about 0.2 m and next leg starts above `gnd_ey_max`.
- Hypotheses: [OPEN] `imu_gz_scale` error (NT:58 "not the wheels (encoders are useless for heading, gyro only)"); [OPEN] D-98 corner re-estimate pose shift ~0.2 m; [UNTESTED-ASSUMED] people/objects within 0.5 m on the right trip the interlock (NT:59).
- Fix / action: T4 corner calibration (tape at 4 m and 8 m, P402 = 0.9907·(1 + δ/45°)); T7 leg-3 offsets by tape; D-101 boundaries; "do not raise `gnd_ey_max` on the spot".
- Verification: none recorded.
- Status: OPEN
- Limitations / residuals: residual heading error limit `[DECIDE]`; waypoint positions/hold times, `w_right`, corner bound (D-98), jardin SIL at 0.30 m/s open for the team; `course_jardin.yaml` has no waypoints yet (NT:24).
- Contradictions: see gyro scale item (NT:22 vs P2:76).

### Process/traceability gaps in these docs
- Sources: P2:71, P2:76, P3:67, P3:86, P3:77-81, NT:5
- Phase / date: 2–7
- Observation: several passes rest on "team report" with no numbers (UMBmark returns, 0.9907 confirming pair, phase-0 regression end errors, F2 recheck); comment-to-block assignment in `radio_idle.log` unconfirmed; P637 resets to 0 after every reset (cost one collision).
- Hypotheses: n/a
- Fix / action: NT rules: "change a parameter only with a log behind it, name the log in the commit message"; GUI writes session README with hash.
- Verification: none.
- Status: MITIGATED
- Limitations / residuals: earlier results not reproducible from logs.
- Contradictions: none.
