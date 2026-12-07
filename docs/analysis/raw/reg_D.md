> **Raw extraction, not reviewed.** Produced by a subagent from: PHASE0_COMMISSIONING, PHASE1_CALIBRATION, CALIB_README, BENCH_README (schema: `schema.md`). Statuses and contradictions here are the extractor's reading; the reviewed results are in `../PROBLEM_REGISTER.md` and `../CLAIMS_REVIEW.md`, and claims found wrong are listed in `../CLAIMS_REVIEW.md` §4.

# Problem register D (PHASE0_COMMISSIONING.md = P0, PHASE1_CALIBRATION.md = P1, CALIB_README.md = CR, BENCH_README.md = BR)

### H2 timing fails at -O0 (REQ-NFR-01), numbers void
- Sources: P0:15, P0:105; REQ-NFR-01, REQ-NFR-05, H2, D-32; commit a17bfac
- Phase / date: 0, 2026-11-09 to 2026-11-17
- Observation: builds before `a17bfac` were Debug `-O0` (CubeIDE had no optimisation level set); "tick isr 2.6 µs failed REQ-NFR-01" (limit 2.0 µs). 2026-11-09 numbers declared void. Tick-ISR ≤ 2 µs had been accepted on 2026-11-09 "without a measurement" (P0:138).
- Hypotheses: [CONFIRMED] missing optimisation level (-O0) caused the 2.6 µs; rerun on `a17bfac` -Og gives tick isr max 1.3 µs.
- Fix / action: set optimisation Debug `-Og` / Release `-O2`; H2 self-measurement added to `I` (D-32); rerun on `a17bfac`.
- Verification: 3 runs 2026-11-17: idle 15 min n 67811, period 20000/20000 µs, tick isr max 1.3 µs, S_CTRL max 9 µs; loaded USB S_CTRL max 159 µs; loaded radio 158 µs; overruns 0, cpu <= 0.3 %. Scope 2026-11-18 (TDS 1002): period 20 ms, jitter "barely visible" (pulse width not read off). Release `8c4a225`: S_CTRL max 13 µs.
- Status: FIXED-VERIFIED
- Limitations / residuals: P0:131-132: self-measurement cannot see an oscillator frequency error (TIM2/TIM6/CPU share HSE); `tick isr max` excludes exception entry/HAL dispatch, estimated +0.5-1.5 µs (not measured); only the scope checks absolute frequency.
- Contradictions: P0:105 "Not run yet" vs P0:117-121 runs recorded and passed; P0:9 says the 2026-11-10 changes "have not been flashed" vs H2 passed on `a17bfac` P0:15/115.

### Possible 1 ms late wake in main-loop sleep (review finding)
- Sources: P0:41, P0:23; REQ-NFR-05; commit dfde781
- Phase / date: 0, 2026-11-10
- Observation: a TIM6 tick between `sys_sched_take()` and `__WFI()` left its slots pending until SysTick/UART woke the core, up to 1 ms late. "Found by review, never observed on the vehicle."
- Hypotheses: [UNTESTED-ASSUMED] race exists (code review only).
- Fix / action: interrupts masked, `sys_sched_pending()` checked, WFI only if nothing pending (`app.c`).
- Verification: H2 runs on `a17bfac` show jitter 0 µs (indirect). No dedicated test recorded.
- Status: FIXED-VERIFIED (indirectly)
- Limitations / residuals: none recorded.
- Contradictions: none.

### `I` output lost lines over radio (128-byte TX buffer)
- Sources: P0:36, P0:18; D-28, REQ-CON-01
- Phase / date: 0, 2026-11-09
- Observation: `I` printed four lines at once; the 128-byte radio TX buffer dropped lines 3 and 4.
- Hypotheses: [CONFIRMED] TX buffer too small for burst (verified by fix).
- Fix / action: `I` is a chunked job (`CON_JOB_INFO`, `con_info_line()`), D-28; host test t_con.c. `I` later got a 5th line; radio went to 19200 (D-51).
- Verification: radio 4 lines 2026-11-09; 5 lines complete in H2 loaded run over radio 2026-11-17.
- Status: FIXED-VERIFIED
- Limitations / residuals: CR:24 radio drains 192 bytes/100 ms and "drops lines when the capture is long"; P1:88 "USB only: the radio drops lines".
- Contradictions: P0:18 first says `I` over radio "passed with four lines" and "read it once over the radio again", later closed (same line, 2026-11-17).

### `I` cleared CPU-load sums (cpu read low once)
- Sources: P0:43
- Phase / date: 0, 2026-11-10
- Observation: every `I` cleared the CPU-load sums of the running second, so cpu read low once.
- Hypotheses: [CONFIRMED] by code reading (no measurement).
- Fix / action: `sys_sched_stats_peek()`; `r` restarts maxima/statistics.
- Verification: host test t_sched.c; none on vehicle recorded separately.
- Status: FIXED-VERIFIED (host)
- Limitations / residuals: overrun counts always since boot (P0:49).
- Contradictions: none.

### Target build / CubeIDE build not verified; warning counts unreported
- Sources: P0:45, P0:33, P0:75-76, P0:23; D-52; commits f126577, d9fe3fc, 8c4a225
- Phase / date: 0, 2026-11-10 to 2026-11-17
- Observation: no `arm-none-eabi-gcc` on the change machine; only clang syntax check, then gcc 13.2.1 compile, then gcc 14.3 link, not CubeIDE. Build ran with 0 errors but warning count not reported; three `-Wunused-parameter` warnings in `Drivers/.../stm32f4xx_hal_flash_ex.c` seen with `-Wextra`. Release lacked `-Wextra -Wdouble-promotion -Wshadow`.
- Hypotheses: [CONFIRMED] HAL code warnings (Banks parameter); `.cproject` warning flags set in ONE configuration only.
- Fix / action: warnings set in Debug and Release, `-Wno-unused-parameter` for `Drivers` (D-52).
- Verification: CubeIDE Debug build of `d9fe3fc` 0 warnings; Release `8c4a225` 0 warnings "by the same flags" (P0:20: CubeIDE Release count not reported, checked with gcc 14.3).
- Status: FIXED-VERIFIED (Debug); Release count partly by external gcc
- Limitations / residuals: P0:9 "Not yet built in CubeIDE" (stale).
- Contradictions: P0:9 "Not yet built in CubeIDE" vs P0:76 "CubeIDE Debug build of `d9fe3fc`: 0 warnings"; P0:45 says gcc 13.2.1 compile "not linked" and then "check used gcc 14.3 with link" (two toolchain versions named, P0:9 and P0:45 say 14.3 vs 13.2.1).

### Baseline recorded on old mechanics / H3 baseline invalid
- Sources: P0:24, P0:60, P0:194-208, P0:213; tag old_firmware (9ca684d); D-53
- Phase / date: 0, 2026-11-09 to 2026-11-17
- Observation: existing baseline "taken on the OLD mechanics (old casters)", not valid. Re-recorded 2026-11-17 on new casters. Old firmware itself fails the 2 mm gate: D1000 L -2.2 / R -5.1 mm average (L 997.4-997.9, R 994.6-995.2), D300 R once 297.4, D-500 R -4.3 to -4.6 mm.
- Hypotheses: [CONFIRMED] mechanics (casters) differ; no regression found.
- Fix / action: baseline rerun with tag `old_firmware` on same floor; comparison table P0:196-202. D5000 no baseline (no room, team decision 2026-11-17), W90 none (no such command).
- Verification: H3 passed 2026-11-17 "with deviation D-53".
- Status: MITIGATED (gate passed with deviations)
- Limitations / residuals: D5000 and W90 have no baseline; P0:213 table still says "re-record, see Status" (not filled).
- Contradictions: P0:213 "re-record" vs P0:194-200 recorded; P0:182 "Only seven D300 runs" (2026-11-09) vs 10 runs later.

### D300 ends 1.4-2.0 mm short (SETTLE design)
- Sources: P0:182, P0:186, P0:189, P0:206; REQ-DRV-01; D-53; P1:28, P1:167
- Phase / date: 0, 2026-11-09, 2026-11-17
- Observation: L/R 298.0/298.0 ... 7 runs, every run 1.4-2.0 mm short; 2026-11-17 D300 x10 L 298.0-298.5, R 297.9-298.6; one run R = 297.9 (2.1 mm short, outside 2 mm gate by 1-2 counts). Pattern: L ends 1.6-2.0 mm short, R 0.0-1.5 mm. New L stops ~1.3 mm earlier than old (298.2 vs 299.5).
- Hypotheses: [CONFIRMED] design: SETTLE brakes as soon as rest < drv_pos_tol (2 mm), never drives backwards ("not a controller fault").
- Fix / action: none (accepted); in phase 1 §5.1 turn shortfall (~0.9 % of angle) is corrected via `--turn-done-mm`.
- Verification: P1:28 new defaults: DONE 1.4-2.0 mm short "(design)".
- Status: WONTFIX (by design)
- Limitations / residuals: absorbed into odo_wheelbase if `--turn-done-mm` not given (P1:167-169); P0:186 "borderline, judge against the baseline".
- Contradictions: none.

### Vehicle "drives farther than commanded" observation
- Sources: P0:183, P0:190; P1:30
- Phase / date: 0 observation 2026-11-09; resolved 2026-11-17/18
- Observation: user saw vehicle roll farther than the 298 mm encoder frame. Tape 2026-11-17: D300 mean 297.8 mm, D1000 998.8 mm, D5000 5000.7 mm: ground/encoder within about 0.1 %.
- Hypotheses: [REJECTED] larger effective wheel diameter (tape shows ~0.1 %); [CONFIRMED later P1:30] earlier "+1 %" was the measuring method (single tape point on the vehicle, not the hubs).
- Fix / action: odo_m_per_cnt 6.35444e-5 m (-0.15 % vs nominal), P200.
- Verification: straight check 3 x D2000 tape - DONE: mean of both wheels -0.2 / -4.3 / -0.6 mm.
- Status: FIXED-VERIFIED
- Limitations / residuals: per-wheel 3 mm limit fails on R (mean -5.2 mm, expected -0.28 % of L/R diameter difference) and once on L; left for odo_scale_l/r. All odometry measured on smooth lecture-room tiles; task runs outside on stone tiles: re-check odo_m_per_cnt (P1:15).
- Contradictions: P0:183 vs P0:190 (observation not reproduced); P1:30 says P200 check mean scale right, but per-wheel fails.

### Drift to the right (UMBmark type B) and wheel ratio
- Sources: P0:190, P0:234; P1:28, P1:30, P1:32, P1:15; D-55, D-72, D-53
- Phase / date: 0 2026-11-17; 1 2026-11-18 to 2026-11-21
- Observation: D5000 drifts RIGHT up to 250 mm (≈ 5.7° heading, ≈ 0.45 % more ground distance per count on left wheel if systematic) in H3; with new feedforward 2026-11-18: D2000 tape 2015-2025 mm drift 15-80 mm right, D5000 5030-5070 mm drift 130-480 mm right. Straight run: k_r/k_l = 0.9944 (right wheel rolls 0.56 % less per count); per wheel L 6.37241e-5, R 6.33647e-5.
- Hypotheses: [CONFIRMED] wheel ratio difference (straight_scale, UMBmark); [REJECTED] feedforward as cause (counter-check with 9 Oct values: same ground error, drift 30-100 mm right); [OPEN] caster swivel scatter ("drift scatter at equal encoder counts points to caster swivel", P1:28); left wheel had been loose on its hex, both re-tightened before the runs (mechanics changed).
- Fix / action: P201 1.00189 / P202 0.99811 from UMBmark, P203 0.21926 from rotation check (D-55); on 2026-11-21 ratio re-derived from lateral drift of 5 x D5000: odo_scale_l/r 1.00084 / 0.99916 (D-72), check 21 / 17 mm left and one caster outlier.
- Verification: see H6 entry; D-72 check 21 / 17 mm left.
- Status: MITIGATED
- Limitations / residuals: values measured on tiles; D-72 supersedes D-55 values (odo_scale 1.00189/0.99811 vs 1.00084/0.99916, P1:32 vs P1:15) - which is compiled is unclear in these docs ("defaults compiled: ... 200-203", P1:11).
- Contradictions: P1:32 scales 1.00189/0.99811 vs P1:15 1.00084/0.99916 (later overrides, not explicitly marked as replacing); P1:30 +1 % earlier method error vs P1:30 -0.15 %.

### Reverse motion D-500 short (-4 %) and sync_max 6.1 mm
- Sources: P0:191, P0:200, P0:207, P0:209, P0:19; D-53, H3
- Phase / date: 0, 2026-11-17
- Observation: D-500 L -498.3 R -498.4 (inside 2 mm), sync_max 6.1 mm (limit 3 mm fail), t 3180 ms; tape ~480 mm instead of 500 (-4 %, vs ≈ 0.1 % forward); old firmware tape 480, 490, 480 mm. Only the first run recorded of 3.
- Hypotheses: [UNTESTED-ASSUMED] caster swivel/slip on reversal (suspected, unconfirmed); follow-up: casters pre-aligned backwards -> ≈ 10 mm farther (≈ 490 mm) still short, sync_max not recorded [partially supports].
- Fix / action: accepted as mechanics, D-53; to phase 1 (casters service).
- Verification: none for a fix; appears with both firmwares.
- Status: OPEN (accepted deviation)
- Limitations / residuals: -4 % remains; sync_max of aligned-caster run not recorded.
- Contradictions: P0:191 "only the first run's DONE line recorded" of "x3" vs P0:200 table lists 3 old runs but 1 new.

### W90 skew and sync_max > 3 mm
- Sources: P0:192, P0:209, P0:19, P0:234; D-53; P1:32
- Phase / date: 0, 2026-11-17; 1 2026-11-19
- Observation: W90 x5, target arc 175.3 mm: L -173.2...-173.5 (1.8-2.1 mm short, 3 of 5 0.04-0.14 mm outside 2 mm), R 173.5-174.8; sync_max 4.3, 2.9, 2.9, 2.9, 3.1 mm; vehicle ends visibly skewed.
- Hypotheses: [CONFIRMED-ish] encoder frame explains < 1°; rest = odo_wheelbase (type A) and slip (untested at the time); rotation check later gives 1.43° per 90°.
- Fix / action: P203 0.21926 from 2 x W360 / 2 x W-360 (P1:32).
- Verification: P1:32 `umb_verify.md`; corner error falls over session 4.7 → 1.7° per corner.
- Status: MITIGATED
- Limitations / residuals: 45° corner / corners still ≈ residual (phase 7, outside these docs).
- Contradictions: P0:209 says "4.3 and 3.1 mm in 2 of 5 runs" vs P0:192 sync_max list shows 4.3, 2.9, 2.9, 2.9, 3.1 (2 of 5 above 3 mm: consistent).

### D5000 run printed no DONE line
- Sources: P0:188
- Phase / date: 0, 2026-11-17
- Observation: one D5000 run printed no `DONE` (next D5000 accepted, so move ended); one run stopped with `s` on purpose; both not counted.
- Hypotheses: [OPEN] cause unknown, not reproduced.
- Fix / action: none.
- Verification: none recorded.
- Status: OPEN
- Limitations / residuals: possibly lost line (USB capture, no log file; "values copied from the terminal", P0:185).
- Contradictions: none.

### sync_max > 3 mm on D1000 in H3 / D1000 R up to 999.7
- Sources: P0:187, P0:239, P0:20; P1:28
- Phase / date: 0, 2026-11-17; 1 2026-11-18
- Observation: D1000 x10 sync_max 2.5-3.8 mm, R 998.5-999.7; Release D1000 sync_max 3.1-3.2; after close-out D1000 DONE L=998.0 R=998.4 sync_max=3.8. New feedforward: sync_max 0.8-1.3 mm.
- Hypotheses: [UNTESTED-ASSUMED] feedforward values from 9 Oct (in the air) were mismatched to floor; after new defaults sync_max falls (P1:28; counter-check with old values 2.7-3.6 mm on D2000).
- Fix / action: feedforward 115-121 compiled defaults.
- Verification: P1:28 D300 x10, D2000 x12, D5000 x10, no TIMEOUT/FAULT.
- Status: FIXED-VERIFIED
- Limitations / residuals: none recorded.
- Contradictions: P0:187 "All inside 2 mm" vs sync_max 3.8 > 3 mm limit of P0:178 (the 3 mm limit is only stated for D-500/W90 in P0:178; unclear for D1000).

### Stale HardFault record at first boot
- Sources: P0:168, P0:17, P0:26; D-26
- Phase / date: 0, 2026-11-09 / 2026-11-17
- Observation: first-boot HELLO showed `last hard fault: code 0x02 msp 0x20000BA8` with stack words; did not return after next reset.
- Hypotheses: [UNTESTED-ASSUMED] debugger-induced fault of an earlier flash state ("most likely"); origin unknown; PC/LR guess from raw words unreliable (D-26).
- Fix / action: deliberate trigger 2026-11-17 `d9fe3fc` (PC set to 0xE0000000 in debugger): HELLO after reset `code 0x02 msp 0x20000BB0`; second reset record gone. Backup-register `[VERIFY]` resolved.
- Verification: as above.
- Status: MITIGATED
- Limitations / residuals: EN low during HardFault not scoped; "watch every reset; if it returns, break in HardFault_Handler".
- Contradictions: P0:17 "deliberate HardFault trigger not done" vs P0:26 leftovers done 2026-11-17 and P0:168 done; P0:168 "Not done deliberately" and then the 2026-11-17 entry in the same line.

### Halting core leaves TIM1 PWM running (F_TRACK_L on resume) and tick-rate warning
- Sources: P0:168, P0:232, P0:236
- Phase / date: 0, 2026-11-17
- Observation: halting during D5000 left TIM1 PWM running; resume tripped `F_TRACK_L` (0x08) and `WARN tick rate`. Ending a debug session prints `WARN tick rate 563.3 Hz, TIM6 misconfigured?`.
- Hypotheses: [CONFIRMED-by-reasoning] TIM2 keeps counting while the core is halted; TIM1 not frozen in debug.
- Fix / action: candidate `DBGMCU_APB2_FZ_DBG_TIM1_STOP` (freeze TIM1/TIM2/TIM6); "not changed in phase 0".
- Verification: none.
- Status: OPEN
- Limitations / residuals: motors keep PWM while CPU halted (safety relevant in debug).
- Contradictions: none.

### Unexplained `CLEAR` answer during §7 checks
- Sources: P0:233
- Phase / date: 0, 2026-11-17
- Observation: one `CLEAR` answered `Faults cleared` but the preceding fault was not read (FAULTS/EV not checked).
- Hypotheses: [OPEN] unknown fault.
- Fix / action: "Watch for it."
- Verification: none.
- Status: OPEN
- Limitations / residuals: unknown cause.
- Contradictions: none.

### Runaway/H4 checks only by user report; reversal test unconfirmed
- Sources: P0:16, P0:146-152
- Phase / date: 0, 2026-11-09 to 2026-11-18
- Observation: H4 "passed (user report)"; EN at boot measured 0.03/0.04 V on 2026-11-18; signs, runaway, `FAULTINJ` per user report; P0:151 `MOT_SIGN_L` flipped temporarily must be restored; checked back to −1.0f 2026-11-09.
- Hypotheses: none (traceability gap).
- Fix / action: EN 0 V measured 2026-11-18; reversal test confirmed "2026-11-17: works, user report" (P0:149).
- Verification: partial (no logs for user-reported steps).
- Status: FIXED-UNVERIFIED (user reports only, no logs)
- Limitations / residuals: no console log for several H4/H5 steps.
- Contradictions: P0:16 "reversal test not explicitly confirmed" vs P0:149 "[x] ... works, user report"; P0:151 "Restore sign" with date 2026-11-09 vs runaway test timing.

### Battery divider not wired / bat_ratio unchecked
- Sources: P0:52, P0:20 (n/a), P1:47, P1:86, P1:321-322; CR:107
- Phase / date: 0/1, 2026-11-09 to 2026-11-17
- Observation: boot log `7 bat absent` until 2026-11-17 (main.c did not pass `.adc1`); `A`/`U` calibration commands answer `ERR not available`; whl_ff_u_ref (129) and whl_ff_norm_en (128) cannot be measured. `bat_ratio` still nominal 5.7 `[MEASURE]`, not compared with multimeter.
- Hypotheses: [CONFIRMED] missing wiring/ADC pass-through.
- Fix / action: 47k/10k divider with 100 nF to PA0, `.adc1 = &hadc1`; `bat OK`. whl_ff_norm_en kept 0.
- Verification: boot shows `7 bat OK`, `S` prints pack voltage.
- Status: MITIGATED
- Limitations / residuals: bat_ratio unverified; ff normalisation deferred (P1:47).
- Contradictions: P1:321 "no battery divider" vs P1:47 "wired since 2026-11-17" (same doc, stale deferred table).

### Radio HC-12 at 9600 / chunking
- Sources: P0:18, P0:31, P0:55; D-51
- Phase / date: 0, 2026-11-12/17
- Observation: radio terminal 9600 before; changed to 19200 (D-51), needs both modules AT+B19200.
- Hypotheses: [UNTESTED-ASSUMED] rate bottleneck (reason not stated in these docs).
- Fix / action: both HC-12 reconfigured to 19200, link tested (team report 2026-11-17).
- Verification: I (5 lines) complete in H2 loaded radio run.
- Status: FIXED-VERIFIED
- Limitations / residuals: CR:24 still drops lines on long captures; CSS `HAL_RCC_CSSCallback` missing (D-48).
- Contradictions: none.

### ST-LINK enumeration failure with E5V power
- Sources: P0:49
- Phase / date: 0, 2026-11-29 (note)
- Observation: USB first (E5V, JP1 open) can make ST-LINK enumeration fail (300 mA request), no `usbmodem`; also ST-LINK enumerates without `usbmodem` (2026-11-29).
- Hypotheses: [UNTESTED-ASSUMED] power-up order; ST-LINK firmware outdated.
- Fix / action: power-up order: vehicle supply first, wait LD3, then USB; ST-LINK Upgrade (type with VCP).
- Verification: none recorded.
- Status: MITIGATED
- Limitations / residuals: none.
- Contradictions: none.

### Launch configuration pitfalls; stale log path
- Sources: P0:50-51, P0:37
- Phase / date: 0
- Observation: generic "C/C++ Application" config calls plain `gdb` and fails; `.launch` holds old absolute path (harmless); CubeIDE rewrote `.cproject` and `.settings`; `paper_isaac.pdf` not rebuilt (`reports/figures/concept.png` missing, P0:237).
- Hypotheses: none.
- Fix / action: use `Challenge_TestHC Debug` STM32 config; review rewritten files before commit.
- Verification: none recorded.
- Status: MITIGATED
- Limitations / residuals: paper not rebuilt (OPEN).
- Contradictions: P0:53 "Spec and this file live in the repository root (CLAUDE.md formerly said docs/)" vs CLAUDE.md pointing at `docs/`.

### P0 baseline `old_firmware` / tag naming
- Sources: P0:60-61
- Phase / date: 0
- Observation: tag is `old_firmware`, not `pre-spec-v1` as procedure says.
- Hypotheses: none.
- Fix / action: annotated in text.
- Verification: n/a
- Status: MITIGATED
- Limitations / residuals: procedure text still names `pre-spec-v1`.
- Contradictions: P0:61 `git tag pre-spec-v1` vs P0:60 "tag is old_firmware".

### H6 (UMBmark verification) not passed, casters
- Sources: P1:11-15, P1:32-34, P1:288-300; H6, D-55, D-56, D-72, D-53
- Phase / date: 1, 2026-11-19 to 2026-11-21
- Observation: UMBmark 2026-11-19: 12 runs (+1 aborted); runs 2-11 used: E_b 0.944, E_d 0.996, residual 34 mm; corner error 4.7 → 1.7° per corner; §7 verification partial (4 runs): 20-50 mm without caster event, ≈ 300 mm where caster hung after turn 1 (before: 115-1000 mm). Repeat 2026-11-21 (FEAT_IMU 0, 10 runs): 190-494 mm; H6 failed again. Gate < 10 mm.
- Hypotheses: [OPEN] caster swivel/hang (spec D-55) - evidence: one run ≈ 300 mm after caster hung, scatter at equal counts; "casters not yet serviced" 2026-11-21; [REJECTED?] feedforward (see drift entry); [UNTESTED-ASSUMED] tile surface smoothness vs outdoor stone tiles.
- Fix / action: caster service planned ("clean, check swivel play"), 10 runs to the mm, casters aligned before every run; phase 2 (IMU/EKF) started before H6 (D-56); D-72 wheel ratio from lateral drift.
- Verification: none passing.
- Status: OPEN
- Limitations / residuals: "Closed for now (2026-11-20), to be repeated"; compiled values stay as working calibration; run 1 (corrected corner) and run 12 (W90+W180 instead of W-90) excluded; track measured 223.25 mm.
- Contradictions: P1:11 "Sections 4, 5, 6 done" while section checkboxes (P1:75-347) are all unticked; P1:13 says repeat after caster service vs P1:15 repeat 2026-11-21 before service ("casters not yet serviced"); P1:34 earlier data "115-1000 mm" vs P1:15 "190-494 mm".

### Phase 1 feedforward "not yet checked on vehicle" vs checked
- Sources: P1:26, P1:28, P1:19-24; D-47
- Phase / date: 1, 2026-11-18
- Observation: whl_ks L 0.0524 (se 0.0039) R 0.0612 (se 0.0097), R² 0.996/0.980; whl_kv 1.3605 / 1.3077; ksb L 0.110, R 0.135 measured on blocks (unloaded, likely below floor); tau_m L 0.042-0.044, R 0.054-0.063, mean 0.04975. Right wheel runs 8-15 % faster at same duty (open loop drifts left).
- Hypotheses: [UNTESTED-ASSUMED] ksb on blocks lower than on floor; [OPEN] tau loaded value (K on floor or CAP set 0).
- Fix / action: defaults compiled 115-121; `t_whl_law` pins values with par_set; Kv scales with odo_m_per_cnt (correction 1/0.9985 not applied).
- Verification: §6.3 check D300 x10, D2000 x12, D5000 x10: DONE 1.4-2.0 mm short, sync_max 0.8-1.3 mm.
- Status: FIXED-VERIFIED (partial, tau and ksb unloaded values open)
- Limitations / residuals: weak validation (closed loop hides ff errors, P1:247); `whl_ff_norm_en` 0.
- Contradictions: P1:26 "Not yet checked on the vehicle (§6.3: D2000 x3, D300)" vs P1:28 "§6.3 check (2026-11-18)... D300 x10, D2000 x12"; BR:18 vs P1:260: 9 Oct values L 0.098/1.275, R 0.041/1.361 vs P1:21 values (not contradiction, supersession).

### K quantisation / calib `out()` header truncation
- Sources: CR:106, CR:109
- Phase / date: 1, 2026-11-18
- Observation: until 2026-11-18 `out()` cut lines above 111 characters; headers longer swallowed first data line (one K record at t = 20 ms duty 0); K quantised to 20 ms (tau 50 ms = 2.5 samples, ±10 ms scatter, dead time biases up).
- Hypotheses: [CONFIRMED] buffer cut.
- Fix / action: 160-byte buffer.
- Verification: "first hardware run over the radio: no dropped lines".
- Status: FIXED-VERIFIED (header); K quantisation is a MITIGATED limit (run several times, two duty levels)
- Limitations / residuals: tau biased upwards by dead time; U/A not available.
- Contradictions: CR:5 "first run 2026-11-18, check passed" vs CR:24 "prefer USB"; CR:10 "calib.c stays unchanged" vs P1:17 "built on `129e42f` + uncommitted X tests" (traceability gap).

### L does not measure gear backlash
- Sources: CR:108; P1:46, P1:320; odo_backlash (204, 205)
- Phase / date: 1
- Observation: encoders on motor shaft, lash invisible; L reports latency 40-80 ms (P1:26).
- Hypotheses: [CONFIRMED] by geometry.
- Fix / action: deferred to phase 5; parameters 204/205 not in par_table.h, stay 0.
- Verification: none.
- Status: OPEN (deferred)
- Limitations / residuals: no reversal test.
- Contradictions: none.

### Tests break when calibrated defaults change
- Sources: P1:307
- Phase / date: 1 (prediction)
- Observation: changing 116-121 breaks 9 checks in t_whl_law (9 Oct defaults hard-coded); odo_scale_l/r != 1 breaks D1000/D5000 in t_drv_move (`sim_plant.c` ignores scales).
- Hypotheses: [CONFIRMED] on scratch copy.
- Fix / action: P1:26 says t_whl_law pins hand-computed values with par_set; sim_plant fix unclear.
- Verification: none recorded for t_drv_move.
- Status: FIXED-UNVERIFIED (t_drv_move unclear)
- Limitations / residuals: unclear.
- Contradictions: none.

### Straight-scale and UMBmark tool limits
- Sources: P1:122, P1:232, P1:169, P1:15
- Phase / date: 1
- Observation: tool thresholds `[DECIDE]` (sd 0.3 %, 3 mm check, residual max(3 mm, 2×scatter), per-run 10 mm strict reading) not in spec; "Every number in the tools' --help text is labelled as an example. Do not copy example numbers into a parameter."
- Hypotheses: none.
- Fix / action: labelled examples.
- Verification: none.
- Status: MITIGATED
- Limitations / residuals: thresholds unvalidated.
- Contradictions: none.

### Phase 1 procedure assumptions vs spec 1.0 (D-31)
- Sources: P1:7, P1:322-323; D-31, D-47
- Phase / date: 1, 2026-11-10
- Observation: spec 1.0 assumed separate calibration firmware; procedure uses vehicle console instead; no timestamps, no 50 Hz capture, 300 ms print period (derived from code, check once), no per-wheel step response, 1 % duty resolution.
- Hypotheses: none.
- Fix / action: D-31; calib firmware as optional second route (D-47).
- Verification: period check procedure `ffit.py period` (result not recorded).
- Status: MITIGATED
- Limitations / residuals: P1:57 print period 300 ms "check it once" (not recorded as done).
- Contradictions: none.

### Bench: Ks vs breakaway confusion; sign mismatch with vehicle firmware
- Sources: BR:18, BR:20, BR:231-239, BR:245-255, BR:25-27
- Phase / date: bench, week 5 (date not stated)
- Observation: BR:18 "Deadband Ks done — L 0.141, R 0.169" vs BR:237 "Ks intercept 0.110/0.127, breakaway 0.141/0.169"; counts per output rev 3595 (L), 3618 (R) vs nominal 3603 (BR:183) vs 3584 in vehicle firmware (P0:194); `ENC_SIGN_L=-1, ENC_SIGN_R=+1` (BR:17) vs P0:146 `ENC_SIGN_L=+1, ENC_SIGN_R=-1`. `(1,1)` truth table only proves no shoot-through, not brake vs coast.
- Hypotheses: [UNTESTED-ASSUMED] different firmware generations (bench vs vehicle) explain sign flip; no evidence.
- Fix / action: software prohibition of (1,1) in `motor.c`; OUT voltages "ten seconds with a multimeter" pending.
- Verification: none for OUT voltages.
- Status: OPEN
- Limitations / residuals: U_MIN_F, WHEEL_DIA_M_F, divider ratio open; check 3 harness commissioning pending; BR:249-255 duplicated/stray table rows after "bench calibration is complete".
- Contradictions: BR:18 vs BR:237-238 (Ks 0.141/0.169 vs 0.110/0.127); BR:17 vs P0:146 (encoder signs opposite); BR:20 3595/3618 vs P0:194 3584 counts/rev (π·72.6 mm/3584); BR:252 "bench calibration is complete" vs open rows BR:245-250; BR:3 "week 5" vs BR:21 check 3 pending.

### Bench CubeMX traps (TIM6 ARR, USART2 NVIC, TIM8 CKD, encoder TI1/TI2)
- Sources: BR:35-45, BR:83, BR:93, BR:195, BR:223
- Phase / date: bench
- Observation: TIM6 ARR default 65535 gave 0.15 Hz tick, fragmented console; HSE bypass fallback to HSI ±1 %; USART2 NVIC off silences console; TIM8 CKD wrong gives asymmetric filtering; TI1 alone gives ×2; no `volatile` audit for -O2; interleaved lines when sequences overlap.
- Hypotheses: [CONFIRMED] each per "symptom when wrong" (no data shown).
- Fix / action: table values (e.g. TIM6 PSC 8999 ARR 9).
- Verification: none recorded here.
- Status: FIXED-UNVERIFIED (as documented)
- Limitations / residuals: -O2 audit deferred to week 13 (later done by H3b in P0:20/217).
- Contradictions: BR:39 TIM6 ARR 9 / PSC 8999 vs P0:65-67 TIM6 PSC 89 / ARR 999 (same 1 kHz, different values).
