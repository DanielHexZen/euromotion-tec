# Problem register (consolidated, 2026-12-07)

This register lists every problem the project documents record, discussed and documented, open or already fixed. It was consolidated from:

- the six raw extraction registers in `raw/` (spec §18.2, the phase documents, the ground-station documents, the Rev F concept),
- the list of fix commits in `raw/reg_commits.md`,
- this analysis's own checks (`VALIDATION.md`).

Duplicates across sources are merged, and every entry names its primary IDs. `python3 tools/xref.py --id <ID>` lists every place an ID occurs.

**Status values**

| Status | Meaning |
|---|---|
| **FIXED-V** | Fixed and verified on the vehicle (a run or bench measurement is recorded). |
| **FIXED-H** | Fixed in code; verified by host tests or SIL only, or not flashed. |
| **MITIGATED** | The symptom is controlled (procedure, parameter, filter); the cause remains. |
| **OPEN** | Not resolved. |
| **ACCEPTED** | A recorded deviation, or won't fix. |

The **RC** column points to the cluster in `ROOT_CAUSE_ANALYSIS.md`.

## A. Build, platform, timing (phase 0)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-01 | H2 tick-ISR timing failed at `-O0` (2.3–2.6 µs against 2 µs); earlier H1–H3 numbers void | `a17bfac`, D-32, REQ-NFR-01 | FIXED-V (Debug `-Og`, H2 passed) | – |
| P-02 | Possible lost tick / 1 ms late wake before WFI (review) | D-32 | FIXED-V (indirect: H2) | – |
| P-03 | Warnings in generated HAL; optimisation levels wrong | D-52, `8c4a225` | FIXED-V (Debug 0 warnings in CubeIDE) | – |
| P-04 | Headless CubeMX drops CSS; IWDG init call not generated | D-48, D-49 | FIXED-H (`.ioc`/USER CODE; not exercised) | – |
| P-05 | `PROBE` pin conflict; boot platform mismatch without a fault code; hard-fault record cannot hold PC/LR | D-23, D-25, D-26 | ACCEPTED (documented choices) | – |
| P-06 | Stale hard-fault record at first boot after a flash | D-26, `PHASE0_COMMISSIONING.md` | MITIGATED | – |
| P-07 | Halting the core leaves TIM1 PWM running (`F_TRACK_L` on resume); tick-rate warning | `PHASE0_COMMISSIONING.md` | OPEN (debug-only) | – |
| P-08 | Unexplained `CLEAR` answer during the §7 checks | `PHASE0_COMMISSIONING.md` | OPEN (not reproduced) | – |
| P-09 | One `D5000` run printed no `DONE` line | `PHASE0_COMMISSIONING.md` | OPEN (not reproduced) | – |
| P-10 | `I` output lost lines over the radio (128 B TX buffer); `I` cleared the CPU-load sums | D-28 | FIXED-V | – |
| P-11 | Release `-O2` build not run on the vehicle (H16, week 13) | REQ-ARC-04, `PHASE7_INTEGRATION.md` | OPEN | 7h |
| P-12 | ST-LINK enumeration with E5V power; USB plug resets the board; USB-C hub hides the ST-LINK | `PHASE0_COMMISSIONING.md`, `PHASE7_INTEGRATION.md` | MITIGATED (procedure) | – |

## B. Drive, wheel control, odometry (phases 0–1)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-13 | Baseline on old mechanics; old firmware fails the 2 mm gate itself; `D300` ends 1.4–2.0 mm short (SETTLE design) | D-53 | ACCEPTED | – |
| P-14 | `sync_max` > 3 mm on reversal and `W90`; `D-500` −4 % | D-53 | ACCEPTED (backlash unmeasured) | 6 |
| P-15 | `D1000` `sync_max` 2.3–3.8 mm | `PHASE0_COMMISSIONING.md` | FIXED-V (feedforward, 0.8–1.3 mm) | – |
| P-16 | Kick at start caused heading errors | D-18 | FIXED-V (breakaway feedforward) | – |
| P-17 | "Drives farther than commanded" | `PHASE0_COMMISSIONING.md` | FIXED-V (not reproduced after scale fix) | – |
| P-18 | Drift to the right (UMBmark type B) / wheel ratio | D-55, D-72 | MITIGATED (ratio from `D5000` drift) | 6 |
| P-19 | **H6 not passed**: caster swing at leg start; UMBmark 3.1–4.4°/corner | D-55, D-56, D-72, H6 | OPEN (caster service never done) | 6 |
| P-20 | Odometry calibrated on tiles only; not re-checked on the paving | `PHASE1_CALIBRATION.md` | OPEN | 6 |
| P-21 | Gear backlash not measured by `L` (P204/P205 = 0) | `PHASE1_CALIBRATION.md` | OPEN (deferred) | – |
| P-22 | Calib `out()` header truncation; K quantisation | D-47, D-54, `CALIB_README.md` | FIXED-V / ACCEPTED | – |
| P-23 | Battery divider unwired / `bat_ratio` unchecked | `PHASE1_CALIBRATION.md` | MITIGATED (wired 2026-11-17; old table stale) | – |
| P-24 | Bench rig: Ks against breakaway confusion; encoder sign and CPR differ from the vehicle | `BENCH_README.md` | OPEN (bench only, documentation) | – |
| P-25 | Encoder heading useless on paving (33° false turn on leg 1) | `PHASE7_INTEGRATION.md` | ACCEPTED (gyro heading by design) | 1 |

## C. IMU and EKF (phase 2)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-26 | LSM6DSV unobtainable, replaced by LSM6DS3 | D-42, OQ-1 | FIXED-V (WHO_AM_I) | – |
| P-27 | Real gyro bias 2.4 °/s: every ZUPT failed; `W90` over-corrected | D-66, `2a7f495` | FIXED-V | – |
| P-28 | First ZUPT after boot learnt the wrong bias (turn-on transient) | D-67 | FIXED-V | – |
| P-29 | Gyro x/y bias corrupted attitude and ZUPT acceptance; `ekf_zupt_floor` provisional | D-69 | FIXED-V (floor from the 40 min log, D-74; overnight log still listed) | – |
| P-30 | `W` correction turns ended without motion | D-68 | FIXED-V (1.0° tolerance, ramp) | – |
| P-31 | DRDY 820.85 Hz instead of 833 Hz | D-78 | ACCEPTED (criterion relaxed) | – |
| P-32 | Gyro scale 0.8 % high (32–36° over 10 turns) | D-65, `9f89270` | FIXED-V (`imu_gz_scale` 0.9907; `W` within 0.3 %) | 2 |
| P-33 | IMU SPI byte corruption (0.2 %, gyro y/z and temperature) | D-77, D-81, D-82 | MITIGATED (glitch filters); cause OPEN, A/B not recorded | 5 |
| P-34 | Temperature model not calibrated (`imu_tc1/tc2` = 0) | D-81 | OPEN (needs a cold warm-up log) | – |
| P-35 | Capture-set `bg` i16 saturation by the 2.4 °/s bias | D-80 | FIXED-H | – |
| P-36 | Console `r` count jump into the EKF; diverged EKF reaching guidance; DRDY latch could stop the stream | D-59, D-60, D-63 | FIXED-H | – |
| P-37 | Filter findings: F(3,4) at standstill, ZUPT window, slip detector speed, slip inflation in turns, back-shift, Ψ re-base | D-36 … D-45, D-62 | FIXED-H (host tests) | – |
| P-38 | Hard-mounted IMU: ≈ 0.18 °/s error while driving (vibration) | `PHASE7_INTEGRATION.md` | MITIGATED (velcro mount halved it) | 1 |
| P-39 | **Gyro offset while driving** (ZUPT-blind, 0.08 °/s) | D-97, D-108 | MITIGATED (`ekf_bg_drive` −1.31e-3; value weakly determined, V-5) | 1 |
| P-40 | Start bias with a single ZUPT (0.88 m on leg 1) | D-100 | FIXED-V (INIT 20 s, `ekf_bg_conv` 6e-5) | 1 |
| P-41 | HC-12 transmission corrupts the IMU (glitches, `b_g` jumps, roll/pitch run-off) | `0b04abd`, `PHASE7_INTEGRATION.md` | MITIGATED (USB logging; radio binary only on request); cause OPEN | 5 |
| P-42 | IMU board roll 5–8° on the soft mount | D-96, `NEXT_TESTS.md` | OPEN | 3 |

## D. ToF sensors and ground classification (phase 3)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-43 | Tilted-only lateral sensors cannot see faces or posts; sensor set reduced | OQ-10, D-46, D-70 | ACCEPTED (design change D-70/D-90) | – |
| P-44 | VL53L1X data-ready EXTI not used; spec entry corrected | D-73 | MITIGATED (polled) | – |
| P-45 | F2 range offset ≈ 17 mm | D-91 | FIXED-V (P608 0.017) | – |
| P-46 | S2 `lat_h` too small, classified the flat floor as DROP | D-91 | FIXED-V (then superseded by D-96) | 3 |
| P-47 | S2 saturated by sunlight (status 2); **H9b failed in sun** | D-91, H9b | OPEN (hoods, 30° mount; H9/H9b not repeated) | 3 |
| P-48 | S2 placement: D-15's 0.20 m puts the boundary in the blind zone; distance changed 0.436 → 0.50 → 0.538 → 0.367 m | D-15, D-85, D-91, D-95, D-96 | MITIGATED (course uses taped offsets); `course_rect10.c` unchanged | 3 |
| P-49 | Edge observation point assumed at the beam-axis footprint centre | D-85 (`gnd_edge_d` 0) | OPEN (needs H9b) | 3 |
| P-50 | S2/L1 mounting values wrong or mistyped (S2 side, L1 "17.2 mm") | D-95, `3a78a5e` | FIXED-H (`lat_y` depends on unmeasured `veh_w`) | 3 |
| P-51 | Flat path classified `EDGE_UP` after the remount (stale tilt/height) | D-96 | FIXED-H. **New: 158–162 mm still inconsistent with 30°/88 mm (V-5)**; LATCAL not run | 3 |
| P-52 | `F_GND_STALE` for S2 not implemented: interlock blind with a stale S2 | D-87, REQ-GND-04 | OPEN | – |
| P-53 | R3 reaction for `F_VL_BUS1/2` in AUTO not implemented | D-87 | OPEN | – |
| P-54 | Ground interlock with one sensor: left side only by the EKF bound | D-84, D-70 | MITIGATED (`gnd_ey_max` 0.15 `[MEASURE]`) | 1 |
| P-55 | H10 reflex gate not formally passed; stopping distances about ½ of the model; dark target detected late | D-83, H10, `PHASE3_SENSORS.md` | OPEN (criterion met in runs, checklist open) | 4 |
| P-56 | F1/F2 horizontal see the ground at ≈ 0.7 m → governor 0.25 m/s; F2 dropout once | D-100, `NEXT_TESTS.md` T3 | MITIGATED (`fwd_slow_range` 0.6); tilt-up OPEN | 4 |
| P-57 | `fwd` sensor delivering only rejected samples never went stale | `ec771a1` | FIXED-H | 4 |

## E. Guidance, mission, course (phases 3, 5, 7)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-58 | AUTO refused "course invalid": `par_init` after `msn_init` | `fc2457c` | FIXED-V | – |
| P-59 | Jardín survey: leg 4 misread (32.025 m); circuit did not close | D-94, `3e3c887` | MITIGATED (36.784 m, corner 3→4 89.48° by closure fit `[VERIFY]`) | 2 |
| P-60 | **Corner angles nominal (except 3→4), never measured** (survey F-12) | `course_jardin.yaml`, `COURSE_SURVEY.md` | OPEN (found by this analysis) | 2 |
| P-61 | **45° corner "turns too far" (≈ 4°)**; AUTO ended 1.19 m right after leg 2 | `NEXT_TESTS.md` T4, `PHASE7_INTEGRATION.md` | OPEN (cause not identified; gyro scale rejected by the `W` test) | 2 |
| P-62 | Degraded slow-down stretched leg 3 to 150 s | D-98 | FIXED-H (P808 0.30; SIL keeps 0.20) | 1 |
| P-63 | **Leg-1 residual drift** (8/32, 40/105, 30 mm; then 15/45/70/130 mm) | D-100, D-108, D-109 | MITIGATED (`ekf_bg_drive`, `odo_crab`; not verified with independent runs, V-5) | 1 |
| P-64 | Start alignment by eye gave most of the right drift | `PHASE7_INTEGRATION.md` | MITIGATED (bar procedure; its accuracy not measured) | 1 |
| P-65 | Right drift onto the raised rubber joint tripped the interlock (0x11) on leg 3 | D-101, `67ebc15`, `094a35a` | FIXED-H (expected edge, 10σ edge gate; not flashed) | 1, 3 |
| P-66 | **Jardín SIL fails** (corner re-estimate → bound trip on leg 6; 5/12 seeds; true error 0.8–1.9 m when relaxed) | D-98, V-1 … V-4 | OPEN | 1 |
| P-67 | SIL waypoint errors 10–17 cm; the 5 cm target not met | D-44, D-86 | ACCEPTED (gate 20 cm) | – |
| P-68 | Landmark (bins) out of L1 reach (1.285 m against `lat_r_max` 1.2 m); L1 offset unmeasured | `PHASE7_INTEGRATION.md` | OPEN | – |
| P-69 | Bin face read as `EDGE_UP` by S2 → masking near landmarks | D-90 | FIXED-H (`lat_en` 0 by default) | – |
| P-70 | Person near the right side triggers S2 `EDGE_UP` and L1 | `PHASE7_INTEGRATION.md` | MITIGATED (procedure) | 3 |
| P-71 | Console dead-man for `M`: 2 s (old §9) against 0.5 s (REQ-MSN-03) | D-87 | FIXED-H (0.5 s implemented, §9 updated) | – |
| P-72 | SIL `MAX_SEG` 16 overflow with the 17-segment course (ASan) | `af59593` | FIXED-H | – |
| P-73 | `-Wsign-compare` in `turn_at_edge` broke the ARM build (GCC 13) | `7aa5800`, `bbc16ad` | FIXED-H (host flags aligned) | – |

## F. Obstacles and evasion (phase 6)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-74 | EVADE entry against reflex exit: the literal spec table ends every evasion in the first tick | `PHASE6_OBSTACLES.md` | FIXED-H | 4 |
| P-75 | Evasion stand-off too small (box touched); corridor too narrow | `PHASE6_OBSTACLES.md`, P758 | MITIGATED (P758 still "[DECIDE] D-6xx") | 4 |
| P-76 | Evasion to the left impossible with one ground sensor; the D entry the phase-6 doc asks for not found | `PHASE6_OBSTACLES.md`, D-70 | MITIGATED (right only) | 4 |
| P-77 | F1/F2 st 4/7 treated as unknown → `F_FWD_STALE` indoors | D-102 | FIXED-V (classroom) | 4 |
| P-78 | Stop-wait-back-off before every evasion not wanted for the demo | D-103 | FIXED-H (`evd_fly_range`, default 0) | 4 |
| P-79 | Flying evasion hangs beside the box (phantom st 0 readings, endless hold) | D-104 | MITIGATED (`evd_blk_s` 3 s ends the hold, not the phantom) | 4 |
| P-80 | Phantom near readings with a far target's signal | D-105 | FIXED-H, **default off** (P639 0, P640 `[MEASURE]`) | 4 |
| P-81 | **Jump-filter hole**: the first finite sample after a free one is not checked | D-104 item 2, `fwd.c:45` | OPEN (V-7) | 4 |
| P-82 | EVADE → DRIVE hand-over 0.2 m off the path → interlock | D-106 | FIXED-H | 4 |

## G. Telemetry, radio, ground station (phases 4, 7)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-83 | `CAP_DATA` frame larger than the radio payload; events do not fit behind `TELEM_FAST` at 9600 Bd | D-33, D-34, D-35 | FIXED-H / MITIGATED | – |
| P-84 | HC-12 overheating on 3.3 V; CH003 no link | D-71 | FIXED-V (5 V, CH001, P8) | 5 |
| P-85 | 19200 Bd set before H11 (deviation from D-35) | D-51 | ACCEPTED | – |
| P-86 | Phase-4 spec gaps (fields, units, `CAPDUMP` not written) | D-80, D-88, D-89 | FIXED-H (H11b/H11 open, not flashed) | – |
| P-87 | Radio drops characters/`POSE` lines outdoors | D-92, D-99 | MITIGATED (USB logging) | 5 |
| P-88 | Two builds both report fw 0.4 | D-107 | FIXED-H (0.7 from the next flash) | – |
| P-89 | GUI: End-session dialog missing; Mac sleep lost frames; resume with the old pose turned 25° off; `evd_en` dropped after NRST; `ACK 5` in FAULT; first uplink frame after `BIN` lost | `GS_GUI.md`, `343779f`, `2b998c7`, `3c4cdce`, `d56915e`, `a181ba9` | FIXED-H (GUI self-test); several used on 2026-12-03/04 | – |
| P-90 | Parameters RAM-only; `com1_mode` read once at boot | D-7, `GS_GUI_PLAN.md` | ACCEPTED | – |

## H. Process, documentation, traceability (found by this analysis unless noted)

| ID | Problem | Refs | Status | RC |
|---|---|---|---|---|
| P-91 | Host gate `make -C test` red on `main`; `CLAUDE.md` says green | V-1, V-2 | OPEN | 7a |
| P-92 | Vehicle track ran ahead of open gates (H6, H9, H9b, H10, H11b, H12) | D-56, D-80, D-93, D-103 … D-106 | OPEN (decision needed) | 7b |
| P-93 | History rewritten; phase-5/6 commits cited in the docs lost; phase-3/4 commits only on their branches | V-6 | OPEN | 7c |
| P-94 | D-IDs renumbered (D-63→70, D-80→81, GUI D-100→102→104→107) | `b0df1d5`, `8a2d96a`, `GS_GUI_PLAN.md` | OPEN (no rule) | 7d |
| P-95 | Stale or contradicting documents (X-1 … X-19; X-8 and X-18 withdrawn) | `CLAIMS_REVIEW.md` §3 | OPEN | 7e |
| P-96 | 101 of 184 REQ-IDs not named in a test (pure-module gaps: DRV-08, EKF-07a/08, GND-04, MAP-02/04, PAR-02/05, WHL-02/03, IMU-02/04/06) | V-8 | OPEN | 7f |
| P-97 | Host tests and SIL never exercise `ekf_bg_drive`/`odo_crab` | `test/Makefile` | ACCEPTED (design), blind spot | 7g |
| P-98 | Spec §18.2 rows D-50 … D-56 out of order; OQ-1 closed but still listed; H3b has no §15 row | V-8, X-13 | OPEN (editorial) | – |
| P-99 | Concept Rev F risks: H-bridge truth table "resolved" while its OUT columns are still `[MEASURE]`; pin conflicts | `CONCEPT_REV_F_CHANGES.md` | MITIGATED / OPEN | – |

## Summary by status

Counts for P-01 … P-99. Entries with a split status are counted once, by their main status.

| Status | Count |
|---|---|
| FIXED-V | 20 |
| FIXED-H | 21 |
| MITIGATED | 21 |
| OPEN | 27 |
| ACCEPTED | 10 |

Only 20 of 99 problems are fixed **and** verified on the vehicle. The FIXED-H entries include most of the December changes (D-101, D-103, D-105, D-106, D-107). For none of them is a vehicle result after the change recorded. The classroom runs show that a build with D-103 was on the vehicle on 2026-12-03, so the `CLAUDE.md` note "flashed up to `228c37e`" is incomplete. Which commit was flashed for which run is not recorded for every run.

The counts are produced by `python3 docs/analysis/checks/count_register.py` and checked against the table above.
