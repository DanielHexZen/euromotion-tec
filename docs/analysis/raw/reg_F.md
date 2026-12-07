> **Raw extraction, not reviewed.** Produced by a subagent from: PHASE5/6/7, COURSE_SURVEY, INTEGRATION_BRIEF_PHASE7_EN, GS_GUI(_PLAN), CONCEPT_REV_F_CHANGES (schema: `schema.md`). Statuses and contradictions here are the extractor's reading; the reviewed results are in `../PROBLEM_REGISTER.md` and `../CLAIMS_REVIEW.md`, and claims found wrong are listed in `../CLAIMS_REVIEW.md` §4.

# Problem register F (phase 5/6/7 docs, course survey, GS GUI, concept Rev F)

Line refs: P5=docs/PHASE5_COURSE.md, P6=docs/PHASE6_OBSTACLES.md, P7=docs/PHASE7_INTEGRATION.md, CS=docs/COURSE_SURVEY.md, IB=INTEGRATION_BRIEF_PHASE7_EN.md, GP=docs/GS_GUI_PLAN.md, GG=docs/GS_GUI.md, RF=docs/CONCEPT_REV_F_CHANGES.md.

### RUN refused "course invalid" (init order)
- Sources: P7:43; commits 6f69484 (introduced), fc2457c (fix)
- Phase / date: 7, 2026-12-01/02
- Observation: `RUN` refused "course invalid": `msn_init` validated the course before `par_init` (`drv_v_max` 0).
- Hypotheses: init order msn_init before par_init [CONFIRMED, stated as cause, no log named]
- Fix / action: reorder, `fc2457c`
- Verification: none recorded (later AUTO runs worked)
- Status: FIXED-VERIFIED (implicit: AUTO runs followed)
- Limitations / residuals: none
- Contradictions: none

### HC-12 radio transmitting corrupts the IMU
- Sources: P7:44, P7:70; GG:46; GP:55 (G-27); GG:230-238
- Phase / date: 7, 2026-12-02
- Observation: transmitting HC-12 (`a` over radio) causes IMU glitches, `b_g` jumps and re-opens, roll/pitch run off; plugged in but silent: no effect.
- Hypotheses: supply spikes (add 220-470 uF, `AT+P4`) [OPEN]; firmware (USART1 and SPI1 on DMA2) [OPEN]; no test of either recorded
- Fix / action: process mitigation only: log over USB; GUI leaves radio in text unless ticked (G-27: radio BIN and `com1_mode` opt-in, permanent warning, Gates read USB, Start AUTO dialog). `com1_mode` 901 default 0 (D-93). "Fix the HC-12 interference before H11b" in Next list.
- Verification: none recorded for a hardware/firmware fix
- Status: MITIGATED
- Limitations / residuals: H11b radio steps 4-7, 9 need the radio on (bench, wheels free); no BENCH/AUTO with radio binary
- Contradictions: none (D-93 default 0 vs phase 4 default 1: see GP:12-13)

### Hard-mounted IMU gyro error on the ground (vibration)
- Sources: P7:45; D-97, D-108 (P7:64)
- Phase / date: 2 follow-up / 7, 2026-12-01/02, 2026-12
- Observation: about 0.18 deg/s gyro error while driving (hard mount), wheels lifted <= 0.02 deg/s; velcro mount halved it; remaining 0.08 deg/s.
- Hypotheses: vibration through hard mount [UNTESTED-ASSUMED mechanism; lifted-wheel comparison is the evidence]
- Fix / action: velcro mount; remaining as `ekf_bg_drive` (523); D-97; later `ekf_bg_drive` -1.4e-3 -> -1.31e-3 rad/s from three clean AUTO leg-1 runs (D-108, spec 1.51)
- Verification: `D5000` afterwards: EKF within 6-8 mm of taped offset; expected leg-1 offset at 16 m within about +-12 mm
- Status: MITIGATED
- Limitations / residuals: IMU board soft mount tilted up to roll 5-8 deg (fix level; roll enters S2 height, REQ-LAT-07)
- Contradictions: none

### Start bias on leg 1 (ZUPT after reset too short)
- Sources: P7:46; D-100
- Phase / date: 7, 2026-12-01/02
- Observation: one ZUPT after reset gave 0.88 m right on leg 1; >= 20 s standstill gave 0.16-0.28 m.
- Hypotheses: gyro bias not converged after short standstill [CONFIRMED by the 20 s comparison]
- Fix / action: D-100 INIT 20 s, sigma_bg 6e-5
- Verification: runs with >= 20 s standstill 0.16-0.28 m (not a gate)
- Status: FIXED-VERIFIED (partial; residual remains, see crab / alignment)
- Limitations / residuals: D-100 numbering clash with the GUI branch (see contradictions)
- Contradictions: GP:128-129 "the team's D-100 stays... commit messages of this branch that say D-100 mean the ground-station decision" (GUI decision is D-107): ambiguous D-100 in commit history

### Start alignment by eye
- Sources: P7:47
- Phase / date: 7, 2026-12-01/02
- Observation: eye alignment gave most of remaining right drift; wheels against a straight bar: 8/32 mm and 40/105 mm at 8/16 m (residual drift 0.004-0.007 deg/s, <= 0.2 deg alignment).
- Hypotheses: misalignment at start [CONFIRMED by bar vs eye comparison]
- Fix / action: procedure: align wheels on a bar every run
- Verification: numbers above
- Status: MITIGATED (procedure)
- Limitations / residuals: still 40/105 mm in one run
- Contradictions: none

### Constant crab on leg 1 (odo_crab)
- Sources: P7:66; D-109 (spec 1.52); CLAUDE.md-level mention
- Phase / date: 7, 2026-12-04 (`new-p-test`, `d56915e`)
- Observation: leg 1 taped 15/45/70/130 mm right at 2/4/8/16 m, linear: constant crab about 0.48 deg the gyro cannot see.
- Hypotheses: cross slope [REJECTED: none visible]; start jolt in EKF heading [REJECTED: none]; alignment [REJECTED: straightedge used]; unspecified physical crab (drivetrain/odometry) [UNTESTED-ASSUMED]
- Fix / action: new parameter 207 `odo_crab` = -8.4e-3 rad in EKF prediction and `nav`; settable at standstill `Podo_crab=<rad>`
- Verification: planned: leg 1 at 4/8/16 m again, expect within run-to-run spread +-25 mm at 16 m; not recorded. Not flashed.
- Status: FIXED-UNVERIFIED
- Limitations / residuals: cause unexplained
- Contradictions: P7:64 (D-108) says leg-1 offset within +-12 mm; P7:66 same leg 1 shows 130 mm at 16 m on 2026-12-04 (different dates; fix for latter is D-109)

### 45 degree corner turns too far / gyro scale
- Sources: P7:48, P7:70; imu_gz_scale 402
- Phase / date: 7, 2026-12-01..03
- Observation: `W` stops up to 1 deg short (tolerance, console only); gyro scale within about 0.3 % in the `W` test; in AUTO the 45 deg corner still turns too far (team, qualitative). Run 2026-12-03: leg 2 ended 1.19 m right of the turning point; "45 deg corner about 4 deg too far or carried offset" (CLAUDE.md).
- Hypotheses: gyro scale error (`imu_gz_scale`) [OPEN; `W` test contradicts a 9 % error]; carried offset from earlier leg [OPEN]
- Fix / action: planned: measure leg-2 heading at 4 m and 8 m, then `imu_gz_scale` 402 = 0.9907*(1+delta/45deg); tape leg 2 at 0/4/8 m first
- Verification: none recorded
- Status: OPEN
- Limitations / residuals: only qualitative
- Contradictions: P7:70 "the W test contradicts a 9 % scale error" vs P7:48 "gyro scale within about 0.3 % in the W test" (consistent, but the 9 % figure origin is not stated here)

### Wheel-difference heading useless on paving (encoders)
- Sources: P7:49
- Phase / date: 7, 2026-12-01/02
- Observation: leg 1: 128 mm = 33 deg of false turn from encoder difference; distance fine (0.3 %).
- Hypotheses: wheel slip/paving [UNTESTED-ASSUMED]
- Fix / action: heading from gyro only "as designed"
- Verification: n/a
- Status: WONTFIX (design already so)
- Limitations / residuals: none
- Contradictions: none

### Degraded speed worsened leg 3 (REQ-MSN-04)
- Sources: P7:50, P7:30; D-98
- Phase / date: 7, 2026-12
- Observation: degraded 0.20 m/s on leg 3 made time-integrated error worse.
- Hypotheses: drift scales with time [UNTESTED-ASSUMED, stated]
- Fix / action: D-98 degraded speed 0.30 m/s
- Verification: SIL "at 0.30 m/s the corner re-estimate trips gnd_ey_max" (see next)
- Status: FIXED-UNVERIFIED
- Limitations / residuals: P7:30 SIL finishes "at the old 0.20 m/s degraded speed" (D-98, D-100)
- Contradictions: P7:50 says D-98 sets 0.30 m/s; P7:30 says SIL runs at the old 0.20 m/s degraded speed: SIL not updated or by design, unclear

### Corner re-estimate trips gnd_ey_max -> RECOVER / 0x11
- Sources: P7:51, P7:30, P7:62; GG:192; GP:131; D-98
- Phase / date: 7, SIL 2026-12, "maybe" Auto-test2 leg 4
- Observation: ZUPT at a corner shifts EKF pose by about 0.2 m; next leg can start above `gnd_ey_max` 0.15 m -> `RECOVER`, fault 0x11. Jardin SIL fails at head `ae07406`, fault 0x11 at about 517 s. Pass rate seeds 101-130: old table 10/30, new 18/30; failure in every case is D-98 corner re-estimate on legs 5/6; seed 12345 passes.
- Hypotheses: corner ZUPT pose shift about 0.2 m [CONFIRMED in SIL; vehicle only "maybe"]
- Fix / action: proposed: skip the bound in the first metre after a TURN (not implemented)
- Verification: none
- Status: OPEN
- Limitations / residuals: `make -C test` cannot confirm a regenerated course until resolved (GG:192)
- Contradictions: P7:62 "seed 12345 passes" vs GG:192 "jardin SIL still fails at ae07406" (different seed/commit; unclear)

### Slow-zone governor from F1/F2 seeing ground; F_FWD_STALE; F2 dropout
- Sources: P7:53; D-100 `fwd_slow_range` 0.6
- Phase / date: 7, 2026-12-01/02
- Observation: F1/F2 91 mm high, horizontal; lower ROI edge sees ground at about 0.7 m -> governor 0.25 m/s; both status 7 near the joint -> `F_FWD_STALE`; F2 drops out ("no result").
- Hypotheses: ROI sees ground [CONFIRMED by 0.7 m geometry statement]; F2 connector fault [OPEN: "check connector"]
- Fix / action: `fwd_slow_range` 0.6 (D-100); tilt both up about 5-6 deg (planned, not done)
- Verification: none recorded
- Status: MITIGATED
- Limitations / residuals: F2 dropout unresolved; tilt pending
- Contradictions: none

### S2 sees raised rubber joint as EDGE_UP on leg 3 (interlock 0x11)
- Sources: P7:52, P7:60, P7:62, P7:70; GG:182-192; D-84, D-96, D-101 (094a35a, 67ebc15)
- Phase / date: 7, 2026-12-01..04
- Observation: S2 (88 mm/30 deg, reads PATH at 155-168 mm) saw raised rubber joint as `EDGE_UP`, never `GRASS`; 2026-12-03 `auto-test-3` (857f80d): leg 3 again `F_GND_INTERLOCK` at the joint. Leg 1 ended 180 mm right, leg 2 1.19 m right, both unseen by EKF.
- Hypotheses: raised joint is a real raised edge not an interlock case [CONFIRMED conceptually]; wrong lateral offset `w_right` pulls pose sideways [OPEN: `w_right` still default 0.60 m in course_jardin.yaml per GG:182; taped offsets 2.000/2.085/1.285 m exist in P7:58]
- Fix / action: D-101 expected raised edge on surveyed boundary (edge update with `ekf_gate_edge` 524 10 sigma, path shifted `msn_edge_bias_m` 0.20 m, `msn_edge_psi_max` 20 deg, `msn_edge_t_max` 3 s); leg 3 split with taped offsets (grass 2.000 m, joint 2.085 m, bins 1.285 m); not flashed
- Verification: SIL with raised edge passes 7 of 7 seeds; but jardin SIL world has no edges (0 edge events) and places boundaries at S2 distance, so checks table only (P7:62); vehicle check planned ("EKF e_y jumps up to about 1.7 m, steers left; RECOVER if ekf_rej, heading >20 deg or contact >3 s")
- Status: FIXED-UNVERIFIED
- Limitations / residuals: spurious EDGE_UP (a foot) can pull estimate by its innovation; edge offsets D-96 "still to measure"; D-15 path offset for S2 open (0.436 m D-85 in CLAUDE.md vs 0.367 m P5:51, P7:9 vs 0.20 m)
- Contradictions: P7:58 says offsets taped 2026-12-03 but GG:182 (same day) says `w_right` not measured (stale); P5:51 S2 offset 0.367 m vs CLAUDE.md 0.436 m

### Person near right side triggers S2 EDGE_UP and L1
- Sources: P7:54; GG:187-ish
- Phase / date: 7, 2026-12
- Observation: a person at 0.36 m on the right triggered S2 `EDGE_UP` and L1; L1 horizontal mostly status 2.
- Hypotheses: person seen as edge [CONFIRMED by observation]
- Fix / action: procedure: keep people >= 0.5 m off the right side
- Verification: none
- Status: MITIGATED
- Limitations / residuals: no firmware defence
- Contradictions: none

### USB plug resets board / ST-Link hidden by hub
- Sources: P7:56; GG:62, GG:68; GP (G-2)
- Phase / date: 7, 2026-12-01/02, classroom 2026-12-04
- Observation: plugging USB resets the board (reset 0x02); USB-C hub hid the ST-Link; classroom 2026-12-04: three NRST resets, cause 0x02, from USB cable or reset button.
- Hypotheses: DTR/RTS handling on port open [OPEN: "check the DTR/RTS handling"]; cable/reset button [UNTESTED-ASSUMED]
- Fix / action: direct cable; `screen` quit with Ctrl-A k; GUI detects reset, drops cached params and restarts plots; apply preset again (params RAM only)
- Verification: none recorded
- Status: MITIGATED
- Limitations / residuals: parameters lost at every reset
- Contradictions: none

### Mac sleep lost frames
- Sources: GG:27
- Phase / date: GUI, 2026-12-03
- Observation: Mac slept 60 s during leg 3, frames lost, host clock stood still while vehicle time ran.
- Hypotheses: OS sleep [CONFIRMED]
- Fix / action: `caffeinate -dims` while GUI open
- Verification: none recorded
- Status: MITIGATED
- Limitations / residuals: closing the lid still sleeps
- Contradictions: none

### GUI End-session label dialog missing; log stayed in .tmp
- Sources: GG:10; GP (label asked at end, G-10)
- Phase / date: GUI first vehicle use, 2026-12-03 (AUTO run, build 857f80d)
- Observation: dialog did not appear on macOS, window closed; log stayed in `.tmp_191200` with empty `event.csv`/`hello.csv` (buffered).
- Hypotheses: Tk dialog on macOS [UNTESTED-ASSUMED]
- Fix / action: label field instead of dialog, close saves, 2 s flush; CSVs rebuilt from `raw.bin` with `gs_log.py --file` (`tools/data/2026-12-03/auto-run-1/`)
- Verification: none recorded beyond rebuild
- Status: FIXED-UNVERIFIED
- Limitations / residuals: "Not run on real ports yet" (GG:230) contradicts first use
- Contradictions: GG:230 "Not run on real ports yet" vs GG:9 "first use on the vehicle 2026-12-03 over USB"; GP:3 "not yet used on real ports"

### Start AUTO resumes with old pose (resume vs restart)
- Sources: GG:148; D-87
- Phase / date: GUI field test 2026-12-03
- Observation: carried back to start and resumed at 10 m / -25 deg, vehicle drove off to the left.
- Hypotheses: `MODE AUTO` alone resumes with old pose [CONFIRMED]
- Fix / action: GUI sends MODE IDLE first when from paused/running AUTO; dialog reminds 20 s standstill, bar, radio not binary
- Verification: none recorded
- Status: MITIGATED
- Limitations / residuals: GUI-side only
- Contradictions: none

### Stationary-only parameter refused silently (evd_en)
- Sources: GG:68
- Phase / date: GUI, classroom 2026-12-04
- Observation: an old frame (text port, last run) blocked `evd_en` silently.
- Hypotheses: stale frame treated as moving [CONFIRMED]
- Fix / action: refuse only when last frame younger than 2 s
- Verification: none recorded
- Status: FIXED-UNVERIFIED
- Limitations / residuals: none
- Contradictions: none

### HELLO cannot distinguish builds by version
- Sources: GP:12-14; D-107, G-2, G-3
- Phase / date: GUI, 2026-12-03
- Observation: phase 4 and phase 7 both report `APP_VERSION "0.4-phase4"`; flashed build `24ce55e-dirty`; `7019e63` (fw 0.1-phase0) has no binary protocol.
- Hypotheses: n/a
- Fix / action: discriminate by `git_hash` (`%07x`, `strtoul` drops leading zero, 8 digits tried); G-3 version `0.7-phase7`, `APP_FW_MINOR 7` from next flash
- Verification: `gs_gui.py --selftest` (G-14)
- Status: FIXED-UNVERIFIED (version bump not flashed)
- Limitations / residuals: DIRTY build catalogue may mismatch; unknown hash needs manual choice
- Contradictions: GG status: "phase 7 reports fw 0.7 from the next flash" vs GP:12 both say 0.4 (consistent: pre-flash)

### Parameters RAM-only; com1_mode read once at boot
- Sources: GP:15-16; GP (G-4); D-93
- Phase / date: GUI, 2026-12-03
- Observation: `P901=1` at run time does not switch the radio and is lost at reset.
- Hypotheses: n/a (design fact)
- Fix / action: `BIN` console line switches now; `P901` only for builds that store parameters
- Verification: selftest
- Status: MITIGATED
- Limitations / residuals: every reset loses all parameter changes (presets)
- Contradictions: GP:34/G-4 deviation: GUI sets com1_mode only if it reads 0 (deviation at GP:99)

### Telemetry lacks per-sensor VL ranges; `a` line not parsed
- Sources: GP:17-21, GP (G-7), Capture section
- Phase / date: GUI, 2026-12-03
- Observation: `TELEM_FAST` has no range per VL sensor; per-sensor ranges only from capture set 3 `VL` (`FEAT_CAPTURE`); `a`-line parser planned then decided not to parse.
- Hypotheses: n/a
- Fix / action: not parsed; `fwd`, `gnd` in CSV only
- Verification: n/a
- Status: WONTFIX
- Limitations / residuals: capture data not plotted in GUI; text sent to a COM_BINARY port is dropped (`con_printf`) so `WP` line reaches text port only
- Contradictions: GP:5 plan said "a-line parser (G-14)" test vs G-7 "not parsed" (decided 2026-12-03)

### Radio dropping POSE lines (128-byte TX buffer)
- Sources: CS:53-62; D-92
- Phase / date: 3/5 survey prep, 2026-11-29
- Observation: status plus `POSE` about 130 bytes every 250 ms exceeds the 128-byte radio TX buffer; radio drops POSE lines when the status line is long.
- Hypotheses: buffer size [CONFIRMED by arithmetic, no log]
- Fix / action: procedure: log over USB
- Verification: none recorded
- Status: MITIGATED
- Limitations / residuals: notes without leading `#` can become commands (`WP1` read as `W`, `RUN` starts AUTO); console answers ERR unknown intentionally
- Contradictions: none

### Drive-log drift limits landmark positions (survey)
- Sources: CS:68-69
- Phase / date: 5, 2026-11
- Observation: expect about 1-2 m drift over the circuit in BENCH (no aiding).
- Hypotheses: n/a
- Fix / action: tape survey authoritative, drive log only shape/headings; GP:63 mapper measures distance from leg start
- Verification: n/a
- Status: MITIGATED
- Limitations / residuals: not usable for landmark positions
- Contradictions: none

### Host-only SIL waypoint errors without landmarks
- Sources: P5:32; D-86
- Phase / date: 5, 2026-11
- Observation: without landmarks SIL waypoint errors 10-17 cm (unobserved start heading and along-track scale); with landmarks 0.3 to 4.7 cm (SIL world values).
- Hypotheses: unobserved heading/scale [CONFIRMED as the observability argument, D-86]
- Fix / action: landmark updates `msn_aid_landmarks` (D-90), `t_lm_aid`
- Verification: SIL only; not a vehicle result
- Status: FIXED-UNVERIFIED
- Limitations / residuals: H8 pushed, H12 open; landmarks 681 L1 offset unmeasured
- Contradictions: P7:62 vs P5:32: none

### Bins landmark out of L1 reach
- Sources: P7:68; P5:24; D-90; params 653, 680-682
- Phase / date: 7, 2026-12-04
- Observation: bin face 1.285 m from path, beyond `lat_r_max` 653 (1.2 m): `lat_begin_segment` marks it unusable; L1 at `lm_x`/`lm_y` default 0 = vehicle centre, not measured; leg-4 side face (0.53 m) unusable; fit needs >= 1.0 m of 1.4 m face.
- Hypotheses: n/a
- Fix / action: plan: read L1 with `VL` at bins (valid st 0 at about 1.3 m?), measure L1 offset into 681, raise 653 live to distance + 0.25 m
- Verification: SIL (jardin, 3 seeds, ideal L1, 653 = 1.6): one heading and one face update accepted, runs pass; vehicle none
- Status: FIXED-UNVERIFIED (open before use)
- Limitations / residuals: needs `lat_en` 1 and flash; first vehicle use of phase 5
- Contradictions: none

### S2 vs bin face: EDGE_UP at bins and masking
- Sources: P5:23, P5:49; GG:187-ish; D-90, `lat_gnd_mask` 674
- Phase / date: 5, 2026-11-29
- Observation: S2 reads a bin face as `EDGE_UP` (interlock would trip)
- Hypotheses: n/a
- Fix / action: `lat_gnd_mask` masks S2 near bin windows; `bnd_right: none` under bins by default (G-28)
- Verification: `t_lat_tilt`, SIL, replay (host)
- Status: FIXED-UNVERIFIED
- Limitations / residuals: only with `lat_en` 1
- Contradictions: none

### EKF D-15 path offset for S2 undecided
- Sources: P5:51; P7:9; CLAUDE.md; D-15, D-85, D-95, D-96
- Phase / date: 5/7, 2026-11/12
- Observation: S2 path offset 0.367 m with `lat_y` 0.215 m (D-95) and S2 at 30 deg/88 mm (D-96) vs 0.20 m.
- Hypotheses: n/a
- Fix / action: none yet; decides placement of landmarks and boundary in course yaml
- Verification: none
- Status: OPEN
- Limitations / residuals: `lat_y` 0.215 m [VERIFY]
- Contradictions: CLAUDE.md says 0.436 m (D-85); P5:51/P7:9 say 0.367 m

### Backlash and EST_MT not wired / unmeasured
- Sources: P5:19-20, P5:52; REQ-ENC-04, REQ-ENC-05; D-47
- Phase / date: 5, 2026-11-29
- Observation: motor-side encoders cannot see gear backlash (D-47); `odo_backlash_l/r` (204/205) stay 0 [MEASURE]; `EST_MT` not wired, `WHL_SPEED_EST` does not exist; M/T error at 10 mm/s about +-8 %.
- Hypotheses: n/a
- Fix / action: implemented on host, default unchanged; values from H12/UMBmark if at all
- Verification: `t_backlash`, `t_enc_est` host only
- Status: FIXED-UNVERIFIED
- Limitations / residuals: no vehicle run
- Contradictions: none

### OQ-12(4) L1 distance mode/ROI, vl_tb_ms, ROI zones vs reflex latency
- Sources: P5:50; P6:52-54 (ROI), P6:17-ish; D-73; REQ-FWD-02
- Phase / date: 5/6, 2026-11-29
- Observation: three ROI zones at 20 ms budget give a new range per zone every 60 ms, close to the 70 ms limit; ROI change without restart, which result carries new zone, SPAD centres 167/199/231, half angle 0.118 rad all [VERIFY]
- Hypotheses: none tested on hardware [OPEN]
- Fix / action: `FEAT_FWD_ZONES` 0 default; `vl_tb_ms` stays [VERIFY]
- Verification: ARM compile only
- Status: OPEN
- Limitations / residuals: not flashed
- Contradictions: none

### EVADE entry vs reflex exit (spec table literal ends every evasion in first tick)
- Sources: P6:27; REQ-EVD-02/03, spec 7.21
- Phase / date: 6, 2026-11-29 (host)
- Observation: OBST_WAIT needs reflex set, EVADE exits on reflex, fwd clears latch after 0.5 s free: literal table ends evasion in first tick.
- Hypotheses: spec table inconsistency [CONFIRMED by analysis]
- Fix / action: EVADE ignores latched reflex; obstacle inside swept width closer than `d_stop` holds v at 0 while nav keeps turning; `OBST_STOP` if turned > 60 deg (`MSN_EVADE_PSI_MAX` [DECIDE]); proposed D entry, not in spec yet
- Verification: `t_msn`, SIL evasion scenario (host)
- Status: FIXED-UNVERIFIED
- Limitations / residuals: no D entry at doc time; P7:23 lists as open D entries
- Contradictions: none

### Evasion stand-off too small (box touched)
- Sources: P6:28; param 758 `evd_back_m`
- Phase / date: 6, 2026-11-29 (SIL)
- Observation: reflex stops about 0.2 m before obstacle; lateral profile (0.15 m/s sideways at 0.25 m/s ahead) needs about 0.8 m for 0.5 m; SIL box touched in 4 of 6 seeds without back-off.
- Hypotheses: insufficient run-up [CONFIRMED by SIL seeds]
- Fix / action: `evd_back_m` 758 [DECIDE] default 0; SIL sets 0.8 m; alternatives: start during approach in slow zone, or turn-drive-turn. Classroom preset `classroom: evade (D-106)` 759 1, 751 0.05, 753 0.2, 754 0.2, 755 0.2, 756 0.5, 760 0.8 (GG:83)
- Verification: SIL; D-106 classroom tests: none recorded
- Status: MITIGATED
- Limitations / residuals: default 0 = spec as written
- Contradictions: P6:28 param 758; GG:83 preset uses 760 0.8 (parameter 760 vs 758 for back-off: unclear / possibly renumbered)

### Corridor too narrow for evasion margins
- Sources: P6:29
- Phase / date: 6, 2026-11-29
- Observation: spec margins 0.175 + 0.10 + 0.10 = 0.375 m leave no free value for a 0.60 m corridor (rect10 leg 1); evasion needs w > 0.60 m plus obstacle half width.
- Hypotheses: n/a
- Fix / action: SIL widens leg 1 to 1.0 m; 0.6 m box scenario stays in OBST_WAIT by EVD_BLOCKED
- Verification: SIL
- Status: MITIGATED
- Limitations / residuals: real course corridor widths not checked here
- Contradictions: none

### Evasion to the left impossible with one ground sensor (D-70)
- Sources: P6:30, P6:52; REQ-EVD-02; D-70, D-84
- Phase / date: 6, 2026-11-29
- Observation: left side always `GND_UNKNOWN`.
- Hypotheses: n/a
- Fix / action: evasion goes right only; left limited by EKF cross-track `gnd_ey_max`? (proposal, undecided); right `GND_NOMINAL` freezes `y_off`
- Verification: host
- Status: MITIGATED
- Limitations / residuals: needs D entry
- Contradictions: P6:30 implemented right-only vs P6:52 "the code must not decide silently" (decision pending)

### Phase 6 interfaces/merge risk
- Sources: P6:31, P6:54; IB:5-27; P7:11
- Phase / date: 6/7, 2026-11-29/30
- Observation: both phase 5 and 6 branches change `msn.c`, `par_table.h`, `test/Makefile`; phase 6 branch lacks phase 5 and phase-3 updates; applied 7f8096d content to working tree.
- Hypotheses: n/a
- Fix / action: merge order phase5 then phase6 on `phase7-integration` (0837beb, 8c2a63b, 292aa9a); IB conflict rules (parameter IDs unique, REQ-PAR-05, spec D-88..D-92 sorted)
- Verification: `make -C test` green, SIL; done 2026-11-30
- Status: FIXED-VERIFIED (host)
- Limitations / residuals: `FEAT_*` replaced by parameters (D-93, deviation from CLAUDE.md rule)
- Contradictions: P6:9 phase 6 branch "not phase 5" vs IB; resolved

### Schedule: H12/H16 due week 13 before gates run
- Sources: P7:92; P5:3, P6:4
- Phase / date: 7, 2026-11-30
- Observation: H12 and H16 both due week 13 while phase 3-6 gates not run on vehicle.
- Hypotheses: n/a
- Fix / action: if H12 slips, run H16 on H3 alone first
- Verification: none
- Status: OPEN
- Limitations / residuals: also exam-day course change test (Q-7) missing; 5/15 cm SIL limits [VERIFY] (D-44, D-86)
- Contradictions: CLAUDE.md: P7:3 H16 "week 13" vs H14 week 15, H15 week 16 (consistent)

### SIL MAX_SEG overflow (ASan)
- Sources: P7:62; `test/sim_vehicle.c`
- Phase / date: 7, 2026-12-03
- Observation: course has 17 segments, buffer 16, ASan caught overflow.
- Hypotheses: n/a
- Fix / action: `MAX_SEG` 16 -> 32
- Verification: pass rate runs follow
- Status: FIXED-VERIFIED
- Limitations / residuals: none
- Contradictions: none

### msn.c:110 sign-compare with GCC 13
- Sources: GP:129
- Phase / date: GUI branch, 2026-12-03
- Observation: `m->seg - k < 3U` fails `-Werror=sign-compare` with GCC 13.
- Hypotheses: n/a
- Fix / action: one cast, commit `bbc16ad`, no runtime change
- Verification: host build
- Status: FIXED-VERIFIED
- Limitations / residuals: watch for same in ARM build
- Contradictions: none

### GS GUI reporting claims corrected
- Sources: GP:130; GG:182-185
- Phase / date: GUI, 2026-12-03
- Observation: earlier text "class name makes no difference" held only to `8a5515e`; class matters since D-101; boundary class `none` vs others controls S2 edge update; `w_right` default 0.60 m not measured.
- Hypotheses: n/a
- Fix / action: G-29 report wording by catalogue (param 815 present = D-101); GUI warns to measure `w_right` (D-15, D-85) before flashing a boundary course
- Verification: docs only
- Status: FIXED-UNVERIFIED
- Limitations / residuals: behaviour read from source at `ae07406`, "not tried on the vehicle"
- Contradictions: GG:182 `w_right` unmeasured vs P7:58 offsets taped

### GUI port-mode detection / UI bugs found in tests and review
- Sources: GP:96-110 (Deviations)
- Phase / date: GUI, 2026-12-03
- Observation: printable bytes after non-printable misread; lone 0x0A in binary is data; space bar stopped in combobox; Set confirmation timer fault after 170 PGETs; demo could write real course; scale from Corner only, deviation >10 % error; open intervals refused.
- Hypotheses: n/a
- Fix / action: rules listed in deviations (0.5 s decoder hold, >= 4 printable bytes with CRLF, etc.)
- Verification: `gs_gui.py --selftest`, advisor reviews
- Status: FIXED-VERIFIED (host)
- Limitations / residuals: short printable burst after `#TEXT` can be misread briefly; raw bytes on binary radio wait for vehicle window (HC-12 half duplex); capture not plotted; no joystick; no H11 link map (GG:230-238)
- Contradictions: none

### Jardin SIL cross-track up to 0.72 m without aiding
- Sources: P7:30; D-98, D-100
- Phase / date: 7, 2026-11/12 (SIL)
- Observation: SIL finishes with all switches off at 0.20 m/s degraded speed and INIT; true cross-track up to 0.72 m without aiding; waypoints, leg-3 boundaries, landmarks still open.
- Hypotheses: unaided drift [UNTESTED-ASSUMED]
- Fix / action: none
- Verification: n/a
- Status: OPEN
- Limitations / residuals: D-86 criterion not met for jardin
- Contradictions: none

### Concept Rev F: PH2.0 connector procurement worry
- Sources: RF:13, RF:134; spec/Concept 14.2, 19.1, 20.4
- Phase / date: pre-0 bench, week 5
- Observation: product listing said PH2.0 connector required; delivered motors carry plain 6-pin Dupont.
- Hypotheses: listing error [CONFIRMED by delivered batch]
- Fix / action: sections corrected; "verify on arrival"
- Verification: physical
- Status: FIXED-VERIFIED
- Limitations / residuals: Dupont contacts limited to about 1 A; motor leads must be crimped or soldered, >= 20 AWG (RF:19-ish table) before driving
- Contradictions: none

### Concept Rev F: H-bridge (1,1) risk
- Sources: RF:14, RF:38-50, RF:350
- Phase / date: 0 bench, week 5
- Observation: (1,1) does not draw current at 6 V with outputs open (lab supply 6 V, 100 mA limit); does not separate brake from coast; OUT columns still [MEASURE].
- Hypotheses: bridge shoot-through [REJECTED: no current]; brake vs coast [OPEN: OUT voltages not filled]
- Fix / action: software prohibition retained, `motor_logic_probe()` only
- Verification: bench table
- Status: MITIGATED
- Limitations / residuals: one voltage, room temperature, no load
- Contradictions: RF:350 "Resolved" vs RF:274 "one column outstanding"

### Concept Rev F: motor pairing mismatch
- Sources: RF:20, RF:90-108, RF:116-128
- Phase / date: 0 bench, week 5
- Observation: speed at 30 % duty 39.3 rpm (L) vs 35.1 rpm (R) (+12 % left); breakaway 0.141 (L) vs 0.169 (R) (+20 % right); Kv 0.00492/0.00507 (3 %); no-load 181/177 rpm; counts/rev 3595 (L), 3618 (R) vs 3603; gear ratio 56.17/56.53 (0.64 %).
- Hypotheses: gearing [REJECTED: 0.64 % two orders below]; motor constant [OPEN, 3 % Kv]; friction [UNTESTED-ASSUMED dominant: 20 % breakaway difference]
- Fix / action: per-motor Kv/Ks feedforward, per-wheel velocity control, two encoder constants; Ks 0.110/0.127 (intercept not breakaway); UMBmark corrects remainder
- Verification: R² > 0.999 sweeps; later Phase 1 (see other registers)
- Status: MITIGATED
- Limitations / residuals: [VERIFY] re-measure with wheels and mass; 0.64 % over 40 m = 26 cm along-track; open loop arc curvature about delta v / b
- Contradictions: none

### Concept Rev F: duty floor vs breakaway (PWM frequency)
- Sources: RF:23, RF:56-58, RF:338
- Phase / date: 0 bench, week 5
- Observation: floor 5-10 % at 10 kHz; breakaway 0.141/0.169; APPROACH runs 15-25 %: about four percentage points resolution.
- Hypotheses: n/a
- Fix / action: recommend 5 kHz (period 200 us, floor 2.5-5 %); decision 11 closed in favour once APPROACH seen under load
- Verification: not yet
- Status: FIXED-UNVERIFIED
- Limitations / residuals: more audible noise
- Contradictions: none

### Concept Rev F: stall supervisor aborts deadband sweep
- Sources: RF:302-305
- Phase / date: 0 bench firmware
- Observation: sweep ramps duty above stall threshold with shaft stationary; supervisor aborted it.
- Hypotheses: supervisor cannot distinguish jam from not-yet-broken-away [CONFIRMED]
- Fix / action: supervisor suspended during that sequence
- Verification: sweep completed
- Status: FIXED-VERIFIED
- Limitations / residuals: same supervisor guards the vehicle later
- Contradictions: none

### Concept Rev F: single UART TX buffer race
- Sources: RF:16, RF:256-262, RF:359
- Phase / date: 0 bench, week 5
- Observation: characters missing at random positions; `HAL_UART_Transmit_IT` returns gState READY when last byte in data register, not shift register (87 us window at 115200 Bd).
- Hypotheses: baud/noise [REJECTED]; buffer overwrite [CONFIRMED by bench reproduction]
- Fix / action: two alternating buffers, busy flag
- Verification: reproduced and fixed on bench
- Status: FIXED-VERIFIED
- Limitations / residuals: at 9600 Bd margin smaller (50 ms transmission vs 100 ms period)
- Contradictions: none

### Concept Rev F: clock source (HSI vs HSE)
- Sources: RF:15-ish, RF:246-250, RF:358
- Phase / date: 0 bench, week 5
- Observation: HSI +-1 % over 0-85 C vs ST-Link MCO +-30 ppm; Crystal mode also "works" and sets HSERDY.
- Hypotheses: n/a
- Fix / action: HSE BYPASS, PLLM 4; CSS with NMI stopping motors
- Verification: CubeMX regeneration check protocol
- Status: FIXED-VERIFIED
- Limitations / residuals: none
- Contradictions: none

### Concept Rev F: pin conflicts
- Sources: RF:17, RF:215
- Phase / date: 0, week 5
- Observation: TIM4 would kill USART1; PA6/PA7 SPI1 taken by TIM3 encoder.
- Hypotheses: n/a
- Fix / action: encoder 2 on TIM8 (PC6/PC7); SPI1 to PB3/PB4/PB5 (costs SWO), USART3 PC10/PC11
- Verification: unclear
- Status: FIXED-UNVERIFIED
- Limitations / residuals: SPI1 move due week 8
- Contradictions: none
