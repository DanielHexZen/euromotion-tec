# Phase 7 — Integration

Gate for `FIRMWARE_SPEC.md` §15 phase 7: **H16** (Release build `-O2`: H3 and H12 repeated, identical behaviour, **week 13**), **H14** (full circuit without obstacles: completes, waypoints within 40 cm, **week 15**), **H15** (full system with a static obstacle: completes, waypoints within 20 cm, obstacle passed by rerouting, **week 16**).

Content (§15): Release build first, full-circuit runs, tuning with captures, offline optimisation of scale, wheelbase and landmark offsets from recorded runs.

## Status (2026-12-03, spec 1.44)

Field tests 2026-12-01/02 on the vehicle (Debug, flashed up to `228c37e`), findings below. S2 remounted over the right wheel at 88 mm / 30° (D-95, D-96: `lat_y` 0.215 m `[VERIFY]`, S2 placement 0.367 m); L1 height 0.175 m. D-101 (expected raised edge on a surveyed boundary) is in `094a35a`; it acts only once leg 3 of `course_jardin` carries its boundaries.

Branch `phase7-integration` from `phase4-telemetry` (phases 2–4), with `phase3-sensors` (0837beb: D-91, D-92), `phase5-course` (8c2a63b: D-90) and `phase6-obstacles` (292aa9a) merged (spec 1.35 then). Package 1 is done on the host track.

One flash image, phases switched by parameter at standstill (D-93), all **off** by default so the vehicle behaves as phase 3 after boot:

| Phase | Switch | Default | On = |
|---|---|---|---|
| 4 radio | `com1_mode` 901 | 0 text | 1 binary, after H11b |
| 5 landmarks | `lat_en` 675 (replaces `FEAT_LAT`) | 0 | L1 landmark updates and S2 masking near bins |
| 6 evasion | `evd_en` 759 | 0 | `AUTO_OBST_WAIT` plans, `AUTO_EVADE` |

Build switches stay `FEAT_IMU`, `FEAT_VL`, `FEAT_CAPTURE`, `FEAT_FWD_ZONES` (0). `make -C test` green (t_all, t_link, SIL: rect10 and box wait with all off give the phase-3 numbers, evasion with `evd_en` 1, landmarks with `lat_en` 1); ARM `-fsyntax-only` clean on all changed vehicle files (`-Og`, also with `FEAT_FWD_ZONES` 1 and `FEAT_CAPTURE` 0). Debug/Release build and RAM use (capture 48 KB + all) are checked in CubeIDE.

Open from the merged branches: phase-6 D entries for `vl_zone_*` 604–606, `fwd_zone_ang` 638, `evd_back_m` 758, EVADE vs reflex latch and left-side evasion (`PHASE6_OBSTACLES.md`); §10.4 rows exist, flagged `[VERIFY]`/`[DECIDE]`.

| Item | Track | State |
|---|---|---|
| Merge `phase3-sensors`, `phase5-course`, `phase6-obstacles`; phase switches as parameters (D-93) | host | **done** 2026-11-30 (package 1) |
| Release build `-O2` clean, timing of §12 measured in Release (`I`) | vehicle | ARM Release build was clean on `phase4-telemetry` (`PHASE4_TELEMETRY.md`); not run on the vehicle |
| H16: H3 and H12 with `-O2` | vehicle | open, **due week 13** |
| SIL on `course_jardin` (REQ-TST-02, D-86 criterion) | host | course generated from the tape survey (D-94), vehicle default; finishes with all switches off at the old 0.20 m/s degraded speed and INIT (D-98, D-100), true cross-track up to 0.72 m without aiding; at 0.30 m/s the corner re-estimate trips `gnd_ey_max` (D-98 open point); waypoints, leg-3 boundaries (D-101), landmarks still open |
| Offline optimisation tool (scale, wheelbase, landmark offsets from recorded runs) | host | open (package 4) |
| H14 | vehicle | open, week 15 |
| H15 | vehicle | open, week 16 |

## Field tests 2026-12-01/02 (Jardín course, Debug build)

Logs in `tools/data/2026-12-1/` and `tools/data/2026-12-2/` (README there). Firmware went from `24ce55e` to `8a5515e`; the changes are D-95 … D-100.

**Findings**

| Topic | Finding | Consequence |
|---|---|---|
| AUTO start | `RUN` was refused "course invalid": `msn_init` validated the course before `par_init` (`drv_v_max` 0), since `6f69484` | fixed `fc2457c` |
| Radio | HC-12 **transmitting** (`a` over the radio) corrupts the IMU: glitches, `b_g` jumps and re-opens, roll/pitch run off; plugged in but silent it does not | log over USB; open: supply (spikes, add 220–470 µF, `AT+P4`) or firmware (USART1 and SPI1 on DMA2) |
| Gyro on the ground | hard-mounted IMU: ≈ 0.18 °/s error while driving (vibration), wheels lifted ≤ 0.02 °/s; velcro mount halved it; remaining 0.08 °/s as `ekf_bg_drive` | D-97; `D5000` afterwards: EKF within 6–8 mm of the taped offset |
| Start bias | one ZUPT after a reset gave 0.88 m right on leg 1; ≥ 20 s standstill 0.16–0.28 m | D-100 INIT 20 s / σ_bg 6e-5 |
| Start alignment | aligning by eye gave most of the remaining right drift; wheels against a straight bar: 8/32 mm and 40/105 mm at 8/16 m (residual drift 0.004–0.007 °/s, ≤ 0.2° alignment) | align with the wheels on a bar every run |
| Corners | `W` stops up to 1° short (tolerance, console only); gyro scale within ≈ 0.3 % in the `W` test; in AUTO the 45° corner still turns too far (team, qualitative) | measure the leg-2 heading at 4 m and 8 m, then `imu_gz_scale` 402 = 0.9907·(1 + δ/45°) |
| Encoders | on the paving the wheel difference is useless for heading (leg 1: 128 mm = 33° of false turn) but fine for distance (0.3 %) | heading from the gyro only, as designed |
| Degraded speed | REQ-MSN-04 slowed leg 3 to 0.20 m/s and made the time-integrated error worse | D-98: 0.30 m/s |
| Corner re-estimate | the ZUPT at a corner shifts the EKF pose by ≈ 0.2 m; the next leg can start above `gnd_ey_max` 0.15 m → `RECOVER`, 0x11 (SIL, maybe Auto-test2 leg 4) | open, D-98: e.g. skip the bound in the first metre after a TURN |
| S2 | remounted 88 mm / 30°, reads `PATH` at 155–168 mm; saw the raised rubber joint on leg 3 as `EDGE_UP` (interlock, 0x11), never `GRASS` | D-96; edge offsets still to measure |
| F1/F2 | 91 mm high, horizontal, the lower ROI edge sees the ground at ≈ 0.7 m → governor 0.25 m/s; both status 7 near the joint → `F_FWD_STALE` | D-100 `fwd_slow_range` 0.6; tilt both up ≈ 5–6°; F2 drops out ("no result") — check connector |
| L1 | horizontal, mostly status 2 (nothing in reach); a person at 0.36 m on the right triggered S2 `EDGE_UP` and L1 | keep people ≥ 0.5 m off the right side |
| IMU board | soft mount tilted up to roll 5–8° | fix level; roll enters the S2 height (REQ-LAT-07) |
| USB | plugging resets the board (reset 0x02); a USB-C hub hid the ST-Link | direct cable; quit `screen` with Ctrl-A k |

**Course survey added (leg 3):** grass edge on the right from 4.775 m; raised rubber joint (several cm) from 10.410 m; bins 18.80–20.20 m. Lateral offsets taped 2026-12-03 (path line → right edge): grass edge **2.000 m**, rubber joint **2.085 m**, bin faces **1.285 m**; leg 3 split in `course_jardin.yaml` (grass 4.775–10.410 m, `edging` 10.410–18.800 m and 20.200–31.840 m, `none` under the bins and in the last 2 m, where the joint ends). Segments: leg 3 is now seg 4–9, legs 4–6 are seg 11/13/15.

**Since then:** D-101 built (2026-12-03): the raised joint on a surveyed boundary is an expected edge at a glancing angle (EKF edge update with `ekf_gate_edge`, path shifted 0.20 m away), the interlock stays for steep or long contacts; SIL runs with a raised edge pass, 7 of 7 seeds.

**2026-12-03 (`auto-test-3`, `857f80d`):** leg 1 ended 180 mm right, leg 2 1.19 m right of the turning point, both unseen by the EKF; leg 3 again `F_GND_INTERLOCK` at the joint. Leg 3 split with the taped offsets (above). SIL: the jardin run copies the boundaries but places them at the S2 distance and its world has no edges (0 edge events), so it checks the table, not the new edge behaviour; `test/sim_vehicle.c` `MAX_SEG` 16 → 32 (the course has 17 segments, ASan caught the overflow). Pass rate over seeds 101–130 (D-98 corner re-estimate on legs 5/6 is the failure in every case): old table 10/30, new 18/30; seed 12345 passes.

`ekf_bg_drive` (523) −1.4e-3 → −1.31e-3 rad/s from the three clean AUTO leg-1 runs (D-108, spec 1.51): expected leg-1 offset at 16 m within about ±12 mm, no longer always right.

**2026-12-04 (`new-p-test`, `d56915e`):** leg 1 taped 15/45/70/130 mm right at 2/4/8/16 m, linear: a constant crab of about 0.48° the gyro cannot see (alignment with the straightedge, no visible cross slope, no start jolt in the EKF heading). New parameter 207 `odo_crab` = −8.4e-3 rad in the EKF prediction and `nav` (D-109, spec 1.52); change it while stationary with `Podo_crab=<rad>` (more negative = steers further left), the GUI parameter panel works too. Check: leg 1 at 4/8/16 m again, expected within the run-to-run spread (±25 mm at 16 m).

**Bins landmark (2026-12-04):** the leg-3d bin faces (18.80–20.20 m, 1.285 m right, taped 2026-12-03) are now an `LM_FACE` landmark of `course_jardin.yaml` (leg 8, p (11.7761, −21.9133), dir −135°, σ 0.02 m), not only the boundary. Effective with `lat_en` 675 = 1 after a flash; first vehicle use of phase 5. L1 sits at `lm_x`/`lm_y` (680/681, default 0 = vehicle centre, not measured), so the face is 1.285 m away, beyond `lat_r_max` 653 (1.2 m): `lat_begin_segment` marks it unusable. Before use: stand at the bins, read L1 with `VL` (valid `st 0` at ≈ 1.3 m?), measure the L1 mounting offset into 681 (right negative), and raise 653 live to about the distance plus 0.25 m. SIL (jardin, 3 seeds, ideal L1, 653 = 1.6): one heading and one face update accepted, runs pass. The fit needs ≥ 1.0 m of the 1.4 m face. The leg-4 side face (0.53 m, no lateral distance) is not usable.

**Next:** flash the new course and check that the first S2 contact on leg 3c gives an accepted edge update (EKF e_y jumps by up to ≈ 1.7 m, the vehicle steers left; if it ends in RECOVER: `ekf_rej`, heading > 20° towards the edge or contact > 3 s); tape leg 2 at 0, 4 and 8 m before touching `imu_gz_scale` (the `W` test contradicts a 9 % scale error); decide the corner bound (D-98); waypoints (positions, hold times); tilt F1/F2 up 5–6° (91 mm high); fix the HC-12 interference before H11b.

## 1. Order and why

1. **H16 first (week 13).** Optimiser differences (timing, float evaluation order, uninitialised data that `-Og` hid) must show up before the course runs, not during them. Every later gate runs on the Release build.
2. **H14 before H15.** Without obstacles the errors are odometry, landmarks and edges only; with an obstacle evasion adds lateral offset and suppressed landmark updates (REQ-LAT-03).
3. **Tuning from captures, not from runs.** Each run is logged (capture sets `EST`, `NAV`, `VL`) and replayed offline (`test/replay.c`, phase 5); parameters change between runs only with a log behind them.

## 2. Work packages, in order

| # | Package | Track | Depends on | Done when |
|---|---|---|---|---|
| 1 | Merge phases 5 and 6; `make -C test` green; SIL `rect10` green with landmarks and evasion | host | phases 5, 6 host track | tests and SIL green on this branch — **done 2026-11-30** |
| 2 | Release build: ARM `-O2` clean with `-Wdouble-promotion`; `I` timing in Release (REQ-NFR-01..05) | vehicle | 1 | numbers in §12 met, logged |
| 3 | H16: H3 (`D` regression) and H12 (rectangle) in Release | vehicle | 2, H12 passed in Debug | behaviour identical to Debug within the H3/H12 limits |
| 4 | Offline optimisation tool `tools/optim.py` (Python 3 standard library, as the phase-1 tools): fits `odo_m_per_cnt`, `odo_scale_l/r`, `odo_wheelbase` and landmark offsets to recorded runs with tape-measured waypoints; prints `P` lines | host | logs from H12 | selftest on a synthetic log; prints values with their σ |
| 5 | SIL on `course_jardin` | host | survey (phase 5 package 7) | D-86 criterion met |
| 6 | H14 full circuit, no obstacles | vehicle | 3, 5 | §14.3 row H14 |
| 7 | H15 full system, static obstacle | vehicle | 6, phase 6 on the vehicle | §14.3 row H15 |

## 3. Open points

- **Schedule.** H12 and H16 are both due in week 13, while the gates of phases 3–6 are not run on the vehicle yet. If H12 slips, run H16 on H3 alone first and repeat with H12.
- **Exam-day course changes** (risk table §17, Q-7): moved furniture gives wrong landmark updates; the gate should reject them. Check with a moved landmark in the SIL before H15.
- **Target limits.** The 5 cm / 15 cm SIL limits of §14.2 stay `[VERIFY]` (D-44, D-86); H14/H15 use the §14.3 limits.

## 4. Vehicle checklist per run

1. Release build, git hash and `L` dump in the log README (`tools/data/<date>/`); the `L` dump shows `com1_mode`, `lat_en`, `evd_en`.
2. Battery charged, `SEG` shows the course and the landmarks in reach.
3. Captures on, ground station logging (`tools/gs_log.py` or `tools/gs_gui.py`, `GS_GUI.md`; the GUI writes the README with the hash and the `L` dump) Log over USB: the GUI leaves the radio in text unless you tick it (a transmitting HC-12 disturbs the IMU).
4. Tape-measure each waypoint against the estimate from `EV_WP_ARRIVED`.
5. After the run: replay, optimisation tool, parameter change only with a commit naming the log.
