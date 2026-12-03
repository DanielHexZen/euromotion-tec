# Phase 7 — Integration

Gate for `FIRMWARE_SPEC.md` §15 phase 7: **H16** (Release build `-O2`: H3 and H12 repeated, identical behaviour, **week 13**), **H14** (full circuit without obstacles: completes, waypoints within 40 cm, **week 15**), **H15** (full system with a static obstacle: completes, waypoints within 20 cm, obstacle passed by rerouting, **week 16**).

Content (§15): Release build first, full-circuit runs, tuning with captures, offline optimisation of scale, wheelbase and landmark offsets from recorded runs.

## Status (2026-11-30)

Spec 1.42 (2026-12-02). Vehicle course `course_jardin` from the tape survey (D-94, `tools/course_gen.py`). Host tests and SIL green, not flashed. **Next on the vehicle:** H11b, phase-0 regression, then switch the phases on one at a time.

2026-12-01/02 (D-95, spec 1.38): S2 remounted 40 mm outside the body over the right wheel, `lat_y` 651 = 0.215 m `[VERIFY]` (S2 placement 0.538 m); L1 height `lm_h` 682 = 0.175 m (measured).

Branch `phase7-integration` from `phase4-telemetry` (phases 2–4), with `phase3-sensors` (0837beb: D-91, D-92), `phase5-course` (8c2a63b: D-90) and `phase6-obstacles` (292aa9a) merged; spec 1.35. Package 1 is done on the host track; nothing flashed.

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
| SIL on `course_jardin` (REQ-TST-02, D-86 criterion) | host | course generated from the tape survey (D-94), vehicle default; SIL finishes with all switches off, true cross-track up to 0.72 m without aiding; waypoints, boundaries, landmarks still open |
| Offline optimisation tool (scale, wheelbase, landmark offsets from recorded runs) | host | open (package 4) |
| H14 | vehicle | open, week 15 |
| H15 | vehicle | open, week 16 |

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
3. Captures on, ground station logging (`tools/gs_log.py`).
4. Tape-measure each waypoint against the estimate from `EV_WP_ARRIVED`.
5. After the run: replay, optimisation tool, parameter change only with a commit naming the log.
