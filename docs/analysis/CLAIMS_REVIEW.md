# Critical review of confirmed and rejected statements

This document goes through the statements the project documents treat as **settled**, as confirmed or as rejected, and checks whether the evidence carries them. It also lists contradictions and stale statements between the documents.

Each item is tagged as checked or not:

| Tag | Meaning |
|---|---|
| **[checked]** | Verified in this analysis against code, git or a re-run (see `VALIDATION.md`). |
| **[doc-only]** | Taken from the documents; not reproducible here because it needs the vehicle or a log not in the repository. |

## 1. Statements recorded as confirmed

| # | Statement (source) | Evidence given | Review |
|---|---|---|---|
| C-1 | INIT with one ZUPT is too short; ≥ 20 s standstill fixes the leg-1 start error (D-100) | 0.88 m with one ZUPT against 0.16–0.28 m with ≥ 20 s | **Holds** [doc-only]. Large effect, defaults compiled [checked, V-7] |
| C-2 | The gyro has an extra offset while driving that the ZUPT cannot see (D-97) | Wheels lifted ≤ 0.02 °/s; four `D5000` runs | **Holds qualitatively** [doc-only]. The value 1.4e-3 rad/s is weakly determined: single-run rates span 1.1e-4 … 2.6e-3 rad/s [checked, V-5] |
| C-3 | The arithmetic of D-96, D-97, D-108 and D-109 | Formulas in the rows | **Reproduced** [checked, V-5] |
| C-4 | Residual leg-1 drift is a rate error, y = ω_d·s²/(2v) (D-108) | Three runs, five tape points: `AUTO-8-16m` 8/32 mm, `AUTO-8-16m-2` 40/105 mm, `auto-run-1` 30 mm at 16.45 m | **Partly carried.** `AUTO-8-16m` is a genuine one-parameter check: y(16)/y(8) = 4 is exactly what the quadratic law predicts. `AUTO-8-16m-2` (ratio 2.6) needs a second, alignment term, which makes that run exactly determined. `auto-run-1` has one point and cannot test the model [checked, V-5]. The next run (D-109) was linear rather than quadratic, so the drift model is not settled across runs |
| C-5 | Leg-1 drift is a constant crab, 0.48° (D-109) | Four points "linear in s" | **Not carried.** Linear and linear-plus-quadratic fit equally well (RMS 6.3 / 4.3 mm). A 0.20° alignment error, the D-100 bar limit, explains 42 % [checked, V-5]. The reversal test that would separate crab from slope was proposed and not run |
| C-6 | The S2 flat path reads 176 mm at 30° / 88 mm (D-96) | Calculation | **Inconsistent with the reading in the same row**: 158–162 mm, which means h ≈ 80 mm or θ ≈ 33° [checked, V-5]. LATCAL not run |
| C-7 | The corner re-estimate shifts the pose by ≈ 0.2 m and causes the jardin trip (D-98) | SIL observation | **Partly.** The trip does occur at a leg start [checked, V-3]. But estimate and truth differ by 0.5–1.3 m at the trip, so the 0.2 m shift is the trigger, not the cause [checked, V-4] |
| C-8 | "Seed 12345 passes" with the leg-3 table (`PHASE7_INTEGRATION.md`) | Team run | **Does not reproduce** on this host at any commit [checked, V-2]. The failure rate does reproduce: 42 % here against 40 % documented [checked, V-3] |
| C-9 | F1/F2 status 4/7 are wraps beyond the short-mode range (D-102) | Classroom readings with nothing within 1 m | **Holds** [doc-only]. Consistent with the documented VL53L1X behaviour |
| C-10 | The near st-0 readings at about 2300 kcps are wraps of a ceiling lamp (D-104/D-105) | Signal level, "a real target that near returns far more" | **Assumed, not tested.** The lamp was not covered for a repeat. The mitigation is off by default [checked, V-7] |
| C-11 | Phase 3/4 work is contained in `main` (team expectation, this session) | – | **Holds for the content, not for the commits** [checked, V-6]. An initial subagent check reported "not contained"; that was a false negative caused by the orphan history, corrected by a content diff |
| C-12 | `imu_gz_scale` 0.9907 is correct within ≈ 0.3 % (H7 spin, `W` test) | 10-turn spin, `W` test | **Holds** [doc-only]. Two independent methods agree |
| C-13 | Caster slip is why H6 fails (D-55) | Outliers line up with caster events; rotation test consistent | **Supported, not confirmed.** The caster service, the discriminating intervention, was never done |
| C-14 | Host tests and SIL are green (`CLAUDE.md`, phase 7) | – | **False** for `main` [checked, V-1/V-2] |

## 2. Statements recorded as rejected (alternatives and hypotheses)

The last column of every §18.2 row lists the rejected alternatives. Those worth questioning:

| # | Rejected statement (source) | Reason given | Review |
|---|---|---|---|
| R-1 | "Gyro scale error explains the corner overturn" (`PHASE7_INTEGRATION.md`: "the `W` test contradicts a 9 % scale error") | `W` test within 0.3 % | **The rejection holds**, but NEXT_TESTS T4 still proposes correcting `imu_gz_scale` from the AUTO corner. See RC-2: the nominal (unmeasured) 45° corner angle is the untested alternative |
| R-2 | "Rate error" for the leg-1 drift of 2026-12-04 (D-109) | The drift is linear in s | **Rejection not supported** by four points [checked, V-5] |
| R-3 | "Glitch filter drops 0.5° of heading" (D-109) | It would need about 140 °/s | **Holds**. `imu_jump_max` = 1.745 rad/s = 100 °/s, and a run of rejections is accepted after 3 samples. At about 1.2 ms per sample, one burst can hide at most about 0.36°, so 0.5° needs > 140 °/s (consistent with D-109) |
| R-4 | "Wheel-size difference drifts the AUTO heading" (D-108) | The heading loop runs on the gyro | **Holds** for heading. It still changes the steering share and the distance |
| R-5 | `auto-test-3` left out of the D-108 mean (D-108) | "The only run with a pause … five times the others" | **Questionable.** `ekf_bg_drive` acts only while driving, so a pause alone does not explain a 5× larger rate. Excluding the one run that disagrees, out of four, is outlier removal without a mechanism; including it gives −1.24e-3 |
| R-6 | Longer `vl_timeout` against the st-4/7 stale fault (D-102) | No valid sample arrives | **Holds** |
| R-7 | Minimum range alone against phantoms (D-105) | It would also drop a bright real target close in | **Holds**. The chosen signal-gated filter has the converse risk (dark close targets), which is recorded |
| R-8 | Larger `gnd_ey_max` (D-106) | Weakens the left bound of D-84 | **Holds**, and V-4 shows the bound hides 1–2 m errors when relaxed, so the same argument applies to the D-98 "skip the first metre" idea |
| R-9 | "Keep `lat_y` 0.175 m until `veh_w` is measured" (D-95) | – | The rejection is fine. `lat_y` 0.215 still depends on `veh_w`, which is `[MEASURE]` [checked, P660] |
| R-10 | "Keep 0.20 m/s degraded speed" (D-98) | Drive time increases the heading error | **Holds** for the vehicle. The SIL still runs 0.20 m/s for the jardin course (`sim_vehicle.c:440`) [checked], so the vehicle default is not covered by the SIL |
| R-11 | "Follow the edge in a new nav mode" (D-101) | New controller, untested | Reasonable. D-101 instead accepts the edge as a fallback reference with a 10σ gate, so a spurious `EDGE_UP` (a foot) can pull the estimate by its full innovation (recorded in D-101) |

## 3. Contradictions and stale statements between documents

| # | Statement A | Statement B | Verdict |
|---|---|---|---|
| X-1 | `CLAUDE.md`: phase 7 "host tests and SIL green" | `make -C test` fails (jardin) | **A is wrong** [checked] |
| X-2 | `CLAUDE.md`: "D-15 path offset for S2 (0.436 m, D-85)" | D-96 / `PHASE5_COURSE.md`: 0.367 m | **A is stale** (superseded by D-95, then D-96) [checked in spec] |
| X-3 | `PHASE4_TELEMETRY.md`: "with `com1_mode` 1 (default)" | `par_table.h` P901 = 0 (D-93) | **A is stale** [checked] |
| X-4 | `GS_GUI.md`: "`w_right` is still the default 0.60 m, not measured" | `course_jardin.c` seg 4–9: 2.0 / 2.085 / 1.285 m | **A is stale** [checked] |
| X-5 | D-101 row: "the leg-3 split … waits for the lateral offsets" | `af59593` and `PHASE7_INTEGRATION.md`: offsets taped 2026-12-03, split done | **The spec row is stale** [checked] |
| X-6 | `PHASE7_INTEGRATION.md`: "seed 12345 passes" | V-2/V-3 | **Not reproducible** [checked] (see C-8) |
| X-7 | `PHASE7_INTEGRATION.md`: branch built with `phase5-course` `8c2a63b` and `phase6-obstacles` `292aa9a` | Neither hash exists in any remote ref | **Evidence lost** [checked, V-6] |
| X-8 | *Withdrawn in review.* `CLAUDE.md` "`7019e63` flashed 2026-11-29" against `PHASE3_SENSORS.md` "`6f69484` flashed 2026-11-29" | `PHASE3_SENSORS.md:18` records both: `6f69484` first, then `7019e63` the same day (`HELLO` shows it) | **No contradiction** [checked]. The ID is kept so that references stay valid; both commits exist only on `phase3-sensors` |
| X-9 | `PHASE3_SENSORS.md` status rows: "Debug build clean, **not flashed**" | Same file, later row: flashed 2026-11-29 | Stale row in the same file [checked] |
| X-10 | `PHASE2_IMU_EKF.md`: noise parameters "done 2026-11-26" from a 40 min log | `CLAUDE.md`: final values still "from an overnight `IMUS` log" | **Open decision**: is 40 min accepted? [checked: both texts] |
| X-11 | `NEXT_TESTS.md` item 5: IMU roll "up to 5–8°" | `PHASE3_SENSORS.md`: roll 1.29–1.36° | Different dates and mounts (before and after the soft mount); not a contradiction, but the S2 correction has to use the current roll [checked] |
| X-12 | `PHASE1_CALIBRATION.md`: "Sections 4, 5, 6 done" | 0 of 64 checkboxes in the file ticked | Bookkeeping only [checked] |
| X-13 | Spec OQ-1 still under "open questions" | Its row says "Closed 2026-11-20" | Bookkeeping only [checked] |
| X-14 | `PHASE3_SENSORS.md`: H10 criterion "met outdoors" (light box, 0.45 m/s) | `PHASE3_SENSORS.md` checklist H10 unticked; `NEXT_TESTS.md` T2: "the only safety gate still open" | **Gate not formally passed** [checked: texts]. The measured stopping distances (21–60 mm at 0.30 m/s, 128 mm at 0.45 m/s) are about half the model's (≈ 120 / 250 mm); this is unexplained, and the model is conservative |
| X-15 | `par_table.h` P758 comment "[DECIDE] D-6xx" | No such decision | **Placeholder never resolved** [checked] |
| X-16 | Spec header: 2026-11-30 = course week 11; 2026-10-14 = week 6 | 47 days for 5 course weeks | Unresolvable from the repository (non-teaching weeks?). It matters for the week-13 deadlines of H12/H16 [checked: arithmetic] |
| X-17 | `CLAUDE.md` "Always use the `/ponytail` skill" | The skill is not installed in this session | Recorded; the analysis followed the CLAUDE.md rules without it |
| X-18 | *Withdrawn in review.* Spec §9 `M`: console dead-man 2 s | REQ-MSN-03 / D-87: 0.5 s | **No contradiction**: the §9 `M` row (`FIRMWARE_SPEC.md:1681`) already says 0.5 s ("was 'console dead-man 2 s', D-87"). The remaining 2 s rows concern the open-loop dead-man [checked] |
| X-19 | Spec §8.1: radio BINARY from phase 4 | D-93: `com1_mode` 0 until H11b | Recorded deviation (D-93) |

## 4. Claims from the extraction that were rejected during review

The raw registers in `raw/` were produced by subagents and are not edited. The following claims there were checked and are **wrong**. They are not used in the other documents.

| Claim (raw register) | Why it is wrong |
|---|---|
| D-77: "`imu_jump_max` = 10 (filter effectively off)" is an error because 10 °/s would be tighter (`reg_B`) | The parameter is in rad/s (max 10 rad/s = 573 °/s), so "effectively off" is right |
| D-98, D-100, D-95: "default vs keep typing P808 / keep typing them / keep `lat_y` 0.175" are contradictions (`reg_C`) | These texts are in the **rejected-alternatives** column of §18.2, not statements of the current state. D-100 values are compiled defaults (V-7) |
| "`origin/main` does not contain the work of phase3/phase4" (first branch check) | False negative from the orphan root; the content is present (V-6) |
| `GS_GUI.md` preset "760 0.8" is a renumbered back-off parameter (`reg_F`) | P760 is `evd_fly_range` (D-103), used on purpose in the classroom preset; the back-off is P758 |
| "REQ-COD family entirely untested" (first xref summary) | 15 of 16 untested; corrected in `VALIDATION.md` V-8 |
