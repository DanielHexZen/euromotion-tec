# Validation log (analysis branch, 2026-12-07)

This file records what was re-run or re-computed, with the command, the result and the conclusion. The other analysis documents only use results from here or from cited project documents.

Base: `main` at `eab1c57` (phase 7 merged, PR #9). Host: Linux, `cc` = GCC, the same flags as `test/Makefile`.

## V-1 Host test suite (`make -C test`)

- **Command:** `make -C test`
- **Result:** `t_all` and `t_link` pass. `sim_vehicle` fails in the `jardin` run: `RECOVER at 516.4 s, seg 15`, then `FAULT code 0x11 at 518.9 s`, `SIL FAIL`, and make exits with code 2. All rect10 runs pass: plain, box, evasion, landmarks and both raised-edge runs.
- **Conclusion:** The host-track gate of D-29 (`make -C test` green) is **not met on `main`**. `CLAUDE.md` says "host tests and SIL green" for phase 7, which is wrong for the current head. The failure is known in the project: D-98 open point, commit `1c6a2d2`, `GS_GUI.md` "Not yet gated". It is still not reflected in the gate status.

## V-2 Jardín SIL over the phase-7 history

- **Command:** `docs/analysis/checks/sil_jardin_scan.sh history`. It covers every first-parent commit from `3e3c887` to the head that touches `Challenge_TestHC/Core` or `test`, at the default seed 12345.
- **Result:**
  - The jardin run fails on **every** commit since it was introduced in `3e3c887` (2026-12-01). This contradicts the team's recorded result at that commit: the commit message and `PHASE7_INTEGRATION.md` report a finish without a fault, with max true |e_y| 0.72 m. It is consistent with L-T3: single-seed outcomes depend on the host.
  - The fault is `0x11` at 517.0 s up to `01593d2`, and at 518.9 s from `af59593` on, after the leg-3 split.
  - `8aa90ab` does not build: `-Werror=sign-compare` in `turn_at_edge`, fixed in `bbc16ad`/`7aa5800`.
- **Conclusion:**
  - The jardin SIL never passed on this host.
  - `PHASE7_INTEGRATION.md` says "seed 12345 passes" for the new leg-3 table. That does not reproduce here; see V-3 and CLAIMS_REVIEW C-8.

## V-3 Jardín SIL seed scan at the head

- **Command:** `docs/analysis/checks/sil_jardin_scan.sh seeds` (seeds 1–11 and 12345, `msn_v_degraded` 0.20 as the SIL sets it).

| seed | result | trip |
|---|---|---|
| 1 | FAIL | seg 15, s = 0.16 m, e_y true −28.1 cm / est 37.9 cm |
| 2, 3, 4, 5, 7, 9, 10 | PASS | – |
| 6 | FAIL | seg 15, s = −1.08 m, e_y true −127.8 cm / est −24.1 cm |
| 8 | FAIL | seg 15, s = −0.08 m, e_y true −22.3 cm / est 31.3 cm |
| 11 | FAIL | seg 15, s = −0.66 m, e_y true −70.9 cm / est −21.8 cm |
| 12345 | FAIL | seg 15, s = −1.02 m, e_y true −108.3 cm / est 19.4 cm |

- **Result:** 5 of 12 seeds fail (42 %). All failures occur at the start of segment 15, which is leg 6, the last long leg, and all are `F_GND_INTERLOCK` after `AUTO_RECOVER`.
- **Conclusion:**
  - The failure rate agrees with the project's own numbers: 12 of 30 failing over seeds 101–130 in `PHASE7_INTEGRATION.md`, and 3 of 6 at 0.20 m/s in D-98.
  - Single-seed outcomes differ between this host and the team's, so they are not a reliable regression signal. Only the rate is.
  - The trip happens at the **start** of a leg. This is consistent with the D-98 description that the next LINE starts with |e_y| above `gnd_ey_max`.

## V-4 Is the cross-track bound the problem, or the estimate?

- **Command:** `docs/analysis/checks/sil_jardin_scan.sh bound`. This is a SIL-only patch in a temporary worktree: the jardin run sets `gnd_ey_max` (621) from the environment. Results from the same patch, run by hand at `f39bad3`:

| `gnd_ey_max` | seed 1 | seed 6 | seed 8 | seed 11 | seed 12345 |
|---|---|---|---|---|---|
| 0.15 (default) | FAIL | FAIL | FAIL | FAIL | FAIL |
| 0.30 | FAIL | PASS, max true \|e_y\| 190.6 cm | FAIL | PASS, 122.1 cm | PASS, 170.9 cm |
| 0.50 | PASS, 82.4 cm | PASS, 190.6 cm | FAIL (S2 interlock on seg 15) | PASS, 122.1 cm | PASS, 170.9 cm |

- **Conclusion:**
  - With the bound relaxed, the runs "pass", but the **true** cross-track error reaches 0.8–1.9 m.
  - The estimate and the truth differ by 0.49–1.28 m at the trip (|true − est| from the V-3 table). For example, seed 6 has e_y true −127.8 cm against est −24.1 cm, and seed 1 has true and est of opposite sign.
  - The bound is therefore not the root cause. It is the only check that notices an unaided dead-reckoning error over about 150 m.
  - The D-98 remedy idea ("no bound check in the first metre after a TURN") would turn a visible fault into a silent 1–2 m error.
  - The D-86 pass criterion has no bound on the **true** cross-track error, and the jardin course has no waypoints, so the waypoint criterion is never checked there. "PASS" on jardin is therefore weak evidence. See ROOT_CAUSE_ANALYSIS RC-1.

## V-5 Re-computation of documented numbers

- **Command:** `python3 docs/analysis/checks/check_numbers.py`
- **Result:** every derived number checked from D-96, D-97, D-105, D-108 and D-109 reproduces within rounding. The informational lines produce three findings used later:
  1. **D-96:** the measured flat slant range of 158–162 mm at the documented θ = 30° implies h = 79–81 mm, not the documented 88 mm. Equivalently, at h = 88 mm it implies θ = 32.9–33.8°. The 176 mm expectation was never confirmed on the vehicle (LATCAL open).
  2. **D-97:** the four single-run rates span 1.1e-4 … 2.6e-3 rad/s, a factor of 23. The D-108 refinement of 8.6e-5 rad/s is 6 % of the D-97 value and far inside that spread.
  3. **D-109:** the four tape points fit "linear through zero" with an RMS of 6.3 mm and "linear + quadratic" with an RMS of 4.3 mm. Four points cannot separate the models. A start misalignment of 0.20°, the D-100 bar limit, alone gives 56 mm at 16 m, which is 42 % of the attributed crab.

## V-6 Branch content and history

- **Commands:**
  - `git merge-base --is-ancestor`
  - `git log origin/main..origin/phase{3-sensors,4-telemetry}`
  - `git rev-list --max-parents=0 HEAD`
  - `git diff --name-status origin/phase4-telemetry 1feef9f`
  - a subject match of the branch commits against `main`
- **Result:**
  - `main` has **two root commits**: `bc6e4e2` (2026-10-23) and `1feef9f` (2026-12-01). `1feef9f` contains the whole tree (970 files), so the phase-7 history was restarted as an orphan commit.
  - None of the 23 (phase 3) and 29 (phase 4) branch commits is an ancestor of `main`, and none matches by subject.
  - Content check against the orphan root `1feef9f`:
    - No file of `phase4-telemetry` is missing.
    - All changed lines are later supersessions, such as `com1_mode` 1→0 (D-93), the generated `course_rect10.c`, `lat_h` updates and phase-5/6 code replacing placeholders.
    - Against `phase3-sensors`, three files are missing: `INTEGRATION_BRIEF_PHASE7.md`, which is restored in `main` by `f5c6030`, and `test/replay` and `test/t_link`, which are build outputs.
- **Conclusion:**
  - The **content** of phases 3 and 4 is in `main`, as the team expected.
  - The **commits** are not. Commit hashes cited in the docs that exist only on those branches are: `0837beb`, `6f69484`, `7019e63`, `7f8096d`, `a32f6c6`.
  - Two hashes cited in `PHASE7_INTEGRATION.md`, `8c2a63b` (phase5-course) and `292aa9a` (phase6-obstacles), exist in **no** remote ref. Their branches were deleted, so the evidence trail is lost.
  - Deleting `phase3-sensors`/`phase4-telemetry` would lose the remaining trail. See CONSTRAINTS L-P3.

## V-7 Code checks of documented open points

| Claim (source) | Check | Result |
|---|---|---|
| D-104 open (2): after a free sample the next finite sample is not jump-checked | `Challenge_TestHC/Core/Src/fwd.c:45`, where `jump` requires `isfinite(s->last)` | **Still present** |
| D-105 alias filter protects against phantoms | `par_table.h` P639 `fwd_alias_r` | Default **0 = off**; P640 still `[MEASURE]` |
| D-100 INIT values are compiled defaults | P800 20 s, P801 60 s, P516 6e-5 | Compiled |
| D-108/D-109 values compiled for the vehicle | `EKF_BG_DRIVE` −1.31e-3, `ODO_CRAB` −8.4e-3 | Compiled; **host tests and SIL build with both set to 0** (`test/Makefile`) |
| D-93 `com1_mode` default 0 | P901 | 0. `PHASE4_TELEMETRY.md` still says "with `com1_mode` 1 (default)" (stale) |
| Leg-3 boundaries in the course | `course_jardin.c` seg 4–9, right widths 2.0 / 2.085 / 1.285 m | Present. `GS_GUI.md` "`w_right` still 0.60 m, not measured" is stale |
| P758 `evd_back_m` | `par_table.h` comment | Refers to "D-6xx", **a D-ID placeholder never assigned** |
| `imu_jump_max` "= 10 (filter effectively off)" (D-77) | P405 unit rad/s, max 10 | Correct: 10 rad/s = 573 °/s. A subagent's reading of it as 10 °/s was wrong (rejected) |

## V-8 Cross-reference anomalies (`tools/xref.py`)

- **Command:** `python3 tools/xref.py --out docs/analysis/xref`
- **Result:**
  - D-1 … D-109 are all defined, with no gaps or duplicates.
  - REQ-IDs: 184 defined, 101 never named in a `test/` file (100 by base ID). Untested per family (untested/defined):
    - Families with no test at all: ARC 4/4, BAT 4/4, CAL 3/3, FLT 5/5, MIG 2/2, PLT 3/3, SCH 3/3, TIM 2/2, APP 1/1.
    - Families with nearly no test: COD 15/16, EXE 14/15, NFR 11/13, VL 8/10, MOT 5/6, COM 5/6.
    - Pure-module requirements without a test: DRV-08, EKF-07a/08, GND-04, MAP-02/04, PAR-02/05, WHL-02/03, IMU-02/04/06.
    - Most of the remainder are hardware, timing or coding-rule requirements that a host test cannot cover. The pure-module gaps break the CLAUDE.md rule "every pure-module change needs a passing test that names its REQ ID". REQ-EKF-07a is exercised by the `t_ekf_gate`/`t_msn` cases of D-101 under the base ID REQ-EKF-07.
  - H3b is used 9 times without a §15 row.
  - Spec rows D-50 … D-56 are not in numeric order: D-54, D-55, D-56, D-53, D-52, D-51, D-50.
- **Conclusion:** the ID system is consistent. The gaps are in test traceability and in the spec order.
