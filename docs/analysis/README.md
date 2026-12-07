# Engineering analysis of the open and resolved problems (2026-12-07)

Branch `analysis`, based on `main` `eab1c57` (phase 7 merged). This is a host-only analysis: nothing was flashed, and no firmware, test or project document outside `docs/analysis/` and `tools/xref.py` was changed.

## Documents

| File | Content |
|---|---|
| `PROBLEM_REGISTER.md` | All 99 problems recorded in the spec, the phase documents, the ground-station documents and the commit history, consolidated, with status and references |
| `ROOT_CAUSE_ANALYSIS.md` | Seven problem clusters (RC-1 … RC-7): candidate causes, evidence, verdict, assessment, discriminating tests |
| `CLAIMS_REVIEW.md` | Critical review of the statements recorded as confirmed (C-n) and rejected (R-n); contradictions and stale statements (X-n); extraction claims found wrong |
| `CONSTRAINTS.md` | Limits found: mechanics, sensors, estimation, communication, test rig, process (L-xn) |
| `VALIDATION.md` | Everything that was re-run or re-computed, with commands and results (V-1 … V-8) |
| `checks/` | `check_numbers.py` (recomputes the §18.2 numbers), `sil_jardin_scan.sh` (SIL history, seed scan, bound experiment), `count_register.py` (register statistics) |
| `xref/xref.md` | Cross-reference of every D-, REQ-, H-, F- and parameter ID (`tools/xref.py`; `xref.json` is regenerated, not committed) |
| `raw/` | Unreviewed per-source extraction registers and their schema (kept for traceability) |

## Key findings

1. **The host gate is red.** `make -C test` fails on `main` in the jardin SIL run, and has done so on every commit since the run was added on 2026-12-01 (V-1, V-2). `CLAUDE.md` says "host tests and SIL green". All of D-101 … D-109 were merged on a red gate, against the project's own D-29 rule.
2. **The jardin SIL failure is a dead-reckoning problem, not a bound problem.** 5 of 12 seeds trip at the start of leg 6. With `gnd_ey_max` relaxed, the runs "pass" with a **true** cross-track error of 0.8–1.9 m, and the estimate is wrong by 0.5–1.3 m at the trip (V-3, V-4). The D-98 idea of skipping the bound after a turn would hide this. The aiding that would fix it (edges, landmarks) is off by default and not modelled in the jardin SIL world.
3. **The leg-1 drift compensations are not identified by their data.** `ekf_bg_drive` (D-97, D-108) and `odo_crab` (D-109) were each fitted from 1–4 runs with 2–4 tape points. Only one run tests its model (the D-108 quadratic, ratio 4); the D-109 four points fit linear and linear-plus-quadratic equally well, and a 0.2° alignment error explains 42 % of the "crab" (V-5). They are stacked on the vehicle without an independent verification run. A reversal test separates crab, slope and rate (RC-1).
4. **"The 45° corner turns too far" has an untested alternative cause.** Every corner of `course_jardin` except 3→4 is nominal; the corner angles were never measured (survey F-12). The proposed `imu_gz_scale` correction (`NEXT_TESTS.md` T4) would fold a survey error into the gyro scale, which the `W` test already shows to be correct within 0.3 % (RC-2).
5. **The S2 geometry is still inconsistent.** The reading on the vehicle (158–162 mm) does not match the new 30°/88 mm parameters: it implies h ≈ 80 mm or θ ≈ 33°. LATCAL was never run, `veh_w` is unmeasured, and the IMU roll on the soft mount is 5–8° (RC-3). Every edge update depends on these values.
6. **Front-sensor safety.**
   - The jump-filter hole of D-104 is still in `fwd.c:45`.
   - The phantom filter of D-105 is off by default.
   - The reflex gate H10 is not formally passed.
   - F1/F2 are still horizontal.
   - The whole D-102 … D-106 chain was verified in host tests only (RC-4).
7. **IMU corruption and radio interference** are mitigated, not explained. A 2 × 2 test (SPI prescaler × radio transmitting) would separate the candidate causes (RC-5).
8. **Traceability.**
   - The phase-7 history was restarted as an orphan commit (`1feef9f`), so the phase-3/4 commits exist only on their branches and the phase-5/6 commits cited in the docs no longer exist anywhere (V-6).
   - The phase-3/4 **content** is in `main`, as expected.
   - D-IDs were renumbered several times.
   - 17 contradictions or stale statements are listed in `CLAIMS_REVIEW.md`, and 2 more were withdrawn in review.
9. **Status:** of 99 problems, 20 are fixed and verified on the vehicle, 21 fixed in code only, 21 mitigated, 27 open and 10 accepted.

## Recommended order (vehicle track kept gated; the host track may run ahead)

| # | Action | Track | Closes / informs |
|---|---|---|---|
| 1 | Decide how the jardin SIL counts. Either add edges/landmarks to its world and a bound on the **true** cross-track error, or declare it informational with a pass-rate threshold and keep `make -C test` green. Update `CLAUDE.md` | host | P-66, P-91 |
| 2 | Close the jump-filter hole (D-104 item 2) with a host test | host | P-81 |
| 3 | Keep the `phase3-sensors` and `phase4-telemetry` branches or tag their tips; adopt "D-IDs are never renumbered" | repo | P-93, P-94 |
| 4 | Fix the stale statements X-1 … X-5, X-9, X-15 | docs | P-95 |
| 5 | Measure the corner angles (F-12) **before** T4 | field | P-60, P-61 |
| 6 | Level the IMU board, measure `veh_w`, run LATCAL | vehicle | P-42, P-50, P-51 |
| 7 | H10 formally; tilt F1/F2; measure P640 | vehicle | P-55, P-56, P-80 |
| 8 | Leg 1 forward and reversed with `odo_crab` 0 (3 + 3 runs, tape at 4/8/16 m), then with the compiled value | vehicle | P-63 (verifies D-108/D-109) |
| 9 | 2 × 2 IMU corruption test (prescaler /16 or /64 × radio silent or transmitting) | vehicle | P-33, P-41, H11b |
| 10 | H16: Release `-O2` on the vehicle (week 13) | vehicle | P-11 |

## Method

1. **Inventory.**
   - `tools/xref.py` indexes every ID in the docs, the code, the tests and the commits.
   - The branch comparison (V-6) established what `main` contains.
2. **Extraction.**
   - Six subagents (Sonnet) extracted one problem block per observed problem from fixed source partitions, using one schema (`raw/schema.md`): observation, hypotheses tagged confirmed / rejected / open / assumed, fix, verification, status, limitations and contradictions.
   - One subagent (Haiku) listed the fix commits.
   - The raw output is kept unedited in `raw/`.
3. **Review.** Every finding used in the reviewed documents was checked against the code, git or a re-run. Five extraction claims turned out to be wrong and are listed in `CLAIMS_REVIEW.md` §4.
4. **Validation.**
   - Host tests were re-run.
   - The SIL was scanned over the history, over 12 seeds and with a relaxed bound.
   - The §18.2 arithmetic was recomputed.
   - Defaults and open points were checked in the code.
   - The scripts are in `checks/` and reproduce every number in `VALIDATION.md`.
5. **Consolidation.**
   - Duplicates were merged into `PROBLEM_REGISTER.md`.
   - Causes are grouped into clusters in `ROOT_CAUSE_ANALYSIS.md`.

**Limits of this analysis**
- Problems discussed only in conversation and never written down cannot appear.
- Vehicle logs were not re-analysed; their numbers are taken from the documents ([doc-only] in `CLAIMS_REVIEW.md`).
- SIL results are for Linux/GCC; single-seed outcomes differ on other hosts (L-T3).
- The `/ponytail` skill required by `CLAUDE.md` is not available in this cloud session.

## Reproduce

```sh
python3 tools/xref.py --out docs/analysis/xref        # cross-reference (xref.md, xref.json)
python3 docs/analysis/checks/check_numbers.py         # V-5
docs/analysis/checks/sil_jardin_scan.sh seeds         # V-3   (also: history -> V-2, bound -> V-4)
python3 docs/analysis/checks/count_register.py        # register statistics
make -C test                                          # V-1 (fails in the jardin SIL run)
```
