# Root-cause analysis of the main problem clusters

Scope: the problems that still decide whether the vehicle can pass H12/H14/H15. Each cluster lists:

- the observations,
- every candidate cause found in the documents, plus causes this analysis adds,
- the evidence and its verdict,
- an engineering assessment.

The verdicts mean:

| Verdict | Meaning |
|---|---|
| **CONFIRMED** | A measurement or test discriminates this cause from the alternatives. |
| **REJECTED** | A measurement or argument rules it out. |
| **SUPPORTED** | Consistent with the data, but the alternatives are not excluded. |
| **ASSUMED** | Asserted in the documents without a discriminating test. |
| **OPEN** | Not examined. |

Evidence IDs V-n refer to `VALIDATION.md` and C-n to `CLAIMS_REVIEW.md`. The full list of problems is in `PROBLEM_REGISTER.md`.

---

## RC-1 Lateral drift over long unaided legs, and the interlock trips that follow (Jardín course)

**Observations**
- Vehicle runs:
  - Auto-test2, leg 3: "drifted left by several metres on the 150 s" (D-97).
  - Leg 1 ended 0.88 m right after a single ZUPT (D-100).
  - Leg 1 ended 0.16–0.28 m right with ≥ 20 s INIT, and 3–10 cm aligned on a bar (D-100).
  - `auto-test-3`: leg 1 180 mm right, leg 2 1.19 m right of the turning point, leg 3 tripped the interlock at the joint (`PHASE7_INTEGRATION.md`).
  - `new-p-test`: 15/45/70/130 mm right at 2/4/8/16 m (D-109).
- SIL: jardin fails on 5 of 12 seeds with `F_GND_INTERLOCK` at the start of leg 6. With the bound relaxed, the true cross-track error reaches 0.8–1.9 m (V-3, V-4).

**Candidate causes**

| # | Cause | Source | Evidence | Verdict |
|---|---|---|---|---|
| 1a | Gyro bias not converged at start (one ZUPT after reset) | D-100 | 0.88 m with one ZUPT, 0.16–0.28 m with ≥ 20 s | **CONFIRMED** (large effect, before/after comparison) |
| 1b | Start misalignment (aligned by eye) | `PHASE7_INTEGRATION.md` "Start alignment" | 0.16–0.28 m by eye against 3–10 cm on the bar | **SUPPORTED** (no controlled repeat, but large and consistent) |
| 1c | Extra gyro offset while driving (vibration on the soft mount), invisible to the ZUPT | D-97 | Wheels lifted ≤ 0.02 °/s against 0.08 °/s derived on the ground. Hard mount ≈ 0.18 °/s, velcro halved it | **SUPPORTED**. The mechanism is plausible and the bench comparison is real, but the magnitude rests on 4 runs whose single-run rates span a factor of 23 (V-5) |
| 1d | Residual drive offset after D-97 (−1.4e-3 → −1.31e-3) | D-108 | Three runs, five tape points, quadratic law (one parameter, plus alignment where needed) | **SUPPORTED by one run, otherwise ASSUMED**. `AUTO-8-16m` fits the pure quadratic exactly (ratio 4). `AUTO-8-16m-2` needs an alignment term and is then exactly determined, and `auto-run-1` has a single point. The correction (6 % of D-97) is smaller than the D-97 uncertainty (V-5) |
| 1e | Constant crab angle (tyre sideslip from L/R asymmetry, or axle skew) | D-109 | Four tape points, "linear in s" | **ASSUMED**. Four points do not separate linear from linear + quadratic (RMS 6.3 vs 4.3 mm, V-5). A bar-alignment error of 0.20° explains 42 % of the slope. The discriminating test (leg 1 reversed) was proposed and not run. The run-to-run spread (30–180 mm at 16 m) is as large as the effect |
| 1f | Floor cross slope | D-109 | "no visible cross slope" | **OPEN**. Not measured (reversal test pending) |
| 1g | Encoder heading corrupted by slip on paving | `PHASE7_INTEGRATION.md` "Encoders" | Leg 1: 128 mm = 33° of false turn | **CONFIRMED** as a fact. Irrelevant to AUTO because the heading comes from the gyro by design |
| 1h | Degraded slow-down stretches drive time and therefore heading error | D-98 | Leg 3 at 0.20 m/s took 150 s | **SUPPORTED** (follows from 1c). Mitigated by P808 0.30 |
| 1i | ZUPT at a corner re-estimates b_g and shifts the pose ≈ 0.2 m, so the next leg starts above `gnd_ey_max` | D-98 | SIL only | **SUPPORTED as the trigger** (all SIL trips are at s ≈ −1…0.2 m of a new leg, V-3). **REJECTED as the root cause**: estimate and truth differ by 0.5–1.3 m at the trip, and with the bound relaxed the true error reaches 1.9 m (V-4) |
| 1j | Corner overturn / wrong corner geometry | see RC-2 | – | **OPEN** |
| 1k | Radio transmissions disturbing the IMU during runs | `PHASE7_INTEGRATION.md` "Radio" | Glitches and `b_g` jumps while the HC-12 transmits | **CONFIRMED** as an effect. Avoided by logging over USB |

**Assessment**
1. The confirmed contributors (1a, 1b, 1k) have been removed procedurally: INIT ≥ 20 s, the bar, logging over USB. What remains is of the order of 0.5° in heading or 1e-4 rad/s in rate.
2. Each later decision attributed that residual to a single parameter from 1–4 runs:
   - D-97: rate, from 4 runs.
   - D-108: rate refinement, from 3 runs with 5 points in total.
   - D-109: crab, from 1 run with 4 points.
   The models are not identifiable from those data (V-5), and each new run was explained by a new term rather than used to test the previous one. **The three compensations (`ekf_bg_drive`, its refinement, `odo_crab`) are stacked on the vehicle without an independent verification run.** If the D-109 slope is partly start misalignment, `odo_crab` will steer the vehicle left on every run that is aligned better.
3. The SIL confirms the structural problem: without absolute aiding, a ~150 m course does not stay inside ±0.15 m. The project documents say this themselves (D-97 "absolute aiding … remains the way to close a lap"), yet all aiding is switched off by default (D-93: `lat_en` 0) and the jardin SIL has no edges in its world (0 edge events).
4. Relaxing the bound would hide the problem (V-4). The D-98 idea "no bound check in the first metre after a TURN" should not be adopted without an aided SIL run that bounds the **true** error.

**Recommended discriminating tests** (vehicle track, cheapest first):
1. Leg 1 forward and **reversed**, aligned on the bar, `odo_crab` = 0, tape at 4/8/16 m, three runs each.
   - A sign flip with direction means floor slope.
   - A constant sign means crab or skew.
   - Curvature means rate.
   - This replaces the D-108/D-109 fits with an identifiable data set.
2. The same pair with the compiled `odo_crab`, to verify the compensation with independent data.
3. Before any of these, record the actual alignment error of the bar method, for example by repeating the alignment 5 times and taping 1 m ahead.

---

## RC-2 "The 45° corner still turns too far"

**Observations:** the team describes it qualitatively (NEXT_TESTS T4, `CLAUDE.md` "≈ 4° too far"). The AUTO run of 2026-12-03 ended 1.19 m right after leg 2. The `W` test shows a gyro scale within ≈ 0.3 %, and `W` stops up to 1° **short** (`PHASE7_INTEGRATION.md` "Corners").

**Candidate causes**

| # | Cause | Evidence | Verdict |
|---|---|---|---|
| 2a | Gyro scale error (`imu_gz_scale`) | The `W` test agrees within 0.3 %. A 4° excess at 45° would need about 9 % | **REJECTED** as the main cause (the team itself notes "the W test contradicts a 9 % scale error") |
| 2b | **The course corner is not 45°.** `course_jardin.yaml` states "corners nominal except 3->4". The heading of every leg (survey item F-12) was never measured, and the closure fit pushes the whole residual into corner 3→4 | Added by this analysis. Nothing in the repository measures the corner angle | **OPEN, and the leading candidate.** If the real corner is about 41°, a correct 45° turn looks "4° too far" against the real path |
| 2c | Carried lateral offset from leg 1 plus the drift of leg 2, read as a heading error | Leg 1 ended 180 mm right in the same run; leg 2 is 13.47 m long | **SUPPORTED** as a contributor. 1.19 m after the 13.47 m leg is about 5.0° if it is pure heading, or about 4.5° after removing the 0.18 m carried from leg 1 (about 0.13 m lateral to leg 2 after the 45° turn). The end offset alone cannot separate corner overturn, leg-2 heading error and a wrong survey angle |
| 2d | Caster swing at the start of the leg after a turn (the D-55 mechanism) | D-55, on tiles | **ASSUMED** for the paving. The gyro sees the rotation, so it would show as a lateral offset, not a heading error |
| 2e | Turn controller tolerance | `W` stops up to 1° short | **REJECTED** (wrong sign) |

**Assessment:** NEXT_TESTS T4 proposes to set `imu_gz_scale = 0.9907·(1 + δ/45°)` from an AUTO measurement. If cause 2b holds, this would fold a survey error into the gyro scale, worsen every other turn (90°, 89.48°, the 135° chain) and contradict the `W` result. **Measure the real corner angle first** (survey item F-12: 3-4-5 triangle or offsets). Change `imu_gz_scale` only if both a static `W45` and the AUTO corner show the same excess against a measured reference.

---

## RC-3 S2 ground classification geometry (tilt, height, placement)

**Observations**
- The S2 geometry was changed five times: 13–19° design (D-46) → 15° (D-79) → `lat_h` 0.0865 (D-91) → `lat_y` 0.215 (D-95) → 30° / 0.088 m (D-96).
- The S2 placement distance followed: 0.436 → 0.50 → 0.538 → 0.367 m.
- After the remount, the flat path was classified `EDGE_UP` because the parameters were stale (D-96).
- S2 was saturated by sunlight indoors (D-91), and H9b failed outdoors at 15° (`PHASE3_SENSORS.md`, H9b run).
- On leg 3 S2 saw the raised joint as `EDGE_UP` and never reported `GRASS` (`PHASE7_INTEGRATION.md`).

**Candidate causes and checks**

| # | Cause | Evidence | Verdict |
|---|---|---|---|
| 3a | Parameters not updated after the remount | The 158–162 mm reading with the 15° parameters gives h = 41 mm against h0 86.5 | **CONFIRMED** |
| 3b | New parameters (30°, 88 mm) still inconsistent with the reading | 158–162 mm at 30° gives h = 79–81 mm, not 88. At h = 88 mm it means θ = 32.9–33.8° (V-5) | **OPEN, new finding.** About 9 % in height or about 3–4° in tilt. LATCAL on flat ground has never been run (REQ-VL-10 open) |
| 3c | Roll of the IMU board (soft mount, 5–8° reported) enters θ_eff of REQ-LAT-07 | D-96; NEXT_TESTS item 5; `PHASE3_SENSORS.md` measured 1.29–1.36° earlier | **CONFIRMED** as a risk. Its size depends on the date: 1.3° before the remount, up to 5–8° on the soft mount. The roll correction then uses a wrong roll, about the same size as the 3b discrepancy |
| 3d | Sunlight saturates S2 (status 2) | Hand-shading test (D-91) | **CONFIRMED** indoors. Outdoors after the 30° remount and the hoods, **OPEN** (H9/H9b not passed) |
| 3e | The edge observation point is the beam-axis footprint centre | D-85, `gnd_edge_d` = 0 | **ASSUMED**. Explicitly "the real transition point comes from H9b" |
| 3f | The path-line placement of D-15 (0.20 m) puts the boundary in the S2 blind zone | D-85 geometry | **CONFIRMED** by geometry. The course now uses taped offsets and S2-specific placement; `course_rect10.c` still has 0.20 m (team decision) |

**Assessment:** every edge update (D-85, D-101 with a 10σ gate) converts S2 range into a lateral position through `lat_h`, `lat_tilt`, roll and `lat_y`. A 3–4° tilt error at 30° shifts `D_obs = lat_h/tan θ` from 152 mm to about 130 mm, a 2 cm bias in each edge update, and `veh_w` (and hence `lat_y`) is still `[MEASURE]`. LATCAL plus a measured `veh_w` should precede `lat_en` 1 and the D-101 edge updates on the vehicle.

---

## RC-4 False front readings (F1/F2) and the evasion chain

**Observations**
- F1/F2 at 91 mm, horizontal, see the ground at about 0.7 m, so the governor holds 0.25 m/s (D-100).
- Status 4/7 wraps made `F_FWD_STALE` fire indoors (D-102).
- Unflagged wraps (st 0, 0.07–0.15 m, about 2300 kcps) held the flying evasion at v = 0 (D-104, D-105).
- EVADE handed over to DRIVE while still 0.2 m off the path, causing `F_GND_INTERLOCK` (D-106).
- F2 dropped out once (`PHASE7_INTEGRATION.md`).

| # | Cause | Evidence | Verdict |
|---|---|---|---|
| 4a | Horizontal mounting at 91 mm puts the lower ROI edge on the ground | Valid status at dusk, about 0.7 m | **CONFIRMED**. Fix (tilt 5–6°) not done; mitigated by `fwd_slow_range` 0.6 |
| 4b | Short distance mode wraps targets beyond about 1.3 m (st 4/7) | VL53L1X behaviour, classroom logs | **CONFIRMED**. Fixed by mapping 2/4/7 to free (D-102) |
| 4c | Unflagged wraps caused by a bright target behind the box (ceiling lamp) | Signal equal to the real box at 1.1 m; "a real target at 0.1 m would return far more" | **ASSUMED**. The lamp was not removed or covered for a repeat. The mitigation (D-105) is **off by default** (P639 = 0) and its threshold P640 is `[MEASURE]` (V-7) |
| 4d | Jump filter skipped after a free sample | Code `fwd.c:45` | **CONFIRMED and still open** (D-104 item 2, V-7). One phantom sample after a free one is accepted at once, and this also affects the reflex |
| 4e | Offset profile faster than `nav` can follow | Log `test-auto-evade4-short-path.log` | **CONFIRMED**. Fixed by the hand-over condition (D-106); host test only |
| 4f | F2 dropout from the connector | Team note | **ASSUMED**, not checked |

**Assessment:**
- D-102 → D-103 → D-104 → D-105 → D-106 were written on one classroom afternoon. Each fix exposed the next problem, and all were verified in host tests only.
- The safety net of every AUTO run, the reflex gate H10, is still open (NEXT_TESTS T2 calls it "the only safety gate still open"), and the tilt-up (T3) is not done.
- Before any outdoor run with `evd_en` 1, run:
  - H10,
  - T3,
  - the measurement for P640,
  - a decision on the 4d hole.

---

## RC-5 IMU data corruption (SPI bytes, radio)

**Observations**
- 0.2 % of samples have corrupted high bytes (gyro y/z, temperature −33 °C / 1279 °C) (D-77, D-81, D-82).
- An HC-12 that is transmitting corrupts the IMU (glitches, `b_g` jumps, roll/pitch run-off); plugged in but silent, it does not (`PHASE7_INTEGRATION.md`, `0b04abd`).
- HC-12 overheating on 3.3 V was resolved by moving it to 5 V (D-71).

| # | Cause | Evidence | Verdict |
|---|---|---|---|
| 5a | SPI clock too fast for the wiring | D-82 adds a live prescaler for an A/B test | **OPEN**. The A/B result is not recorded anywhere |
| 5b | Supply spikes from HC-12 transmit bursts (+20 dBm, D-71) | `PHASE7_INTEGRATION.md`: "open: supply (spikes, add 220–470 µF, `AT+P4`) or firmware (USART1 and SPI1 on DMA2)" | **SUPPORTED** (correlation with transmit) |
| 5c | A firmware interaction: USART1 and SPI1 on the same DMA controller, or ISR timing | Same row | **OPEN** |
| 5d | 5a and 5b are the same mechanism (marginal SPI signal integrity disturbed by supply or RF) | Added by this analysis: both show byte-level corruption of the same reads | **OPEN**. Worth testing together: the prescaler A/B with the radio transmitting and silent |

**Assessment:** the glitch filters (D-77, D-81) mitigate the symptom and work as designed. The root cause is unresolved, and H11/H11b (binary radio) cannot pass while transmitting disturbs the IMU. The cheapest discriminating test is a 2 × 2 matrix of SPI prescaler /16 or /64 against radio silent or transmitting, reading the `glitch G/T spi D` counters.

---

## RC-6 Odometry: H6 never passed (casters)

**Observations:**
- UMBmark gives 3.1–4.4° over-rotation per corner.
- H6 return errors were 115–1000 mm before the D-55 parameters. After them: 20–50 mm without a caster event and about 300 mm with one. The 2026-11-21 repeat gave 190–494 mm. The limit is < 10 mm (D-55, D-72; `PHASE1_CALIBRATION.md`).

| # | Cause | Verdict |
|---|---|---|
| 6a | Caster swing after a turn rotates the body while the wheels slip, invisible to the encoders | **SUPPORTED**. Rotation tests give 1.43°/90°, consistent with the parameters; outliers line up with caster events. The caster service was never done |
| 6b | Wrong effective wheelbase | **REJECTED** as the main cause. P203 comes from the rotation test |
| 6c | Wheel ratio | **MITIGATED** (D-72, from straight-line drift) |

**Assessment:**
- Phase 2 started before H6 by a recorded team decision (D-56). The gyro makes H6 largely irrelevant for AUTO heading.
- Two consequences remain open:
  - All odometry scale values were measured on lecture-room tiles, while the course is stone paving. `PHASE1_CALIBRATION.md` asks for a re-check of `odo_m_per_cnt` there, and none is recorded.
  - The caster mechanism (6a) is the same one listed as 2d. It has never been characterised on paving.

---

## RC-7 Process and traceability (cross-cutting)

| # | Problem | Evidence | Effect |
|---|---|---|---|
| 7a | Host gate red | `make -C test` exits 2 on `main` (V-1) since 2026-12-01 (V-2). `CLAUDE.md` claims "SIL green" | Regressions in `msn`/`nav`/`ekf` cannot be detected by the gate. Every later change (D-101 … D-109) was merged on a red gate |
| 7b | Vehicle track ran ahead of its gates | Phase 2 before H6 (D-56), vehicle work ahead of phase-3 gates (D-80), phase-7 field runs and phase-6 classroom evasion with H9, H9b, H10, H11b, H12 open | Contradicts `CLAUDE.md` "vehicle track stays strictly gated". Recorded as decisions in some cases (D-56, D-80, D-93), not in others (D-103 … D-106 classroom runs with `evd_en` 1 before H10) |
| 7c | History rewritten | Orphan root `1feef9f`; the phase-5/6 commit hashes cited in the docs do not exist in any remote ref (V-6) | Evidence for D-90 … D-92 cannot be checked from `main`. The `phase3-sensors`/`phase4-telemetry` branches are the last copies of those commits |
| 7d | D-ID renumbering | D-63 → D-70 (`b0df1d5`), D-80 → D-81 (`8a2d96a`), and the GUI decision D-100 → D-102 → D-104 → D-107 (merge commits) | Commit messages that cite a D-ID before its renumbering point at a different decision (`GS_GUI_PLAN.md` notes this for D-100). Parameter IDs are protected by a rule; D-IDs are not |
| 7e | Stale documents | See `CLAIMS_REVIEW.md` §3 (for example `com1_mode` default, `w_right`, "seed 12345 passes", the CLAUDE.md S2 offset 0.436 m, the D-101 text "leg-3 split waits") | The same question gets different answers depending on the document read |
| 7f | Test traceability | 101 of 184 REQ-IDs not named in any test (V-8) | The CLAUDE.md rule is not met for some pure modules |
| 7g | Host tests do not use the vehicle defaults | `-DEKF_BG_DRIVE=0.0f -DODO_CRAB=0.0f` in `test/Makefile` | The SIL never exercises the compensations that run on the vehicle (by design, but it is a blind spot) |
| 7h | Schedule | H12 and H16 due in week 13 (spec §14.4/§15). The spec header gives 2026-11-30 = week 11 and 2026-10-14 = week 6: 47 days for a difference of 5 course weeks. The repository does not say whether there were non-teaching weeks | H16 (Release `-O2` on the vehicle) has not been run; ARM Release was only checked on `phase4-telemetry` |

**Assessment:**
- 7a is the most important process finding. The project's own rule (D-29) would have stopped the merges after 2026-12-01.
- There are two ways to make the gate meaningful again. One is to fix the jardin SIL through aiding in the SIL world (edges or landmarks), not by relaxing the bound. The other is to state explicitly in the spec that the jardin run is an informational run with a pass-rate threshold, and change `test/Makefile` to match.
