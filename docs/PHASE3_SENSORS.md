# Phase 3 — ToF sensors and guidance

Gate for `FIRMWARE_SPEC.md` §15 phase 3: H9, H9b, H10, SIL on `rect10`, `t_gnd`, `t_fwd`, `t_map`, `t_nav_*`, `t_msn`, `t_lat_tilt` green. Vehicle work starts only after H7/H8 (phase 2); host-track work may run ahead (D-29).

## Status (2026-11-29)

**Summary.** Host code and SIL done on branch `phase3-finish` (2026-11-28): `gnd`, `fwd`, `map`, `nav`, `msn`, `drv` VEL, S2 edge updates into the EKF (D-85), interlock replacement (D-84), `t_lat_tilt`, `test/sim_vehicle.c` (D-86, run by `make -C test`). `msn` is wired into `app.c` and owns the modes; console `MODE MANUAL|AUTO`, `RUN`, `M` (D-87); the BENCH reflex rule (P637) lives in `msn`. `7019e63` flashed 2026-11-29 (bench findings D-91).

**Open:** gates H9, H9b, H10, H12 on the vehicle; repeat `LATCAL` without a wall in the footprint (§3 item 4); S2 angle after the failed H9b; `F_GND_STALE` for S2; D-15 path offset for S2 (§4 item 5, D-85); `lat` (phase 5).

| Item | State |
|---|---|
| Sensor set | decided, spec D-70: F1, F2, S2, optional L1; G1–G4 and S1 not fitted |
| CubeMX | done since `f126577`: I2C1/I2C2 400 kHz IT, all XSHUT outputs low, EXTI PA15/PA12. No regeneration needed for D-70 |
| SIL | `test/sim_vehicle.c` (D-86), built and run by `make -C test`: rect10 finished in 188 s, true waypoint errors 10.1 / 13.5 / 10.0 cm (estimate 10.2 / 14.1 / 10.7 cm), no interlock trip, box scenario stops 21.6 cm before the box and completes. Criterion < 20 cm; finding on the grass scatter in D-86 |
| Host code | `gnd` (S2), `fwd`; `map` with `course_rect10` (hand table), `nav` (follow, final, turn), `msn` (modes, AUTO without evasion, RECOVER, start conditions), `drv` VEL mode, `prof_plan_v0` (D-75). Tests `t_gnd`, `t_fwd`, `t_map`, `t_nav_line/final/turn`, `t_msn`, `t_drv_vel`, `t_lat_tilt` (S2 geometry of §7.13.4 by ray cast: gnd height/class for flat, edging, drop, wall at θ 13/15/19°, roll ±2°; the `lat` parts REQ-LAT-04 `r_lat`, REQ-LAT-05 reach clamp, REQ-LAT-06 notch threshold and REQ-VL-08 `VL_CFG` tilt have no code before phase 5 and are not tested); `t_nav_turn` asserts 0.35° instead of 0.2° (D-75 item 9). `gnd` interlock from S2 `EDGE_UP`/`DROP` and the EKF cross-track limit 621 `gnd_ey_max` in `msn` (D-84); S2 edge events into `ekf_update_edge` by `msn_aid_edges()` with parameters 622 `gnd_edge_d`, 650/651 `lat_x`/`lat_y`, tests `t_edge_aid` (D-85). Wired into the app by D-87 (row App) |
| Vehicle code | `vl.c` complete for D-70 (D-73): init with the ST ULD v3.5.5 (XSHUT sequence, address, short mode, TB 20 ms, ROI, start ranging, F2 10 ms after F1); run time polled, interrupt-driven I2C2 state machine (ready → 17-byte result → clear), REQ-VL-03 timestamps, bus recovery (REQ-VL-04). S2 feeds `gnd`; console `VL` shows range, status, signal, ambient, age and the S2 class; `VLS` stream and `LATCAL` (D-79). `fwd` is fed from F1/F2; reflex brakes `BENCH` moves with P637 = 1 (D-83). Not run on the vehicle |
| App | `msn` wired into `app.c` (D-87), Debug build clean, **not flashed**: `S_CTRL` order ekf → edge updates → gnd → fwd → msn → drv; console `MODE MANUAL`, `MODE AUTO`, `RUN`, `M <mm/s> <mrad/s>`; BENCH reflex (P637) now inside `msn`; `F_FWD_STALE`, speed governor and `F_IMU_TIMEOUT` R3 in AUTO live. First vehicle checks below (section 4) |
| Course drive | D-92 (2026-11-30): `a` prints the EKF pose (`POSE`), `tools/track_plot.py`, survey sheet `docs/COURSE_SURVEY.md`, skeleton `tools/course_jardin.yaml`; not flashed yet |
| Not started | `lat` (phase 5), `course_gen.py`; `F_GND_STALE` for S2 and R3 for `F_VL_BUS*` in AUTO (D-87 open) |
| Wiring | F1, F2, S2 connected (team, 2026-11-24) |
| Vehicle | `6f69484` flashed 2026-11-29, all sensors answer at boot. Bench (D-91): F2 reads ≈ 17 mm short → 608 `vl_off_f2` 0.017; S2 `lat_h` measured 86–87 mm → 671 default 0.0865; S2 gives status 2 in indoor sunlight; hoods for S2 and L1 are being built (§3 item 4a). **`7019e63` flashed 2026-11-29** (`HELLO` shows it): S2 on flat floor `PATH`, `st 0`; phase-0 regression runs (§4.1). F2 with the offset matches F1. **H9b first run outdoors failed (item 5 note): at 15° and 334 mm slant range S2 gets too little signal against sunlight.** Open: decide the S2 angle (steeper bracket, D-79 to revise) or a longer timing budget; roll offset ≈ 1.3° |

Open decisions (spec OQ-12): path-line offset of D-15 for S2 (0.20 m does not hold, D-85); L1 geometry at 45°; L1 distance mode and ROI.

## 1. Sensor set (D-70)

| ID | Name | Mount | View | Purpose |
|---|---|---|---|---|
| 4 | F1 | front left | forward, horizontal | reflex, speed governor (`fwd`) |
| 5 | F2 | front right | forward, horizontal | reflex, speed governor (`fwd`) |
| 7 | S2 | right side, `lat_h` above the path | right, tilted down by `lat_tilt` (wedge bracket, §7.13.4) | ground class, edge events (`gnd`), right side state |
| 6 | L1 | on top of the vehicle, optional | horizontal, yaw ≈ 45° from +x towards the path | landmarks (`lat`, phase 5) |

IDs 0–3 (G1–G4) are not fitted and are reported absent at init.

## 2. Wiring (all on I2C2, spec §4.3)

All modules share the bus. Breakout type `[VERIFY]`: most VL53L1X boards have `VIN GND SCL SDA GPIO1 XSHUT`, a regulator and pull-ups; check before connecting.

| Signal | Board pin | NUCLEO-F446RE | Morpho | Note |
|---|---|---|---|---|
| Supply | VIN | 3V3 | CN7-16 | all sensors; with 3V3 the pull-ups on the boards pull to 3.3 V |
| Ground | GND | GND | CN7-20 | |
| I2C2 SCL | SCL | PB10 | CN10-25 | all sensors |
| I2C2 SDA | SDA | PC12 | CN7-3 | all sensors |
| F1 XSHUT | XSHUT | PB14 | CN10-28 | GPIO1 open |
| F2 XSHUT | XSHUT | PB15 | CN10-26 | GPIO1 open |
| S2 XSHUT | XSHUT | PB1 | CN10-24 | |
| S2 data ready | GPIO1 | PA12 | CN10-12 | EXTI, falling, pull-up |
| L1 XSHUT (optional) | XSHUT | PB0 | CN7-34 | CubeMX label `XSHUT_S1` |
| L1 data ready (optional) | GPIO1 | PA15 | CN7-17 | CubeMX label `VL_S1_INT` |

- Pull-ups: the spec wants 2.2–4.7 kΩ in total per bus. Several boards in parallel add up (four boards with 10 kΩ each give 2.5 kΩ). Measure SCL and SDA to 3V3 with the sensors connected and the board unpowered.
- Keep SCL/SDA short and away from the motor cables; at 400 kHz a long ribbon to the front sensors is the usual failure.
- I2C1 (PB8/PB9) and `XSHUT_G1..4` (PC0–PC3) stay unconnected.

## 3. First bench checks

1. [ ] Unpowered: SCL→3V3 and SDA→3V3 2.2–4.7 kΩ with all sensors connected; 3V3–GND no short.
2. [x] Boot log (wiring check, works now): *(2026-11-29: F1, F2, S2, L1 `OK`, G1–G4 `absent`)*
   ```
    9 vl G1    absent      (G1–G4 not fitted, D-70)
    ...
    9 vl F1    OK
    9 vl F2    OK
    9 vl L1    absent      (optional, not connected)
    9 vl S2    OK
   ```
   `absent` on a connected sensor: its XSHUT wire or the sensor's supply; it never booted or did not answer at 0x29. `FAIL 3` (bus) / `FAIL 2` (timeout): SDA/SCL, pull-ups, or a second sensor still answering at 0x29. `FAIL 4` (range): wrong model ID, not a VL53L1X. Swap two XSHUT wires and the names swap: that proves the assignment.
3. [x] `VL` at rest: every fitted sensor `st 0`, age < 30 ms, range plausible. Then F1/F2 against a box at 0.3, 0.5, 1.0 m; ranges within ±2 cm. *(2026-11-29 on `6f69484`, box at 20/30/40/50 cm: F1 −2/−1/+2/−13 mm, F2 −19/−18/−16/−24 mm → `vl_off_f2` 0.017, D-91; F2 re-check on `7019e63`: matches F1, team report)*
4. [ ] S2 on its 15° bracket (D-79): measure the optical centre height above the floor → `P671=<m>`; on flat floor `LATCAL` gives `tilt` within 1° of `lat_tilt` (REQ-VL-10). Expected flat slant range `lat_h / sin 15°`: 334 mm at the measured 86.5 mm (D-91). *(2026-11-29: `lat_h` 86–87 mm → 0.0865 m, expected 334 mm. First `LATCAL` on `7019e63`: r 366.0 mm, n 52, tilt 13.67° (lat_tilt 15.01°, roll 1.29°): **not valid**, a wall ≈ 40 cm to the right was inside the footprint (20.9–65.7 cm) and pulls the median long. Repeat with ≥ 0.8 m free to the right. Roll 1.29° on a nominally level floor: check whether the floor or the IMU mounting gives it; with roll the expected range is `lat_h / sin(lat_tilt + roll)` ≈ 308 mm)*
4a. [ ] Hoods for S2 and L1 (D-91, REQ-VL-09): clear ±15.5° around the beam axis (emitter cone ≈ ±13.5° independent of the ROI, + 2°), matte black inside, no cover glass. S2: flat roof ≥ 5 mm above the lens centre (top ray at +0.5°), side cheeks opening ≥ 15.5°, nothing below. L1: roof height ≥ 0.28 × roof length above the lens centre, or angled up. Checks with `VL`: aimed into free space → `st 2`/jumping range, never a constant short range (hood echo); S2 on flat floor with hood equals hand-shaded within a few mm in range and signal, then `LATCAL`; in the sunlight that failed before S2 stays `st 0`. Fallback for outdoors: `P600` 33 or 50 ms.
5. [ ] **H9b** (D-79), console log on USB (`screen -L -Logfile tools/data/<date>/h9b.log …`), vehicle standing:
   - `VLS flat` on bare flat path, wait ≥ 20 s (1000 results at 50 Hz), `VLS` → flat-path check ±5 %.
   - Edge at D = 15, 20, 25, 30, 40 cm from the sensor (measured horizontally): `VLS d15` … `VLS` per distance and per edge type (path/grass, edging, kerb); label e.g. `grass_d20`, `edge_d25`.
   - The same flat and one edge run on a ±2° roll wedge (`VLS roll+2`, `VLS roll-2`): z changes < 1 cm with roll compensation.
   - A post and a wall inside the footprint (`VLS post`, `VLS wall`); one flat run with F1/F2 aimed at a near wall (crosstalk).
   - Evaluate: `python3 tools/vls_eval.py tools/data/<date>/h9b.log --h <lat_h> --tilt-deg 15 --expect grass_d20=GRASS --expect edge_d25=EDGE_UP …` (95 % between `D_near` 20.9 and `D_far` 65.7 cm at `lat_h` 86.5 mm, D-91; an edge at 15 cm is outside the footprint, use 25, 30, 40, 50, 60 cm).
   - *First run 2026-11-29 outdoors, sun, hood on S2, `7019e63`, log `tools/data/2026-11-29/h9b.log` (labels in mm: `flat`, `grass_d460…d100`, `kerb_d570…d145`, `bin_d490…d122`, `bin_pass`, `binpass2`, `edge_*` = lateral drop): **not passed, S2 is nearly blind on sunlit ground at 15°.** Ambient 6 000–18 000 kcps (indoors ≈ 300). Flat path at the expected 334 mm: 2.6 % status 0, 24 % sigma fail, 68 % signal fail (signal ≈ 500 kcps, below the ULD default limit of 1024 kcps). Validity follows the slant range: r ≈ 300 mm ≈ 10 %, ≈ 230 mm ≈ 50 %, < 200 mm 90–100 % (signal 4 000–6 000 kcps). The few valid long-range samples read long (flat r_med 428 mm), so `flat` and `edge_*` show DROP. Close grass reads z ≈ +25…29 mm with spread 3–5 mm, i.e. `EDGE_UP`, not `GRASS` (the grass stands above the paving). Kerb at 145 mm: `EDGE_UP` 96 % (pass). Bin legs at realistic distances (≥ 220 mm) and `bin_pass`: no `EDGE_UP` sample at all, but with only 10–30 % valid samples. `LATCAL` at the start: r 319 mm from n 4, tilt 15.73°, roll 1.36° (roll again ≈ 1.3°, see item 4). Next: steeper bracket or longer timing budget, see the status row.*
6. [ ] H9 (S2 outdoors, noon and afternoon, `--min-correct 99`), H10 (reflex, D-83): `P637=1`, then `D<mm>` towards a box at the H10 speeds; the console prints `REFLEX v= r= d_stop=` at the brake and `REFLEX STOP r0= r=` at rest (stopping distance r0 − r, must not reach 0). `P637=0` again afterwards.
   - *H10 outdoors 2026-11-29 on `7019e63`, black bag in sun, over the radio (logs `tools/data/2026-11-29/h10.log`, `radio_idle.log`). First run hit the bag: `P637` was 0 (default after every reset, not stored). With `P637=1`, all stopped before the bag:* 
     *0.10 m/s: brake at 164 mm (d_stop 169), rest 155 mm. 0.25 m/s: 221 → 196 mm (d_stop 238). 0.30 m/s, 6 runs: brake at 253–268 mm (d_stop 267–273), rest 200–240 mm, stopping distance 21–60 mm (model `fwd_t_lat`/`fwd_a_brake` predicts ≈ 120 mm). The brake comes 4–20 mm after d_stop: the black bag in sun first gives a valid F1/F2 range at ≈ 255–265 mm, and at rest at 229–240 mm F1/F2 read `st 2` again (ambient 9 000–20 000 kcps). 0.45 m/s with the black bag was not run.*
     *Light box, same day: 0.25 m/s brake at 235 mm, rest 219 mm; **0.45 m/s brake at 364 mm (d_stop 397), rest 236 mm, stopping distance 128 mm** (model ≈ 250 mm). H10 criterion (stop before contact at 0.1/0.3/0.45 m/s) met outdoors, 0.45 m/s with the light box only.*
     *Static `VL` in sun (`radio_idle.log`, comment-to-block assignment from the operator notes, to confirm): black bag at 2/1/0.5 m no valid F1/F2 sample (st 1/2/4), at 0.25 m F1 8/8 valid (r 252–272 mm), F2 3/8; white bag at 2/1/0.5 m none, at 0.25 m F1 2/16, F2 4/16 (mostly st 1, sigma fail: the sunlit white bag raises the ambient). Ambient 9 000–20 000 kcps. In sun F1/F2 see either bag only from ≈ 0.3 m; the reflex works because the brake is strong, the speed governor (`fwd_slow_range` 1.0 m) gets no input outdoors.*
   - *Radio during H10: uplink characters are lost outdoors (once 8 Enter until `D2500` arrived; `D-250` arrived as `D-25`), downlink bytes corrupted when the motors start or stop; ground FTDI VCC measured 5 V, no foreign traffic with the vehicle off. Lost digits change a command, so check every echo. Open: echo count over distance, vehicle HC-12 on a separate supply, antenna placement.*

## 4. First checks of the wired `msn` (not run yet; vehicle track, after H7/H8 and with `FEAT_IMU` as for the test)

1. [x] Phase-0 regression, same as H3: `D300`, `D1000`, `D5000` end within 2 mm, `S` shows `BENCH` during the move and `IDLE` a moment after it; `W90`, `-30` (open loop, dead-man), `s` and `MODE IDLE` behave as before; `FAULTINJ 4` (Debug) ends in `FAULT`, `CLEAR` returns to `IDLE`. *(2026-11-29 on `7019e63`: runs, team report; end errors not logged)*
2. [ ] `P637=1`, `D<mm>` towards a box: `REFLEX v= r= d_stop=` at the brake, `REFLEX STOP r0= r=` at rest, `S` shows `IDLE` afterwards (H10 as in D-83; the rule is now in `msn`). `P637=0` again.
3. [ ] `MODE MANUAL`, `M 100 0` repeated at 2 Hz: the vehicle drives, without a repeat it stops after 0.5 s (`EV` shows `EV_MAN_TIMEOUT`); a box in front of F1/F2 blocks forward motion, reversing and turning stay possible; `MODE IDLE` leaves.
4. [ ] `MODE AUTO` on the table (wheels in the air or the vehicle on blocks): refusal reasons print (`vehicle moving`, `fault active`, `F1/F2/S2 not fresh`, `IMU not alive`; bench supply needs `P813=1`); with all conditions met `AUTO_INIT` runs (`EV_STATE` entries in `EV`), then `s` gives `AUTO_STOPPED` and `MODE AUTO` resumes.
5. [ ] Course: the physical placement of the right boundary must be `lat_y + D_obs` ≈ 0.367 m from the path line for S2 (D-85 with `lat_h` 88 mm and 30°, D-96, `lat_y` 0.215 m, D-95; 0.538 m at 15°; 0.50 m with `lat_y` 0.175 m, 0.436 m at 7 cm); `course_rect10.c` still says 0.20 m. Decide before H12.
