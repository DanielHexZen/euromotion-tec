# Limitations and constraints found

These are the limits the project has run into: physical, sensor, model, test-rig and process limits. Each entry says where it was found, its consequence, and whether it is a hard limit or can be lifted.

- **Hard limit:** cannot be removed by firmware or parameters.
- **Soft limit:** can be lifted with work or a decision.

References use the decision IDs of `docs/FIRMWARE_SPEC.md` §18.2 and the evidence IDs of `VALIDATION.md` (V-n).

## L-M Mechanics and vehicle

| # | Limit | Source | Consequence | Kind |
|---|---|---|---|---|
| L-M1 | Caster swing after a turn: the body rotates while the wheels slip, and the encoders do not see it | D-55, D-72 | H6 (< 10 mm) unreachable without caster service; odometry-only heading is unusable after turns | Soft (caster service never done) |
| L-M2 | Wheel slip on the stone paving: the wheel difference showed 33° of false turn on leg 1 | `PHASE7_INTEGRATION.md` | Encoder heading useless outdoors; distance still good to about 0.3 % | Hard (surface). Design answer: heading from the gyro |
| L-M3 | Left/right motor asymmetry: duty ≈ 478/450 at the same speed; motors differ by 12 % at equal duty | D-109; `CONCEPT_REV_F_CHANGES.md` | Possible sideslip (crab) and steering bias; feedforward per wheel | Hard (hardware); compensated |
| L-M4 | Gear backlash not measured (`odo_backlash_l/r` = 0) | `PHASE1_CALIBRATION.md`, P204/P205 | Error at every reversal (`D-500` −4 %, `sync_max` 6.1 mm, D-53) | Soft |
| L-M5 | All odometry calibration was done on lecture-room tiles | `PHASE1_CALIBRATION.md` 2026-11-21 | `odo_m_per_cnt` on the course surface has not been checked | Soft |
| L-M6 | Vehicle width `veh_w` not measured (P660 `[MEASURE]`); `lat_y` derives from it | D-95 | S2 lateral position and every edge update depend on an assumed value | Soft |
| L-M7 | IMU on a soft (velcro) mount: roll up to 5–8° | D-96, `NEXT_TESTS.md` | Roll enters the S2 height model (REQ-LAT-07) | Soft (fix the board level) |

## L-S Sensors

| # | Limit | Source | Consequence | Kind |
|---|---|---|---|---|
| L-S1 | LSM6DS3 instead of LSM6DSV (availability). DRDY at 820.85 Hz (−1.46 %) | D-42, D-78 | Noise and bias behaviour of the cheaper part; H7 criterion relaxed | Hard |
| L-S2 | Gyro offset while driving (vibration): about 0.08 °/s left after the soft mount, ZUPT-blind | D-97 | Lateral error grows with drive time squared without aiding; compensated by one constant whose value is weakly determined (V-5) | Hard per mount; soft with a better mount |
| L-S3 | IMU SPI byte corruption in 0.2 % of samples; HC-12 transmission corrupts the IMU | D-77, D-81, D-82; `PHASE7_INTEGRATION.md` | Glitch filters required; radio has to be silent during runs, so H11/H11b and live telemetry conflict with navigation | Soft (root cause open, RC-5) |
| L-S4 | VL53L1X short mode: unambiguous range about 1.3 m; wraps beyond it (st 4/7, and unflagged st 0) | D-102, D-104, D-105 | Phantom near readings indoors; alias filter needs P640 measured | Hard (sensor); mitigated |
| L-S5 | VL53L1X in sunlight: S2 status 2 (signal fail) | D-91, H9b | Ground classification blind outdoors unless hooded or tilted steeper | Soft (hoods, 30° mount); H9/H9b open |
| L-S6 | F1/F2 at 91 mm, horizontal: the lower ROI edge sees the ground at about 0.7 m | D-100 | Governor slows to 0.25 m/s; flying evasion would trigger outdoors (D-103) | Soft (tilt up 5–6°) |
| L-S7 | Dark targets in sun give a valid F1/F2 range late: black bag first at about 255–265 mm; brake 4–20 mm after `d_stop` | `PHASE3_SENSORS.md` H10 runs | The reflex margin depends on target reflectance; the stopping-distance model is about 2× conservative (unexplained) | Hard (sensor) |
| L-S8 | One ground sensor, right side only (no G1–G4, no S1) | D-70, D-84 | Left side bounded only by the EKF cross-track estimate; evasion only to the right | Hard (sensor set) |
| L-S9 | S2 sees a feature only near the beam footprint (`D_obs` = 0.152 m at 30°); the boundary must sit at the S2 placement distance | D-85, D-96 | Path-line placement tied to the sensor geometry; the reference D-15 distance (0.20 m) is inside the blind zone | Hard (geometry) |
| L-S10 | L1 reach `lat_r_max` 1.2 m; bin faces at 1.285 m | `PHASE7_INTEGRATION.md` | The only landmark of the course is out of reach unless 653 is raised and L1 is mounted further right | Soft |
| L-S11 | A person near the right side triggers S2 `EDGE_UP` and L1 | `PHASE7_INTEGRATION.md` | With the D-101 10σ edge gate, a foot can pull the estimate by up to its innovation | Operational (keep the right side clear) |

## L-E Estimation and control

| # | Limit | Source | Consequence | Kind |
|---|---|---|---|---|
| L-E1 | Without absolute aiding, the cross-track error on the Jardín course reaches 0.8–1.9 m true in the SIL; estimate and truth differ by 0.5–1.3 m at the trip | V-4 | `gnd_ey_max` 0.15 m trips on about 40 % of seeds; relaxing it hides the error | Hard without aiding |
| L-E2 | Residual leg-1 error after compensation: run-to-run spread 30–180 mm at 16 m | D-109 | No single constant can do better than the spread | Hard without aiding |
| L-E3 | Compensation constants (`ekf_bg_drive`, `odo_crab`) are single values, with the same sign in reverse, and may depend on speed, load and surface | D-97, D-108, D-109 | Valid only for the conditions where they were fitted | Soft (characterise) |
| L-E4 | SIL accuracy: waypoint estimates 10–17 cm against the 5 cm target of §14.2 (`[VERIFY]`) | D-44, D-86 | The SIL gate uses 20 cm | Soft (landmarks) |
| L-E5 | The 50 Hz single slot (D-1, D-30) and a 2-step slip detector (D-43) | D-1, D-43 | Slip shorter than 40 ms is not flagged | Design limit |
| L-E6 | The edge gate is 10σ (`ekf_gate_edge` 100) on expected edges | D-101 | Accepts large first corrections, and spurious edges too | Design trade-off |

## L-C Communication

| # | Limit | Source | Consequence | Kind |
|---|---|---|---|---|
| L-C1 | HC-12 at 9600/19200 Bd; radio TX buffer 128 B | D-28, D-35, D-51 | Console output chunked; `POSE` lines dropped over the radio | Hard (link) |
| L-C2 | Radio loses characters outdoors; binary mode not commissioned (H11b open) | D-92, D-93 | Field logs over USB only, which needs a tethered laptop during runs | Soft |
| L-C3 | Parameters in RAM only, lost on every reset | D-7 | Field values have to be retyped or come from presets (GUI); the vehicle defaults must be compiled and flashed | Design limit |
| L-C4 | The first uplink frame after `BIN` is lost | `a181ba9` | GUI sends a `PING` first | Mitigated |

## L-T Test rig and verification

| # | Limit | Source | Consequence | Kind |
|---|---|---|---|---|
| L-T1 | Host tests and SIL build with `EKF_BG_DRIVE` = 0 and `ODO_CRAB` = 0 (ideal gyro) | `test/Makefile` | The vehicle compensations are only unit-tested, never in the closed loop | Design choice; blind spot |
| L-T2 | The jardin SIL world has no edges (0 edge events) and the course has no waypoints | `PHASE7_INTEGRATION.md`, V-4 | The run checks the course table and the bound only; a "PASS" says nothing about accuracy | Soft |
| L-T3 | SIL results for one seed depend on the host (compiler, libm) | V-2/V-3 (seed 12345 passes for the team, fails here) | Only pass rates over many seeds are comparable | Hard (floating point); handle with rates |
| L-T4 | The SIL keeps the old INIT (3 s, `ekf_bg_conv` 3.5e-4) and `msn_v_degraded` 0.20 | `sim_vehicle.c`, D-98, D-100 | The vehicle defaults are not what the SIL runs | Design choice |
| L-T5 | Wheel backlash and roll not modelled in the SIL | D-86 | – | Soft |
| L-T6 | 101 of 184 requirements not named in a test | V-8 | Traceability gap (most are hardware or timing) | Soft |
| L-T7 | Field evidence: logs in `tools/data/`, offsets taped by hand, many observations "team, qualitative" | `PHASE7_INTEGRATION.md`, `NEXT_TESTS.md` | Several decisions rest on 1–4 runs (RC-1) | Process |

## L-P Process and repository

| # | Limit | Source | Consequence | Kind |
|---|---|---|---|---|
| L-P1 | Host gate red since 2026-12-01 | V-1, V-2 | Regressions cannot be detected by `make -C test` | Soft |
| L-P2 | Vehicle work ahead of the hardware gates (H6, H9, H9b, H10, H11b, H12) | RC-7b | The vehicle-track ordering of `CLAUDE.md` is not followed | Decision needed |
| L-P3 | History rewritten (orphan root `1feef9f`); phase-5/6 commits lost; phase-3/4 commits only on their branches | V-6 | Keep `phase3-sensors` and `phase4-telemetry` (or tag their tips) as the evidence trail | Soft |
| L-P4 | D-IDs were renumbered several times | RC-7d | Old commit messages can point at the wrong decision | Soft (rule: never renumber, as for parameter IDs) |
| L-P5 | Deadlines: H12/H16 week 13, H14 week 15, H15 week 16; the course-week mapping is ambiguous in the spec header | spec §15, X-16 | H16 (Release on the vehicle) not run | Schedule |
| L-P6 | The `/ponytail` skill required by `CLAUDE.md` is not available in cloud sessions | this session | The instruction cannot be followed here | Tooling |
