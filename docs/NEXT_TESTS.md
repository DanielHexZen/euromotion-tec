# Next vehicle tests before and during the AUTO runs

For the team. Written 2026-12-03 from `docs/PHASE7_INTEGRATION.md` (field tests 2026-12-01/02), the open gates in `FIRMWARE_SPEC.md` §14.3 and the ground-station GUI (`GS_GUI.md`). Not normative: the spec and the gate rows win. Every number below is from those documents; where one is missing it says so.

**Rule for this list:** a test is here only if an AUTO run depends on its result or it protects the vehicle or the people around it. Everything else is under "Skipped on purpose" with the reason.

## 0. Before anything (10 min, every session)

1. Flash the current `phase7-integration` head. Check that the hash in the GUI build line is the hash you flashed. It is the only way to know which build runs (`HELLO` fw is 0.7 from this flash on; older flashes say 0.4).
2. USB cable direct to the Mac (no hub), GUI on USB only. The radio stays in text mode: a transmitting HC-12 corrupts the IMU (field test 2026-12-02).
3. Look at **reset cause** in the build line. Plugging in USB resets the board and shows 0x02 (field tests, PHASE7 table). Any other cause after a run is a finding: save the log before touching anything.
4. The GUI writes the session folder with README, hash and the `L` dump. Check that `com1_mode` 0, `lat_en` 0, `evd_en` 0 (phase-3 behaviour) unless the test says otherwise.
5. IMU board level (roll up to 5–8° was seen: it enters the S2 height). Fix it before the runs, not after.

## 1. Tests, in this order

| # | Test | Why it is needed | Time | Pass |
|---|---|---|---|---|
| T1 | **GUI on real ports, USB part of H11b** (checklist steps 1, 2, 3, 5, 6, 8 of `PHASE4_TELEMETRY.md` §4; use the H11b tab) | The GUI was never used on real ports. Every AUTO run is logged and started through it, so it has to be proven on the bench first. Use 5 min instead of 15 min in step 2 for this first look; the formal gate still needs 15 min | 30–40 min | Frame loss 0.00 %, `MODE` results 0, 0, 0, 5, 0, `STOP` and `STOPALL` stop a running `D1000`, `CAP` download works on USB |
| T2 | **Reflex H10, short form** (box, `BENCH` move `D` with `fwd_reflex_bench` 637 = 1, D-83, speeds 0.1 and 0.3 m/s; 0.45 m/s only if the bench allows it) | The reflex is the safety net of every AUTO run and of D-103. It is the only safety gate still open for the vehicle | 20 min | Stops before contact; stopping distance (`REFLEX STOP r0= r=`) logged. Record where F1/F2 read the ground (about 0.7 m outdoors, D-100) so false stops are known |
| T3 | **Tilt F1/F2 up 5–6°**, then repeat T2 once at 0.3 m/s | Horizontal at 91 mm, the lower ROI edge sees the ground at about 0.7 m and slows the governor to 0.25 m/s; F2 dropped out once (check the connector). Needed before outdoor AUTO with evasion | 20 min | F1/F2 both give results on `S`; no governor slow-down on free paving |
| T4 | **Corner calibration**: drive leg 1 and the 45° turn in AUTO or `W`, measure the heading of leg 2 with tape at **4 m and 8 m** after the corner | In AUTO the 45° corner still turns too far (team, qualitative). One measurement gives the scale correction | 30 min | Set `imu_gz_scale` 402 = 0.9907·(1 + δ/45°) with the measured excess δ in degrees; repeat once; the limit for the residual heading error is `[DECIDE]` (none in the spec) |
| T5 | **AUTO leg 1 only, three runs** | Establishes the baseline before the course: start alignment (wheels against a straight bar), 20 s standstill (D-100), learnt bias | 3 × 10 min | End lateral offset from tape ≤ 10 cm in all three; if not, stop and look at the log, do not tune |
| T6 | **Waypoints into the course** (Map tab, BENCH runs, *Generate course YAML*) | `course_jardin.yaml` has no waypoints yet (header of the file). H14 and H15 are judged on them. Waypoint positions and hold times are `[DECIDE]`: the team must agree them first | 1 h | `course_gen.check` passes, the diff shown by the tool is reviewed and committed before flashing |
| T7 | **Leg-3 offsets by tape** (path line → grass edge from 4.775 m, → raised rubber joint from 10.410 m, → bin faces 18.80–20.20 m) | Leg 3 ended at the raised rubber joint in every run. D-101 acts only once leg 3 carries its boundaries, and `w_right` is still the unmeasured default 0.60 m | 30 min | Offsets in the YAML, SIL on the new course (`make -C test`) green before flashing. Ask first: D-15 semantics of `w_right` |
| T8 | **AUTO legs 1–2, then the full course without obstacle = H14** (Gates tab, tape per waypoint) | The gate itself. Run it only after T4–T7 | 1 h per run | Completed, every waypoint within 40 cm of the nominal position (verdict is on the worst waypoint, OQ-7 open) |
| T9 | **H15: static obstacle, `evd_en` 1** (D-103: `evd_fly_range` 760 = 1.0 m for a lane change at speed; 0 keeps the stop-and-wait) | The gate itself | 1 h per run | Completed, waypoints within 20 cm, `AUTO_EVADE` in the log, obstacle passed without contact |

T1–T3 are bench work and can be done today. T4–T5 need the course, T6–T7 need the tape and a decision from the team. T8 and T9 are the AUTO runs.

## 2. Rules for every AUTO run

- **Start:** *Mode IDLE* first (this resets the EKF), place the vehicle on the start cross with the wheels against the bar, *Start AUTO* in the GUI, and wait: `AUTO_INIT` needs 20 s of standstill. Nobody touches the vehicle.
- **Stop:** one person has the hands on the keyboard and does nothing else. **Esc** or the space bar stops the vehicle. People stay at least 0.5 m off the right side (S2 and L1 see them).
- **Logging:** USB only, captures on (sets `EST`, `NAV`, `VL`). Download the capture after the run, in IDLE, not in AUTO.
- **Between runs:** change a parameter only with a log behind it, and name the log in the commit message. One change per run.
- **If a run ends with fault 0x11 at the start of a leg after a corner:** this is the open D-98 point (the corner re-estimate shifts the pose by about 0.2 m and the next leg starts above `gnd_ey_max`). Save the log and report it. Do not raise `gnd_ey_max` on the spot.
- **Tape:** the offset of the **axle midpoint** from the chalk mark, along the direction of travel and to the left, in cm (behind or right is negative). H12 also needs one end offset from the start cross.
- Record the result of every run in the session README (the GUI writes it) with the verdict. A failed run is a finding, not a retry.

## 3. Skipped on purpose

| Test | Why not now |
|---|---|
| Radio part of H11b (steps 4, 7, 9) and H11 (15 min, link map) | AUTO runs log over USB. The radio is also the open IMU-interference problem (supply spikes, 220–470 µF, `AT+P4`, or DMA for USART1/SPI1). H11b stays **partly open** until then; do not report it as passed |
| H9b lateral tilt matrix | Sensor set is fixed (D-70) and S2 reads `PATH` at 155–168 mm. T7 covers the one thing that is missing, the edge offsets |
| H6 and UMBmark | Wait for the caster service (D-55), `FEAT_IMU` 0 for that repeat |
| Overnight `IMUS` log, `tools/allan.py` | Fine-tuning of `ekf_gyro_nd` and `ekf_zupt_floor`; the current values passed H7 and H8 |
| H13 manual and failsafe | `DRIVE` and joystick were dropped for the GUI; not needed for H14/H15 |
| H16 Release build | Required in week 13, but it needs H3 and H12 in Release, not the Jardín course. Do it as its own session; every later gate then runs on Release |
| Landmarks `lat_en` 1 | Switch on after H14 passes without it, so errors have one cause at a time |

## 4. What can go wrong and what to look at

| Symptom | First thing to check |
|---|---|
| Vehicle drifts right on leg 1 | Alignment on the bar, standstill time, `bg` in `TELEM_SLOW` after INIT |
| Corner turns too far | T4, not the wheels (encoders are useless for heading, gyro only) |
| Stops at the raised rubber joint (0x11) | T7 not done, or people/objects within 0.5 m on the right |
| F1/F2 slows the run on free paving | T3 not done (ground at about 0.7 m) |
| IMU glitches, `b_g` jumps | Radio transmitting? It must be silent |
| GUI shows another build than expected | The hash of the flashed commit, not the version number |

Open for the team, no test can settle it: waypoint positions and hold times, `w_right`, the corner bound (D-98), the jardin SIL at 0.30 m/s.
