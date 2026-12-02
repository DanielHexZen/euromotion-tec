# Phase 5 — Course aiding

Gate for `FIRMWARE_SPEC.md` §15 phase 5: **H8** (pushed part: hand-pushed 10 m straight, estimate within 10 cm) and **H12** (10 × 10 m rectangle closes within 30 cm, waypoint estimates within 10 cm of tape, **week 13 at the latest**), `t_lat`, `t_enc_est` green.

Content (§15): course survey → `course_jardin.yaml`, `lat` (face, post), landmark updates into the EKF, backlash model, optional `EST_MT`, replay tool.

## Status (2026-11-29)

Branch `phase5-course` from `phase4-telemetry` (holds phases 2–4). Host-track packages 1–5 written and green (`make -C test`, incl. the SIL); nothing flashed, `lat` is wired into `app.c` behind `FEAT_LAT` (default 0, D-90; not flashed; vehicle track stays gated behind the phase-3 gates H9, H9b, H10). The backlash call is in `app.c` `ekf_step` (default 0 = unchanged, not compiled on the host).

On `phase7-integration` `FEAT_LAT` is replaced by parameter 675 `lat_en` (default 0, D-93): `lat` is always compiled, the switch is set at standstill.

| Item | Track | State |
|---|---|---|
| `lat` face fit `LM_FACE` (§7.15, REQ-LAT-01) | host | **done** `lat.c`, `t_lat` |
| `lat` post notch `LM_POST` (REQ-LAT-02, REQ-LAT-06) | host | **done** `t_lat`, `t_lat_tilt` |
| `lat` on L1 (D-90): REQ-LAT-04 `r·cos(roll)`, REQ-LAT-05 reach `lat_r_max`, suppression (REQ-LAT-03) | host | **done** `t_lat`, `t_lat_tilt`; `lat_r_max_eff()` and the S2 tilt/`D_far` handling removed; REQ-LAT-07 stays in `gnd` (`lat_ground_class` delegates) |
| Landmark updates `lat` → EKF in `msn` (`msn_aid_landmarks`) | host | **done** `t_lm_aid`; SIL run "with landmarks" (one 2 m bin face per leg, L1 horizontal; waypoint estimate errors 0.3 to 4.7 cm with the SIL world values, not a vehicle result); REQ-MSN-04 counter reset covered in `t_msn` |
| Backlash dead band for odometry (§7.6.3, REQ-ENC-04) | host + vehicle | **done** `ekf_backlash` in `ekf.c`, used in `app.c` `ekf_step`; `odo_backlash_l/r` (204/205) stay 0 `[MEASURE]`; `t_backlash`. Vehicle: not run |
| `EST_MT` speed estimator (§7.6.4, REQ-ENC-05), `t_enc_est` | host | **done** `whl_mt_*` and `whl_speed_diff` in `whl.c` (drv uses the latter); `t_enc_est`. **Not wired**: drv has only the 50 Hz pair, `WHL_SPEED_EST` does not exist yet, default stays `EST_DIFF` |
| Replay tool `test/replay.c` (§14.4, REQ-TST-03) | host | **done**, format in §5 below; `t_replay` on a synthetic log |
| L1 geometry for `lat` | decision | **OQ-12 (3) closed by D-90** (bins only, L1 horizontal, perpendicular right); L1 mode and ROI (4) still open — see §3 |
| S2 masking near bin windows (`lat_gnd_mask` 674, D-90) | host + app | **done** `t_lat_tilt` (interlock not tripped by a bin face), SIL, replay; in `app.c` behind `FEAT_LAT` |
| `lat` wired into S_CTRL (`FEAT_LAT`, L1 → `lat_on_meas`, `msn_aid_landmarks` after `msn_aid_edges`) | app | **written**, ARM syntax check clean with `FEAT_LAT` 0 and 1; not flashed. Needs `lm_x`, `lm_y`, `lm_h` (680–682) measured `[MEASURE]` |
| Course survey, `course_jardin.yaml` (OQ-3) | vehicle | open, needs the team on site |
| H8 pushed | vehicle | open, after H9/H9b/H10 |
| H12 | vehicle | open, after H8 |

## 1. Why the host track goes first

- `lat`, the backlash model, `EST_MT` and the replay tool are pure code with numbers fixed in the spec; they can be built and tested while phase 3 is commissioned.
- H12 is due in week 13. Without landmarks the SIL waypoint errors are 10–17 cm (D-86: unobserved start heading and along-track scale). Landmark updates are the only planned aid for both.

## 2. Work packages, in order

| # | Package | Track | Depends on | Done when |
|---|---|---|---|---|
| 1 | `lat` pure module (`lat.c`, `lat.h`), API of §7.15: `lat_init`, `lat_begin_segment`, `lat_on_meas`, `lat_pop`, `lat_ground_class`. Face fit, post notch, tilt conversion, reach clamp, notch threshold with tilt, suppression. Missing parameters (`lat_r_min/max`, `lat_n_min/max`, `lat_span_min`, `lat_rms_max`, `lat_sig_face_min`, `lat_notch_depth`, `lat_beta`, …) into `par_table.h` with the §10 IDs | host | — | `t_lat` (REQ-LAT-01/02: 0.5° heading within 0.05° from 250 samples, σ_r 2 cm, span 2 m; notch centre within 1 cm) green; the `lat` parts of `t_lat_tilt` (REQ-LAT-04..06) test the module instead of the closed form |
| 2 | Landmark aiding in `msn` (as `msn_aid_edges`, D-85): `lat_pop` → `ekf_back_at` → `ekf_update_heading` / `_face_range` / `_point`; reset of the `msn_noref_dist` counter (REQ-MSN-04) | host | 1 | host test with a synthetic face and post; SIL with landmarks on `course_rect10` |
| 3 | Backlash dead band (REQ-ENC-04) as a pure function on the odometry path to `ekf_odo_t.ds_l/ds_r` (app.c), not in the wheel loops | host, then vehicle | — | host test: reversal swallows exactly N counts per side, 0 = today's behaviour |
| 4 | `EST_MT` (REQ-ENC-05) as a pure estimator over the 1 kHz snapshot history; `WHL_SPEED_EST` selects | host | — | `t_enc_est`: both estimators on the same synthetic edge trains, M/T error at 10 mm/s about ±8 %, zero after `enc_mt_zero_s` |
| 5 | Replay tool `test/replay.c` (REQ-TST-03): reads a recorded log from `tools/data/<date>/` and runs `ekf`, `gnd`, `lat` offline | host | 1 | runs on a synthetic log written by the test itself; real logs follow with the captures |
| 6 | L1 geometry in `lat` | host | D-90 | **done**: horizontal L1, `t_lat_tilt` REQ-LAT-04 with roll −2/0/+2° |
| 7 | Course survey → `course_jardin.yaml`, `course_gen.py`, SIL on the Jardín course | vehicle, host | OQ-3 | `map_validate` ok; SIL passes (D-86 criterion) |
| 8 | H8 pushed, then H12 | vehicle | 1–3, phase-3 gates | gate rows of §14.3 |

## 3. Open decisions before L1 code

- **OQ-12 (3): L1 geometry — closed by D-90.** The only landmarks are the waste bins (faces, side −1); L1 looks horizontally perpendicular to the right (`u_s = (0, −1)` from `lm_x`, `lm_y`), `lm_yaw` is retired. `lat` reads L1 only; S2 is masked from `gnd` within `lat_gnd_mask` of a bin window.
- **OQ-12 (4): L1 distance mode and ROI** (`[DECIDE]`, D-73), still open. The bins must lie within `lat_r_max` and be taller than `lm_h` plus the spot radius (D-90).
- **D-15 / D-85:** path-line offset for S2 (0.367 m with `lat_y` 0.215 m, D-95, and S2 at 30°/88 mm, D-96, vs 0.20 m). This decides where landmarks and the boundary lie relative to the path in `course_jardin.yaml`.
- **Backlash value:** motor-side encoders cannot see gear backlash (D-47). `odo_backlash_l/r` come from H12/UMBmark residuals, if at all.

## 4. Vehicle checklist (after the phase-3 gates)

1. Flash with the `lat` and backlash code, `FEAT_*` as in phase 3. Console `SEG` lists landmarks out of reach (REQ-LAT-05).
2. H8 pushed: 10 m straight by hand along a face landmark, estimate within 10 cm.
3. H12 on the 10 × 10 m rectangle, captures on (`EST`, `NAV`), logs to `tools/data/<date>/` with a README (firmware hash, `L` dump, conditions).
4. Replay the logs through `test/replay.c` and tune the `lat` thresholds offline.

## 5. Replay log format (`test/replay.c`, REQ-TST-03)

Plain text, one record per line, blank-separated fields, `#` starts a comment line, blank lines ignored. Times are TIM2 microseconds, counts the accumulated wheel-forward counts of `enc_read()`, angles rad, lengths m.

```
POSE0 x y theta                     initial pose before the first ODO (default: course start pose)
SEG   idx                           current course segment; lat_begin_segment follows
ODO   t_us cntL cntR dpsi           one S_CTRL tick; dpsi = gyro yaw integral since the previous ODO, "nan" = encoder mode;
                                    the first ODO only primes counts and time
VL    t_us id range_m status roll   one VL53L1X result (id = VL_* of vl.h, status 0 valid, roll of att)
```

Per ODO the §5.3 order runs: `ekf_predict` (with `ekf_backlash`), `msn_aid_edges`, `msn_aid_landmarks`, `gnd_step`. A VL record goes to `gnd_on_meas` and `lat_on_meas` at once (S2 only); as in the SIL, the ground classifier is not fed within 0.5 m of a landmark window. AUTO and DRIVE are assumed, the course is `map_course()` (command line) or the one passed to `replay_run()`.

`make -C test replay` builds the tool, `test/replay LOG` prints record counts, pose and the accepted/rejected EKF updates per type. Logs of the vehicle go to `tools/data/<date>/`; no converter from the capture format (`gs_log.py`) exists yet.
