# Phase 6 — Obstacles and manual

Gate for `FIRMWARE_SPEC.md` §15 phase 6: **H13** (manual and failsafe over the radio: drives on command, radio off → stops within 0.6 s), `t_evd` green. **Week-14 milestone.**

Content (§15): `evd` (1-D evasion, §7.20), `fwd` free-space profile with ROI zones (REQ-FWD-02), `AUTO_EVADE` in `msn` (§7.21), `MANUAL` via the binary `DRIVE` frame with heartbeat (REQ-MSN-03).

## Status (2026-11-29)

Branch `phase6-obstacles` from `phase4-telemetry` (holds phases 2–4, **not** phase 5; phase 5 runs on `phase5-course` in parallel). Packages 1–6 written, host-tested, not flashed. The `app_cmd.c`/`gs_log.py` content of `phase4-telemetry` commit 7f8096d (D-88: `DRIVE` to `msn_manual`, phase-3 telemetry fields) is applied in the working tree because package 5 builds on it; it is the same change, so the merge is clean. `make -C test` green (`t_evd`, `t_fwd_zones`, evasion block in `t_msn`, SIL with the evasion scenario); vehicle sources compile with `arm-none-eabi-gcc` (STM32CubeIDE toolchain) `-Wall -Wextra -Wdouble-promotion`, also with `FEAT_FWD_ZONES 1`. Vehicle track blocked by the open gates of phases 3–5.

On `phase7-integration` `AUTO_EVADE` is switched by parameter 759 `evd_en` (default 0 = wait as phase 3, D-93); `FEAT_FWD_ZONES` stays a build switch.

| Item | Track | State |
|---|---|---|
| `evd` pure module, REQ-EVD-01..04 (`evd.c/h`; parameters 750–757, `veh_w` 660, `veh_rear` 661) | host | done, `t_evd` |
| `fwd` free-space profile REQ-FWD-02: per-zone newest range, `fwd_obstacles`, reflex on the zone minimum; `fwd_x` 630, `fwd_y` 631, `fwd_zone_ang` 638 | host | done, `t_fwd_zones`; `t_fwd` unchanged |
| ROI zone cycling of F1/F2 in `vl.c` behind `FEAT_FWD_ZONES` (0 by default); non-blocking 2-byte ROI write after the interrupt clear; `vl_zone_l/c/r` 604–606 | vehicle | written, ARM compile clean, not flashed. **[VERIFY]**: ROI change between measurements without a restart; which result carries the new zone (`vl.c` tags the zone of the last completed write, lag 0); SPAD centres 167/199/231 from the ULD SPAD map; zone half angle 0.118 rad |
| `AUTO_OBST_WAIT` plans, `AUTO_EVADE` per §7.21 (with the deviations below), `msn_obst_wait_s` 803 | host | done, `t_msn` |
| Telemetry flag "evade" (`evd_active()` in `AUTO`) | vehicle | done in `tlm_fill_fast`; `gs_log.py` names `AUTO_EVADE` |
| Binary `DRIVE` → `msn_manual` (mm/s, mrad/s → m/s, rad/s, `MANUAL` only) | vehicle | done (7f8096d), `t_msn` `drive_frame` |
| `gs_log.py --drive V,W`: DRIVE heartbeat every 0.2 s through the uplink rule | host | done, selftest |
| SIL: box on leg 1 passed by evasion | host | done, with `evd_back_m` 0.8 m set by the scenario (see findings) |
| H13 | vehicle | open |

### Findings of the host work (proposed D entries, not in the spec yet)

1. **EVADE entry vs reflex exit.** OBST_WAIT needs the reflex set, EVADE exits on reflex, and fwd clears the latch only after 0.5 s free: literal table ends every evasion in its first tick. Implemented: EVADE ignores the latched reflex; an obstacle point inside the swept width closer than `d_stop` (+ the corner swing) holds `v` at 0 while nav keeps turning, `OBST_STOP` if that turned the vehicle by more than 60° (`MSN_EVADE_PSI_MAX`, `[DECIDE]`).
2. **Stand-off.** The reflex stops the vehicle about 0.2 m in front of the obstacle; the lateral profile (0.15 m/s sideways at 0.25 m/s ahead) needs about 0.8 m for 0.5 m. Without a back-off the SIL box is touched in 4 of 6 seeds tried. New parameter 758 `evd_back_m` (`[DECIDE]`, default 0 = spec as written): `AUTO_EVADE` backs off with `drv_move` first. Alternatives: plan and start the evasion during the approach in the slow zone, or a turn-drive-turn manoeuvre.
3. **Corridor.** With the spec margins (0.175 + 0.10 + 0.10 = 0.375 m) a corridor of 0.60 m (rect10 leg 1) has no free value for any obstacle; evasion needs `w` > 0.60 m plus the obstacle half width. The SIL widens leg 1 to 1.0 m; the existing box scenario (0.6 m) stays in `OBST_WAIT` by `EVD_BLOCKED`, as before.
4. **Left side (open decision of section 3).** A side that is not `GND_FAR` is not used (`evd_set_ground`): evasion goes right only; a right side that reaches `GND_NOMINAL` freezes `y_off` (REQ-EVD-02).
5. **Interfaces.** `msn_in_t` carries `obst[6]`, `n_obst` (REQ-FWD-02 output); `fwd_on_meas` zone 0 = whole field of view (REQ-FWD-01 path), 1..3 = left, centre, right; `evd_t.wp_before` (set by `msn`: segment starts at a waypoint, turn or pause) and `evd_set_ground`; `evd_plan` also refuses when the evasion cannot end on the segment (`s_clear` > L, minus `evd_wp_guard` before a `STOP_AT_END`); `gnd_ey_max` is checked against `e_y − y_off`; `msn_state_t` gains `MSN_AUTO_EVADE` after `AUTO_FINISHED` (numbers of the others unchanged); `EVD_BLOCKED` after a freeze in `EVADE` goes to `OBST_STOP`.

## 1. Why the host track goes first

- `evd` and the `fwd` zone logic are pure code with numbers in §7.16 and §7.20.
- H13 needs only `MANUAL`; the heartbeat is already in `msn`, only the radio path (`DRIVE`) is missing. H13 can therefore be run before `evd` is on the vehicle.

## 2. Work packages, in order

| # | Package | Track | Depends on | Done when |
|---|---|---|---|---|
| 1 | `evd` (`evd.c`, `evd.h`) per §7.20 | host | — | `t_evd` (REQ-EVD-01..04) green |
| 2 | `fwd` free-space profile (REQ-FWD-02) as pure zone bookkeeping; `fwd_pt_t` output; reflex uses the minimum over the zones of a sensor | host | — | host test: zones, ageing ≤ 70 ms, reflex unchanged with one zone |
| 3 | ROI cycling in `vl.c` behind a switch (`FEAT_FWD_ZONES` or a parameter), off by default | vehicle | 2 | ARM build clean; not flashed |
| 4 | `msn`: `AUTO_EVADE` per the §7.21 table; `evd_plan` in `AUTO_OBST_WAIT`; REQ-EVD-03 guard; evade flag in telemetry | host | 1, 2 | `t_msn` extended; SIL still green |
| 5 | `DRIVE` frame → `msn_manual` (unit conversion as §8.4), `gs_log.py` sender with ≥ 2 Hz heartbeat | vehicle, host | — | `t_link` / `gs_log.py --selftest` cover it |
| 6 | SIL scenario: box on leg 1, evasion passes it, course completed | host | 4 | `make -C test` green |
| 7 | H13 on the vehicle, then evasion on the floor | vehicle | 5; 1–4 for evasion | §14.3 row H13 |

## 3. Open decisions

- **Edge freeze with only one ground sensor (D-70).** REQ-EVD-02 freezes `y_off` when the side moved towards reaches `GND_NOMINAL` or worse. The left side is always `GND_UNKNOWN`. Proposal to decide: evasion to the left is limited by the EKF cross-track bound `gnd_ey_max` (D-84) instead of a measured edge, or evasion goes to the right only. Needs a D entry; the code must not decide silently.
- **ROI zones vs. reflex latency.** Three zones at 20 ms timing budget give each zone a new range every 60 ms, close to the 70 ms limit. `vl_tb_ms` stays `[VERIFY]` (D-73).
- **Merge with phase 5.** Both branches change `msn.c`, `par_table.h` and `test/Makefile`. Merge `phase5-course` first, then this branch.

## 4. Vehicle checklist (after the earlier gates)

1. Flash with package 5. H13: `DRIVE` from the ground station, then the radio off → stop within 0.6 s (`EV_MAN_TIMEOUT`).
2. Flash with packages 1–4, zones on. Static box on a straight segment in `AUTO`: reflex stop, wait 3 s, evasion, return, segment completed.
