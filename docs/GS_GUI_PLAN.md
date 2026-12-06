# Ground-station GUI — plan and decisions (2026-12-03)

Live plotter, logger, parameter panel and H11b runner for the MR2006B binary protocol (spec §8), built on
`tools/gs_log.py` (`PHASE4_TELEMETRY.md` package 3). Status 2026-12-03: **built and host-tested** (`tools/gs_gui.py`, `tools/gs_core.py`; usage in `GS_GUI.md`), not yet used on real ports. Deviations from the plan below are listed at the end.

## Findings that shape the design

- **Same wire format in phase 4 and phase 7.** `proto.h`, `proto.c`, `tlm_pure.c`, `tlm.h` are identical on
  `phase4-telemetry` (a32f6c6) and `phase7-integration` (8a5515e). One decoder serves both builds.
- **What differs between the builds:** `par_table.h` (132 vs 172 parameters), `msn.h` (phase 7 appends
  `AUTO_EVADE`), `com1_mode` 901 default (phase 4: 1, radio binary from boot; phase 7: 0, text until H11b, D-93).
- **`HELLO` cannot tell the builds apart by version:** both say `APP_VERSION "0.4-phase4"`, fw 0.4. The flashed
  build of 2026-12-01/02 is `24ce55e-dirty`, a phase-7 commit. Only `git_hash` discriminates.
- **`7019e63` (`fw 0.1-phase0`) has no binary protocol.** Text console only.
- **Parameters live in RAM only** (no flash storage) and `com1_mode` is read once in `tlm_init()` at boot. A
  `P901=1` at run time does not switch the radio and is lost at the next reset.
- **The `a` auto-print (4 Hz, text mode only)** carries more than the telemetry: wheel counts, wheel position
  and speed per side, mode and phase, `POSE t x y th` (EKF, D-92) and `VL <id> <mm>/<status> [class]` for
  F1, F2, L1, S2 (D-99). `TELEM_FAST` (10 Hz, binary) has the EKF pose, `v`, `w`, duties, `e_y`, `gnd`
  (S2 side class) and `fwd` (minimum forward range), but **no range per VL sensor**. Per-sensor ranges at the
  result rate come only from capture set 3 `VL` (`FEAT_CAPTURE`).
- The course table (`tools/course_jardin.yaml`, `course_gen.py`) sets one `bnd_left`/`bnd_right`
  (`none grass edging kerb_drop step_drop wall`) per `line` leg; a change of boundary inside a leg means
  splitting the leg. Bins are landmark faces (`type: face`, `leg`, `from`, `to`), commented out until surveyed.
- `ground_station/` speaks an older, different protocol (HELLO 0x80, other mode enum). Not used.

## Decisions

| # | Decision |
|---|---|
| G-1 | New tool `tools/gs_gui.py`; `ground_station/` stays untouched. `gs_log.py` stays CLI-compatible (the H11b checklist calls it) and its `--selftest` stays green; the GUI imports its codec, uplink rule and name tables. |
| G-2 | Build detection: `git_hash` from `HELLO` (formatted `%07x`, 8 digits tried too; `strtoul` drops a leading zero). The tool reads `par_table.h` and `msn.h` **at that commit** (`git show <hash>:…`), so every build gets its own parameter catalogue and state names. Unknown hash: manual choice phase 4 / phase 7. `dirty` set: warning (the catalogue may not match). No binary `HELLO` after `BIN`: text-only session. |
| G-3 | Phase 7 gets its own version: `APP_VERSION "0.7-phase7"`, `APP_FW_MINOR 7` in `app_priv.h` (effective at the next flash; spec §18.2 entry). Phase 4 stays `0.4-phase4`. |
| G-4 | The tool switches a port to binary itself when the vehicle is not in binary: console line `BIN` on that port (§8.1), for USB and radio. It may set `com1_mode` 901; because parameters are RAM-only and read at boot, `BIN` is what switches now, `P901` only matters for a build that stores parameters. Text consoles come back with `#TEXT` / `MODE_TEXT`. |
| G-5 | Ports: USB (ST-Link VCP, USB VID 0x0483, 115200 Bd) and radio (HC-12 on FTDI, VID 0x0403, 19200 Bd, 9600 fallback D-35), auto-assigned, manual override. **Both at once** possible: one reader thread per port, each logs; radio uplink follows the §8.3 window (`Uplink` of `gs_log.py`), USB sends at once. `CAP_GET` offered on USB only. |
| G-6 | One STOP button, always visible: `STOP` and `STOPALL` (vid 0xFF) on every binary port, `s` on every text port. |
| G-7 | Plots from the binary telemetry, selectable source (one port plotted, both logged, link statistics for both): x/y track (EKF), `v`/`w`, duty L/R, `e_y`, battery, σ x/y/θ, frame loss over time. The `a` line is **not** parsed (decided 2026-12-03); `fwd` and `gnd` stay in the CSV. |
| G-8 | Text console per port in the GUI (H11b mixes USB text and radio binary). |
| G-9 | Parameter panel from the catalogue of G-2: id, name, unit, range, flag L/S, default, current value. GET/SET over binary (`PARAM_GET`/`PARAM_SET`, result shown, value read back) or `P<id>=`/`P<id>?` on a text port. Range checked before sending. Only `com1_mode` (G-4) is ever set without an operator action. |
| G-10 | Logs in `tools/data/<YYYY-MM-DD>/<label>/`, date automatic, **label asked when the session ends** (written to a temporary folder until then). Content: raw `.bin` per port (replayable with `gs_log.py --file`), the `gs_log.py` CSVs per port, console transcript per port, `README.md` with build (hash, dirty, phase), ports, baud and the `L` dump (`PHASE7_INTEGRATION.md` §4.1). |
| G-11 | H11b tab for both builds. Steps 1–10 of `PHASE4_TELEMETRY.md` §4; on a phase-7 build step 1 reads "radio shows text at boot, the tool's `BIN` switches it". Automatic checks from the CSVs: row counts, frame loss, `rx_err` 0, `stack_free` ≥ 2048, ACK results 0/0/5/5 (`MODE`), event 0x101 and `ev_drop` 0, capture index continuity, radio `CAPGET` → 5. Manual steps by operator prompt (pass/fail + note). |
| G-12 | Doc update by the tool: after an H11b run it ticks the passed steps and writes a dated result block (build, steps, numbers, log folder) into `PHASE4_TELEMETRY.md` §4 and the status table; the spec H11b row (§14.3) the same way. The commit stays a human step. |
| G-15 | **Map tagger** (tab of the GUI): during a run the operator presses the side feature next to the vehicle: `Grass`, `Kerb`, `Flat edge` (base layer, a press ends the previous base interval) and `Bins` (overlay, press on/press off; the base class runs on behind the bins). Each press is stamped with the latest pose (`TELEM_FAST` x/y, `seg`) and projected onto the current leg of the selected course YAML to get the distance along the leg (details below). Output in the session folder: `map_marks.csv` (every press) and `map_proposal.yaml` (intervals per leg in the survey-note style, proposed `bnd_right` per sub-leg, bins as `type: face` lines with `from`/`to`). The course YAML itself is not changed by the tool. Details in the open questions below. |
| G-16 | **Parameter log and presets** (2026-12-03). Every Set is logged (old, new, read-back, ok); `tools/gs_presets.json` holds named groups, shipped with the D-93 switches only. |
| G-17 | **Banner and event list**: level and text per port from `TELEM_FAST` flags, `TELEM_SLOW` faults, frame age and loss; alarm beeps once. |
| G-18 | **STOP on Esc and space**; buttons cannot take focus. |
| G-19 | **`--demo`**: the GUI on simulated vehicles, logs, docs and presets in a temp folder. **Course overlay** in the track plot. |
| G-20 | **Physical legs** in the tagger: a run of `line`/`waypoint` legs without a `turn` is one stretch; Corner = next turn; AUTO maps `seg` to (leg, piece offset). Generation always starts from the physical leg (idempotent). |
| G-21 | **Waypoint button** (`w`): id counts up, hold from `msn_wp_hold` (10 .. 30 s), STILL flag and pose stored, snap to leg ends within `nav_final_dist` (706, no invented threshold; `map_validate` has no minimum length). |
| G-22 | **AUTO tracking uses the course of the flashed commit** (`git show <hash>:tools/<course>.yaml`); a difference from the working copy is a warning. |
| G-23 | **Undo last / Delete selected**: the marks are a log, everything derived is replayed. |
| G-24 | **Generate course YAML**: verbatim head, unchanged legs, landmarks (remapped); exact lengths in 0.1 mm; `[VERIFY] tape` provenance; new bins as comments; validated with `course_gen`, diff and confirmation before writing, no C generation, no commit; target path is an attribute (tests never touch the real file). **Live map** in the Map tab. |
| G-25 | **Capture tab** (`gs_cap.py`): start on any port, download on USB only and not in AUTO, store by index, re-fetch of missing ranges (at most 3), `capture_<n>_<set>.csv` deduplicated, plots per set; no `whl_tau_m` fit (offered). |
| G-26 | **Gates tab** (`gs_wp.py`): waypoints of the last AUTO run from `TELEM_FAST` (`AUTO_HOLD` + `wp`) with the event for the time, estimate by the vehicle clock, text line preferred; nominal from the course at the flashed commit; tape offsets along/left of the axle midpoint; H12 10 cm and 30 cm, H14 40 cm, H15 20 cm; verdict on the worst waypoint, OQ-7 open; `waypoints.csv` for `optim.py`. |
| G-27 | **Radio on request** (after the field finding of 2026-12-02: a transmitting HC-12 corrupts the IMU): BIN on USB by default, radio BIN and `com1_mode` opt-in, Gates read USB, permanent warning while the radio is binary, note in the H11b tab, Start AUTO dialog. |
| G-28 | **`bnd_right: none` under bins windows** by default (the plan of D-101 for leg 3), the class resumes behind them; option in the Map tab. |
| G-29 | **Report wording by the target catalogue**: parameter 815 present = D-101 (`edging` is an expected raised edge), else `edging` behaves like `grass`. |
| G-13 | Dropped: joystick and DRIVE from the GUI, H11 link map (later, own package), new dependencies beyond pyserial and matplotlib (Tkinter from the standard library). |
| G-14 | Tests: `gs_gui.py --selftest` without hardware: hash formatting and lookup, `par_table.h` and `msn.h` parsing at a commit, `a`-line parser on the logs of 2026-12-01, H11b evaluators on synthetic CSVs, doc writer on a copy. |

## Map tagger details (agreed 2026-12-03)

- Right side only (S2 side, the course runs clockwise).
- Class → `bnd_right`: Grass → `grass`; Kerb (raised, the S2 `EDGE_UP` stretch, D-84) → `edging`;
  Flat edge → `none`; Bins → overlay, `type: face` landmark line, the base class runs on behind them.
- Distance along the leg: the EKF pose drifts 1–2 m per circuit without aiding, so the distance is measured
  from the start of the current leg. In `AUTO` the leg follows `seg` of `TELEM_FAST` by itself; in a
  `BENCH` drive (`D`/`W`) the operator presses `Corner` at every turn (next leg, distance 0).
- `Pause` / `Continue`: in `AUTO` `Pause` sends `STOP` (→ `AUTO_STOPPED`, wheels stopped, pose and segment
  kept) and `Continue` sends `MODE AUTO` (resumes the interrupted state, §7.21, D-87). In `BENCH` the vehicle
  stops after every `D`/`W` anyway; the buttons then only stop the clock of the marks. Marks are allowed
  while paused (the operator can walk ahead and look).
- Mode choice in the tab: `BENCH` or `AUTO`. In `BENCH` the tab has `D<mm>` / `W<deg>` fields; a click sends
  `#TEXT`, the console command, then `BIN` on the same port, so one port (also the radio alone) drives and
  delivers the pose. The move runs on while the telemetry comes back (gap well under 1 s).

## Branch

`claude/exciting-mccarthy-6pn1f6` is at `phase7-integration` (8a5515e). Work is committed there; once done,
`phase7-integration` is fast-forwarded to it on request. `phase4-telemetry` is not changed (G-2 reads it).

## Work order

1. `app_priv.h` version 0.7 (G-3), spec §18.2 entry.
2. Build lookup and catalogue parser (G-2), selftest.
3. Port layer: two ports, auto-assignment, binary switch, STOP (G-4–G-6, G-8).
4. Logging and end-of-session label (G-10).
5. Plots incl. `a`-line parser (G-7).
6. Parameter panel (G-9).
7. H11b tab and doc writer (G-11, G-12).
8. Map tagger (G-15).
9. Docs: usage in `PHASE4_TELEMETRY.md` (ground-station row and §4), this file to status "built".

## Deviations while building (2026-12-03)

- Code is split in two files: `tools/gs_core.py` (build detection, ports, session, H11b checks, doc writer, map tagger; no Tk, headless tests) and
  `tools/gs_gui.py` (windows). G-1 named one file.
- G-4: the tool reads `com1_mode` first and sets it to 1 only if it reads 0 (once per session, tick box in the top bar).
- G-9: parameters are refused in the GUI when the value is outside the catalogue range or an `S` parameter is written in `MANUAL`/`AUTO`.
- G-10: `README.md` carries the `L` dump only if `L` was run on a text port (button *Dump L*).
- G-12: the doc update is offered when the session ends (the log folder name exists only then); the spec row gets a short result note, not the numbers.
- G-15: in BENCH, Pause/Continue are disabled (the vehicle stops after every `D`/`W` anyway). The base class is carried over a corner, bins are closed there.
  The proposal is a complete `legs:` block with scaled distances (leg closed by Corner = taped length).
- Port mode detection by content needed two rules found in tests: printable bytes right after a non-printable one stay in the decoder for 0.5 s, and in
  binary mode only a printable chunk of >= 4 bytes with CRLF counts as text (a lone 0x0A is data).

## Deviations while building the map extension (2026-12-03)

- The map code moved out of `gs_core.py` into `tools/gs_map.py`.
- Review of the UI (advisor) led to four fixes: the space bar stops everywhere except where text is typed (an editable combobox counts as typing, a read-only one does not); the map hotkeys use the same rule; the 5 s confirmation of a Set starts when the PSET is sent
  (a queue of 170 PGETs after *Get all shown* no longer makes Sets fail); the `com1_mode` auto-set goes through the parameter log.
- Second review (advisor) before the map went in: the demo cannot write the real course (`course_out` is a temp file); the scale comes from Corner only and a deviation above 10 % is an error; a carried class does not rewrite a leg; open intervals are refused; no stacked faces or provenance lines; a waypoint before FINISH is explained.
- The old `map_proposal.yaml` (a bare `legs:` block) is gone; the generator writes the whole course file.

## Not built, offered (2026-12-03)

- Continue from an earlier session's `map_marks.csv` (merge per physical leg, newest marks win): a full circuit may not be mapped in one go. **Recommended.**
- S2 cross-check: log the `gnd` right-side state with each interval and flag where it disagrees with the operator's class.
- Bin face `p` and `dir_deg` from a taped lateral distance (needs the landmark definition of §7.18 first).

## Capture and gates (2026-12-03)

- Facts checked in the source first: text sent to a port in `COM_BINARY` is dropped (`con_printf`), so the `WP` line only reaches a text port and an AUTO run on the radio needs the telemetry; `TELEM_FAST.wp` is the waypoint itself during `AUTO_HOLD`; `HELLO.course` is empty.
- Not built, offered: a loaded `whl_tau_m` fit from capture set 0; writing the H12/H14/H15 result into `PHASE3`/`PHASE7` docs (a paste block is given instead).

## After `phase7-integration` moved (2026-12-03)

- The team's branch got 5 commits (field tests 2026-12-01/02, D-100 INIT 20 s, D-101 expected raised edge, spec 1.44). `origin/phase7-integration` is merged into this branch (`8aa90ab`, again 2026-12-03 with D-102/D-103); the decision of this tool is **D-107** (spec 1.50), the team's D-100 stays. Commit messages of this branch that say D-100 mean the ground-station decision.
- `msn.c:110` (`m->seg - k < 3U`) does not compile with GCC 13 under `-Werror=sign-compare`; one cast in its own commit (`bbc16ad`), no change at run time. Watch for the same warning in the ARM build.
- Corrected claims: the class of a boundary does matter since D-101 (`edging` etc. are an expected raised edge); the earlier text "the class name makes no difference" held only up to `8a5515e`.
- Open, for the team: the jardin SIL (D-98), `w_right` and the lateral offsets for leg 3, the HC-12 interference.
