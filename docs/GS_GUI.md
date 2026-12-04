# Ground-station GUI (`tools/gs_gui.py`)

Live plots, logger, parameter panel, H11b runner and map tagger for the binary protocol of spec §8.
Decisions: `GS_GUI_PLAN.md` (G-1 … G-26), spec D-107. Built on `tools/gs_log.py` (codec, uplink rule of §8.3, CSV
writer); `gs_log.py` itself is unchanged and stays the command-line tool of the H11b checklist.

Status 2026-12-03: host-tested (`gs_core.py --selftest`, `gs_gui.py --selftest` with a simulated vehicle); **first use on the
vehicle 2026-12-03 over USB** (AUTO run on `course_jardin`, build `857f80d`): logging worked, 0 % frame loss. The label dialog of
*End session* did not appear on macOS and the window was closed, so the log stayed in `.tmp_191200` with empty `event.csv`/`hello.csv`
(still buffered); the CSVs were rebuilt from `raw.bin` with `gs_log.py --file` (`tools/data/2026-12-03/auto-run-1/`). Fixed: label field, close saves, 2 s flush.

## Install and start

```bash
python3 tools/gs_gui.py --demo                 # try the GUI on two simulated vehicles, no hardware; logs go to a temp folder
python3 -m pip install pyserial matplotlib     # tkinter comes with python.org / Homebrew python-tk / apt python3-tk
python3 tools/gs_gui.py
python3 tools/gs_core.py --selftest            # logic only, no display needed (includes gs_map.py)
xvfb-run -a python3 tools/gs_gui.py --selftest # logic + GUI smoke test with fake vehicles (Linux)
```

Files: `tools/gs_gui.py` (Tk windows), `tools/gs_core.py` (everything testable without Tk: build detection, ports,
session folder, H11b checks, doc writer), `tools/gs_map.py` (map tagger and course generator, no Tk).

## Safety and status

- **Mac stays awake:** on macOS the tool runs `caffeinate -dims` while it is open (field test 2026-12-03: the Mac slept 60 s during leg 3 and those frames were lost; the host clock stood still while the vehicle time ran on). **Do not close the lid**: that still sleeps.

- **STOP:** the red button, the **Esc** key anywhere, and the **space bar** when no text field has the focus. No button can take the keyboard
  focus, so the space bar cannot press anything else. The same rule as the button: `s` on text ports, `STOP` + `STOPALL` on binary ports.
- **Banner** under the buttons: green = ok, orange = warning (reflex, interlock, degraded, battery warning, manual timeout), **red = alarm** (and one
  beep): no frame for 2 s, frame loss over 1 % in the last 10 s, the `FAULT` flag or active faults (named from `TELEM_SLOW`, for example
  `FAULT F_BAT_LOW (1)`; `TELEM_SLOW` comes once a second, so the name can follow the red a moment later). One entry per port. Below it the last four events of both
  ports with their names (`EV_PARAM arg=902`, `F_STALL_L`, ...). A text port shows "text" only: the banner needs the binary telemetry.

## Ports and build detection

| | USB | Radio |
|---|---|---|
| Device | ST-Link virtual COM port (USB vendor 0x0483) | FTDI FT232RL with the HC-12 (0x0403) |
| Baud | 115200 | 19200 (9600 fallback, D-35) |

*Rescan* finds the devices and fills the two boxes by vendor ID; type another device or baud rate if needed. Both ports
can be connected at the same time; each has its own reader thread, its own log and its own link statistics.

- **Radio: only on request.** **A transmitting HC-12 corrupts the IMU** (field test 2026-12-02, `PHASE7_INTEGRATION.md`: glitches, `b_g` jumps, roll and pitch run off; plugged in but silent it does not). The team plans to fix the interference before H11b.
  So the tool leaves the radio alone by default: *USB: switch to binary* is on, *radio: switch to binary* and *set com1_mode=1* are **off**, the Gates tab reads USB. While the radio is binary a permanent orange line says so.
  **No BENCH or AUTO run with the radio binary: log over USB.** The radio steps of H11b (4 to 7, 9) are bench tests with the wheels free; tick the radio box for them.
- **Switch to binary.** A port whose box is ticked and that is not binary 1.5 s after opening gets the console line `BIN` (up to three tries, every
  2 s). This happens **only until the first binary frame after connecting**: if you then send `#TEXT` or `MODE_TEXT` the port stays text until you send `BIN` yourself (button or console). `BIN` does not make the firmware send `HELLO` (boot and `PING` only), so the tool sends `PING` (up to three times, 3 s apart) when a port is binary and no `HELLO` was seen. A build without the binary protocol (`fw 0.1-phase0`, `7019e63`) never answers: the port is then marked
  "text console only" and the console tab still works. Untick the box of a port to keep it in text.
- **com1_mode.** When the radio is binary and the catalogue has parameter 901, the tool reads it and, if *set com1_mode=1* is ticked, sets it to 1 if it is 0
  (once per session, logged like every parameter change). Parameters live in RAM and `com1_mode` is read at boot (D-93), so the switch that counts now is `BIN`;
  the parameter only matters for a build that stores parameters. It is off by default (see above); the demo ticks both.
- **STOP.** The red button queues, in front of everything else, `s` on a text port and `STOP` + `STOPALL` (vid 0xFF) on a
  binary port. On the radio it still waits for the vehicle's window (§8.3, at most 100 ms).
- **Build.** From the first `HELLO` the tool takes `git_hash`, finds the commit in this repository (7 and 8 hex digits,
  `strtoul` drops a leading zero) and reads `par_table.h` and `msn.h` **at that commit**. That gives the parameter
  catalogue and the names of modes and states of exactly the flashed build. The phase is taken from the catalogue
  (675 or 759 present: phase 7; 901 only: phase 4), not from branch history, because phase 4 is an ancestor of phase 7.
  `HELLO` fw 0.4 does not tell the builds apart (both said `0.4-phase4`); phase 7 reports **0.7** from the next flash on (D-107).
  The line also shows the **reset cause** of the first `HELLO` (field notes: plugging in USB resets the board, `0x02`); if every port open resets the board, check the DTR/RTS handling before anyone connects during a run. Unknown hash (e.g. flashed on another computer): choose *phase4* or *phase7* by hand. `DIRTY` means the flashed code had
  uncommitted changes, so the catalogue may not match.

## Tabs

- **Dark mode.** Follows the macOS appearance at start (`GS_THEME=dark` or `light` overrides): plots on the window background, readable warning colours; STOP is a red label (Aqua ignores button colours).
- **Vehicle reset.** A boot banner on a text port or the telemetry clock going back counts as a reset (classroom 2026-12-04: three NRST resets, reset cause 0x02, from the USB cable or the reset button): the status, parameter and map lines say so, the cached parameter values are dropped and the plots start again. Parameters are RAM only: apply the preset again. A stationary-only parameter is refused by the GUI only when the last frame is younger than 2 s; an old frame (text port, last run) used to block `evd_en` silently.
- **Plots.** Source port and time window selectable; *Clear plots* starts them again from now (logs and the other tabs keep everything); **course overlay**: the corner points of a course YAML (dashed, in the course frame of the EKF pose), its landmarks and, while mapping, the map marks as coloured dots (grass, kerb, flat edge, bins); the other port is logged in the background. Panels: track x/y (EKF),
  v and w, duty L/R, e_y, th, battery, σ x/y/θ, frame loss (10 s window). Binary telemetry only. `fwd` and `gnd` are in
  `telem_fast.csv`, not plotted. The text auto-print (`a`) is not parsed (decision 2026-12-03).
- **Console.** One text console per port (`BIN`, `#TEXT`, `MODE_TEXT`, `PING`, `a`). Text sent to a binary port is dropped by
  the vehicle (D-80), so use *#TEXT* or *MODE_TEXT* first. The transcript is saved.
- **Parameters.** (see also *Parameter log and presets* below) Catalogue of the detected build: id, name, current value, default, unit, range, flag. *Get* reads one,
  *Get all shown* the filtered list (one per radio period), *Set* writes one and reads it back. Nothing is written without
  *Set*, a value outside the catalogue range is not sent, and a stationary-only (`S`) parameter is refused while the vehicle is
  in `MANUAL` or `AUTO`. Over a binary port it uses `PARAM_GET`/`PARAM_SET`, over a text port `P<id>?`/`P<id>=`.
- **Parameter log and presets.** Every *Set* is logged in the session: the old value (read first if unknown, which takes about a second), the new
  value and what the vehicle reports back (`params_changed.csv` and a table in `README.md`). A Set the vehicle does not confirm within 5 s, or with another
  value, is logged as `ok = False` and shown in the status bar (**PARAMETER NOT CONFIRMED**). PHASE7 §4.5: a parameter changes only with a log behind it. *Apply preset* sets a
  group of parameters through the same checks (range, stationary-only) and log. *Save session changes as preset* stores the confirmed values of this session
  under a name in `tools/gs_presets.json`, which is part of the repository. The file ships with the D-93 switches only: `phase3 baseline (all switches off)`
  (`lat_en` 675 = 0, `evd_en` 759 = 0), `phase5 landmarks on`, `phase6 evasion on`; apply a phase only after its hardware gate. For the classroom obstacle tests: `classroom: wait (evd off, spec defaults)` (759 0, evasion parameters back to the spec; also the way back before the course) and `classroom: evade (D-106)` (759 1, 751 0.05, 753 0.2, 754 0.2, 755 0.2, 756 0.5, 760 0.8). `classroom: evade two backpacks` (751 0.42, 753 0.3, 760 1.2, rest as D-106): a fixed 0.77 m arc to the right for two backpacks side by side, whichever side the second one stands on (SIL 2026-12-04: ≥ 11 cm clear in all three layouts; needs about 1.2 m free floor right of the line and F1/F2 seeing the backpack at 1.2 m, check with `VL`). The alias filter 639/640 is measured per room (D-105) and is in none of them; leave 639 at 0 with dark, soft obstacles.
- **H11b.** See below.
- **Map.** See below.

## Logs

A session starts at the first *Connect* and writes to `tools/data/<date>/.tmp_<time>/` (hidden folder: after a crash the log is still there; the CSVs are flushed every 2 s, and `raw.bin` rebuilds all of them: `python3 tools/gs_log.py --file <dir>/usb/raw.bin --out <new dir>`). *End session* takes the label from the **label** field next to it (empty: `session_<time>`, no dialog), closing the window does the same, and
renames the folder to `tools/data/<date>/<label>/` (an existing label gets `_2`):

```
<label>/README.md          build (hash, dirty, phase), ports, link statistics, the L dump, H11b verdicts
<label>/usb/ radio/        raw.bin (everything received, replay with gs_log.py --file), console.txt (transcript),
                           hello.csv telem_fast.csv telem_slow.csv event.csv ack.csv param_val.csv cap_data.csv ...
<label>/map_marks.csv map_proposal.yaml     only if the map tagger was used
```

*Dump L to the log* sends `L` on a text port; the `#define PAR_...` lines of the transcript go into the README (the
README of PHASE7_INTEGRATION §4.1). A binary port has no `L`; switch one port to text for that.

## H11b

Steps 1–10 of `PHASE4_TELEMETRY.md` §4, for both builds. On a phase-7 build step 1 reads: the radio shows TEXT at boot
(`com1_mode` 0) and the tool's `BIN` switches it. Per step: **1 Start window** (remembers the frame number on every open
port), **2 Send step commands** (for example `MODE=1, 0, 2, 3`), **3 Stop + evaluate**. The evaluation only looks at frames of
that window and prints PASS/FAIL per check:

| Step | Automatic checks |
|---|---|
| 2 | HELLO, duration ≥ 900 s, TELEM_FAST ≈ 10 Hz, TELEM_SLOW ≈ 1 Hz, frame loss 0, `bat_mv` within 50 mV of the value you type from `S` |
| 3 | `MODE_TEXT` acknowledged with result 0, port is text again |
| 4 | duration, ACK + HELLO every 10 s (the tool pings), `PARAM_VAL` of 902 and 161 with result 0, P161 reads back 0.25, loss < 1 %, `rx_err` 0 |
| 5, 6 | `STOP`/`STOPALL` acknowledged; `MODE` 1, 0, 2, 3, 0 give results 0, 0, 0, 5, 0 (since D-87 `MODE 2` from IDLE is valid, the old checklist said 0, 0, 5, 5; `MODE 3` from MANUAL is `ST_STATE`). The step asks for confirmation first because a lost `MODE 2` would let `MODE 3` start AUTO: wheels free |
| 7 | radio only (USB is text in this step): event 0x101 received, `ev_drop` 0 |
| 8 | the helper sends `BIN` on USB first (a binary command to a text port is lost); `CAP_DATA` indices continuous from 0, one end frame; radio `CAP_GET` → result 5 and no data. A build without capture (`HELLO` features bit 3 clear) must answer `ST_NODEV` (7) and send nothing |
| 9 | `stack_free` ≥ 2048 (the `I` overrun check stays manual) |
| 1, 10 | manual |

The evaluation proposes pass or fail, **you** save the verdict (pass/fail/skip + note). When the session ends and verdicts exist,
the tool asks whether to write them into `PHASE4_TELEMETRY.md` (ticks the passed steps in §4, a dated result block with the
failures as findings, the H11b row of the status table) and the H11b row of the spec §14.3. It edits the files only; `git diff docs/`
and the commit are yours. Step 2 needs 15 minutes on USB, step 4 15 minutes on the radio: one window each.

## Map tagger and course generator

Prepares the course table from bench runs (or AUTO runs): the class of the right-hand side along the path, bins and waypoints. Right side only.
Code: `tools/gs_map.py` (no Tk, own selftest). Choose the course YAML (`tools/course_*.yaml`), **BENCH** or **AUTO**, the port that delivers the pose, put the vehicle
at the start of a leg and press **Begin**.

**Physical legs.** A run of `line` and `waypoint` legs with no `turn` between them is one stretch of path ("leg" in this tab, 1..6 for jardin). After a
first generation a stretch is several YAML lines (one per class change, split at waypoints); marking and regenerating always starts from the stretch again,
so a second session on the same course gives the same result and **Corner means the next turn**, never an invisible split point.

| Button (hotkey, while the Map tab is open and you are not typing) | Meaning | In the course table |
|---|---|---|
| Grass `g` | grass beside the path | `bnd_right: grass` |
| Kerb (raised) `k` | raised edge, the S2 `EDGE_UP` stretch (D-84) | `bnd_right: edging` |
| Flat edge `f` | flush edge | `bnd_right: none` |
| Bins `b` | on/off overlay; the base class runs on behind the bins | `type: face` landmark, as a commented line |
| Waypoint `w` | a waypoint here; the id counts up (editable), hold time 10.5 s (`msn_wp_hold`, range 10 to 30 s from the catalogue) | `- waypoint: {id, hold_s}` between two line pieces |
| Corner `c` | next leg (BENCH only; in AUTO the legs follow `seg`) | closes the leg |
| Undo last `u` | takes back the last mark (a Corner is two rows) and the state before it | |
| Delete selected | removes one mark from the middle of the list; the intervals are replayed. Leg changes can only be undone | |

- **Distance** `s` is the offset of the piece plus the straight distance from the pose where the piece began (`TELEM_FAST` x/y, EKF). In **AUTO** the leg follows `seg` by itself and every
  new piece of the same leg re-anchors `s` to its offset, which removes the drift. *Pause* sends `STOP` (`AUTO_STOPPED`, pose and segment kept), *Continue* sends `MODE AUTO` (resumes, D-87).
  *CLEAR faults* (FAULT → IDLE once the cause is gone; in FAULT every MODE request is refused with ACK 5, so *Start AUTO* and *Continue* send nothing and say so), *Mode IDLE* and *Start AUTO* (asks first, sets the pose to the course start, REQ-MSN-02; from a paused or running AUTO it sends MODE IDLE first, because MODE AUTO alone resumes with the old pose: field test 2026-12-03, carried back to the start and resumed at 10 m / −25°, it drove off to the left; the dialog reminds you of the 20 s standstill of `AUTO_INIT` (D-100), the straight bar for the wheels and the radio, which must not be binary). In **BENCH** you drive with the `D`/`W` fields (the tool sends `#TEXT`, the command, `BIN` on the same port).
- **AUTO uses the course the vehicle really drives:** at *Begin* the tool reads `tools/<course>.yaml` **at the HELLO commit** (`git show`) and maps `seg` to legs with it. If it differs from the working
  copy (a regenerated course not flashed yet) you get a red warning and the legs follow the flashed one. Without a detectable build it falls back to the working copy and says so.
- **Waypoints.** The STILL flag of `TELEM_FAST` at the press is stored; if the vehicle is moving the tool warns (the miss is measured at standstill) and the generated comment says so. The position (EKF x/y) is stored for the
  H14 evaluation. A waypoint within `nav_final_dist` (0.30 m, parameter 706 of the flashed build) of the end of its leg snaps to the end, one that close after a corner snaps to the end of the previous leg;
  a waypoint at the very start of the course is refused. `map_validate` has no minimum segment length, so nothing else is cut. A piece shorter than `nav_final_dist` in front of a waypoint gives a warning `[VERIFY]`.
- **Live map** under the buttons: course (dashed), landmarks, course waypoints (diamonds, `WP<id>`), the vehicle, the driven track, the marks as coloured dots and the marked waypoints (squares).

### Generate course YAML

*End mapping* closes the last leg; *Generate course YAML ...* then does this, and writes nothing unless everything passes:

1. Reads the working copy `tools/<course>.yaml` and applies the marks. **Kept verbatim:** header comments, `name`, `start`, `defaults`, the comments and lines of every leg without new marks, existing waypoints and the landmark lines
   (their `leg:` numbers and `from`/`to` are remapped to the new pieces; an active landmark whose window would be cut by a new boundary or waypoint is an error, a commented one gets a note).
2. **Rewrites only legs with new marks.** Lengths are carried in whole 0.1 mm: the last piece is the leg length minus the others, so the sum is exact and the circuit closes as before (tested with nine pieces on the 36.7843 m leg).
   Marked distances are scaled to the taped length when the leg was closed by Corner (a warning above 10 % difference). Unmarked parts keep their old class. `ref_side` and the corridor widths are never set (D-15, D-85 stay open).
3. Every new piece and waypoint carries a comment with the session, the range and `[VERIFY] tape` (bench values are not the tape survey). New bins faces are written as **commented** `# - {type: face, ... p: [TODO, TODO]}` lines (position and direction need the tape).
4. Validates with `course_gen` (the checks of §7.18.4: closure, turn angles, widths, waypoint rules), checks that the corners of every leg did not move and that waypoint ids are unique. On an error it shows the message and writes nothing.
5. Shows the report and the **unified diff**; *Write file* writes `tools/<course>.yaml`, a copy goes to the session folder as `map_course.yaml`. The tool does **not** run the C generator and does **not** commit. It prints the next commands:
   `python3 tools/course_gen.py tools/<course>.yaml`, `make -C test`.

**Rules that protect the course file** (each one has a test in `gs_map.py --selftest`):
- *End mapping* is required before *Generate*: an interval or the bins overlay that is still open is refused (`End mapping first`), because the open class would be dropped silently.
- The measured length of a leg (used to scale the marks to the taped length) comes **only from Corner / a leg change in AUTO**, never from *End mapping*, which can stop anywhere. A Corner more than 10 % away from
  the taped length (sanity limit, `[DECIDE]`) is an error ("Undo and press Corner at the real end"), not a warning.
- A leg that has only the class **carried over** from the previous leg and no press of its own is left unchanged (report line). Corner, a short drive and *End mapping* cannot rewrite the next leg.
- A waypoint at the end of the last leg (right before FINISH) is refused with the reason (spec 7.18.4: the segment before FINISH must end at the start point); mark it earlier or on the previous leg.
- A bins face that is already in the file (also as an old commented line, after the leg numbers were remapped) is not written again; the provenance line in the header is replaced, not stacked.

### What a boundary class does on the vehicle (read in the source of `phase7-integration` at `ae07406`, 2026-12-03; not tried on the vehicle)

**It depends on the flashed build.** The generator reads the parameter catalogue of the build (HELLO hash): parameter **815** (`msn_edge_psi_max`) present means D-101 is in, and the report says which of the two cases applies.

- **All builds:** `map_boundary()` (map.c) tests only `none` against everything else. **Any class except `none` switches on the S2 edge update in AUTO** (`msn_aid_edges`, D-85): an S2 edge event becomes an EKF update against a boundary at `w_right` from the path line.
  In `course_jardin.yaml` `w_right` is still the default 0.60 m, **not measured** ("lateral offsets path line → grass edge, → rubber joint, → bin faces" are the open measurement of D-101). A wrong `w_right` pulls the pose sideways with every edge event.
  The generator never sets `ref_side` or `w_*` and warns in the report whenever the new table has a right boundary. **Measure `w_right` (D-15, D-85) before flashing a course with boundaries.**
- **Without D-101 (builds up to `8a5515e`):** `grass` and `edging` behave the same, and the ground interlock does not read the table: a right `EDGE_UP` or `DROP` seen by S2 is `TOO_CLOSE` and ends in `AUTO_RECOVER`, then `F_GND_INTERLOCK` (D-84).
- **With D-101 (`67ebc15`, `094a35a`):** on a LINE whose right boundary is **`edging`, `kerb_drop`, `step_drop` or `wall`** a raised edge is *expected* (`edge_bnd()` in `msn.c`): in DRIVE/FINAL a right `TOO_CLOSE` does not trip while the EKF heading is within `msn_edge_psi_max` (20°) **towards** the edge
  and the contact is shorter than `msn_edge_t_max` (3 s); the path is shifted `msn_edge_bias_m` (0.20 m) to the left while S2 touches the edge; a TURN on the spot next to such a LINE tolerates the sweep; edge updates use their own gate `ekf_gate_edge` (524, 10σ);
  and **the right EKF cross-track bound sits at `w_right` + `gnd_ey_max`**, so `w_right` also places that bound. A steep approach, a longer contact or any other state trips as before. **`grass` and `none` behave as before**: only the raised-edge classes get the tolerance.
  A spurious `EDGE_UP` (a foot) on such a boundary can pull the estimate by up to its innovation: keep people off the right side.
- **`none` (flat edge):** no boundary, no edge update. **Bins:** the plan of D-101 for leg 3 is "none at the bins 18.8–20.2 m" (a bin face is not a boundary the vehicle should steer on, and S2 reads it as `EDGE_UP`, D-90). The generator therefore writes `bnd_right: none` under every bins window
  by default (tick box *bnd_right none under the bins*); the class resumes behind the bins without a new press. Bins faces as landmarks are only used with `lat_en` 675 = 1 (phase 5; `lat_gnd_mask` masks S2 near a face window).

Not yet gated: the **jardin SIL still fails at the head of `phase7-integration`** (`ae07406`; fault `0x11` at about 517 s): the open D-98 point of the team (the corner re-estimate shifts the pose by about 0.2 m, so the next leg can start above `gnd_ey_max`). It is not caused by this tool. `make -C test` therefore cannot confirm a regenerated course until that is resolved. The segment numbers change with every split; flashing a new course is vehicle track.
Marks of a session are in `map_marks.csv` (one row per mark: time, action, leg, `s`, pose, waypoint id/hold/still).

## Capture tab

Records one of the four capture sets of the vehicle and downloads it (spec 7.25, REQ-TLM-01/02, D-33, D-89). Code: `tools/gs_cap.py` (no Tk).

- **Start capture** sends `CAPTURE set,decim,duration` on the chosen port (any port, any mode; a text port gets `CAP <set> <decim> <s>`). The tab shows the longest recording first:
  2048 records at 50 Hz divided by the decimation (40.96 s at 1; a full jardin circuit at 0.3 m/s needs a decimation of about 11 or more); set 3 `VL` has no fixed rate (one record per new VL result, 3072 records).
  The live state comes from `TELEM_FAST` flag bit 11, the answers of the vehicle are explained: **5** = not allowed now (AUTO or paused AUTO, the radio port, or a capture is busy), **7** = no capture in this build, or set 3 without the VL sensors.
- **Download (USB)** is possible on the **USB port only**, in binary mode, **not in AUTO (`AUTO_STOPPED` is still AUTO: use *Mode IDLE (USB)* first)** and not while a capture is running; otherwise the button is disabled and the reason is written in red.
  It sends `CAP_GET 0,65535`; the end frame gives the buffer size. Lost frames are found by the record index and fetched again with **one** request from the first missing index to the end of the last gap per round (at most three rounds, so several gaps do not use them up).
  **The set comes from the frames, not from the combobox:** the buffer holds the set that was recorded last, also when that was started with the console (`CAP 1 1 30` in H11b step 8); the tab then follows to that set and says so. While a stream runs the tab sends no `CAPTURE` or `CAP_GET`
  on that port: either one would end the stream. The radio answers `CAP_GET` with 5 and no data, as the spec says.
- **Storage.** The records of a set are kept in memory by index (a re-fetch overwrites) and cleared by the next `CAPTURE`. After a download `capture_<n>_<set>.csv` is written next to the port's log: sorted, one row per index, wire units in the column names,
  and a `t_s` column without the 32-bit wrap of `t_us` (71.6 min). The Sink's `cap_*.csv` stays the raw record of every frame, so a re-fetch shows up there twice.
- **Plots** per set: 0 `WHEEL`: `v_ref` and `v` per wheel (H11b step 8), duty, integrator, position error; 1 `EST`: track, heading, gyro bias, wheel steps; 2 `NAV`: `e_y`, heading error, `v_ref`/`w_ref`, the S2 class (nibble 0 of `gnd`);
  3 `VL`: range, status, class, signal per sensor id.
- Not built: a fit of the loaded `whl_tau_m` from set 0 (PHASE4 package 6 names it as optional). It would be one more analysis on `capture_<n>_wheel.csv`.

## Gates tab (H12, H14, H15)

Judges the waypoints of the last AUTO run against the tape (spec 14.3, PHASE7_INTEGRATION.md 4.4). Code: `tools/gs_wp.py` (no Tk). Choose the gate (it selects the course: H12 `course_rect10`, H14/H15 `course_jardin`), the port that logged the run, the run
(a run starts where the mode changes into AUTO, which 10 Hz cannot miss, unlike the short `AUTO_INIT`; a resume from `AUTO_STOPPED` stays in the same run; every change into AUTO counts, also one that did nothing; default the last) and press **Evaluate run**.

- **Nominal positions come from the course the vehicle drove:** `tools/<course>.yaml` at the flashed commit (`git show`), not from the working copy; a difference is a warning. (`HELLO.course` stays empty in the firmware, so the course is chosen here.)
- **How a waypoint is found.** A waypoint is reached when `TELEM_FAST` shows `state` `AUTO_HOLD` with `wp` = its id (`wp` is the id of the next waypoint from the current segment on, so during the hold it is the waypoint itself). The `EV_WP_ARRIVED` event confirms it
  and gives the vehicle time. **The binary event carries only the id, not the pose.** The estimate is the EKF pose in the first telemetry row at or after the event's `t_ms` (the vehicle clock; radio events wait for the window, so the receive time is not used),
  σ from the nearest `TELEM_SLOW`. A text port also prints `WP <id> x= y=`; this exact line is used when present. If the event was lost (`ev_drop`, 9600 Bd) the hold state still finds the waypoint, and the source column says so;
  an event without telemetry gives no pose, and a waypoint that was never reached is listed as such.
- **Tape input.** Per waypoint: the offset of the **axle midpoint** of the vehicle (the middle between the two drive wheels, on the ground; the point the EKF pose describes, spec 7.17) from the chalk mark, **along the direction of travel and to the left, in cm**
  (behind or to the right: negative). The tool rotates it with the heading of the leg the waypoint stands on. This assumes the chalk mark is at the position of the waypoint in the course table. H12 also takes **one end offset from the start cross** (dx, dy in cm) for the closure.
- **Metrics.** H12: the estimate against the tape, at most 10 cm per waypoint, and the closure at most 30 cm. H14: the miss (tape against the nominal position) at most 40 cm, and the run completed: `EV_FINISHED`, or, if that event was lost (`ev_drop`, 9600 Bd), the state `AUTO_FINISHED` in the telemetry; the verdict text names which source it used. H15: the miss at most 20 cm, completed,
  and `AUTO_EVADE` in the log (that the obstacle was passed by rerouting stays for you to confirm). The table shows every waypoint, the worst and the mean. **The verdict is based on the worst waypoint and says so: OQ-7 (worst, mean or per waypoint) is open and is not settled here.**
  Missing tape offsets, an unreached waypoint or a missing end offset make the verdict "incomplete", never a pass. The tool also warns when the run reached a segment number or named a waypoint id that the selected course does not have (`MAP_COURSE` is fixed at build time and `HELLO.course` is empty, so a rect10/jardin mix-up would otherwise be invisible). Also shown from the log: run time, how often `AUTO_RECOVER` was entered, fault flags and codes.
- **Output.** *Save to session* writes `waypoints.csv` (columns: gate, id, t_ms, est_x_m, est_y_m, sigma_m, source, n_arrivals, nominal_x_m, nominal_y_m, tape_along_cm, tape_left_cm, tape_x_m, tape_y_m, est_err_m, miss_m, limit_m, ok) and `gate_result.md` into the session folder, and the table goes
  into the README when the session ends. **`waypoints.csv` is the input the offline optimisation tool of phase 7 (`tools/optim.py`, package 4) is meant to read.** *Show result block to paste* gives the markdown block. The tool does not edit `PHASE7_INTEGRATION.md` or the spec for these gates.

## Known limits

- Not run on real ports yet. The simulated vehicle (`FakeVehicle` in `gs_gui.py`) answers `BIN`, `PING`, `STOP`, `MODE`, `PARAM_*` and sends
  `TELEM_FAST`/`TELEM_SLOW`; it does not model `CAPTURE`, events or the radio window.
- Raw bytes (`#TEXT`, `BIN`) on a binary radio wait for the vehicle's window like a frame, otherwise the half-duplex HC-12 loses them.
- Text/binary detection of a port is by content (CRLF text lines, non-printable bytes, valid frames), so a short burst of printable bytes
  right after `#TEXT` can be misread for a moment; the transcript and `raw.bin` keep everything.
- Capture data from `CAP_GET` is written to `cap_wheel.csv`, `cap_est.csv`, … but not plotted in the GUI (plot them with a script; the `v_ref`/`v` plot of H11b step 8 is still manual).
- No DRIVE/joystick (dropped), no link map by distance (H11), no automatic commit.
