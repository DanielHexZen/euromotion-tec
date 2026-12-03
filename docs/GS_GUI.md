# Ground-station GUI (`tools/gs_gui.py`)

Live plots, logger, parameter panel, H11b runner and map tagger for the binary protocol of spec §8.
Decisions: `GS_GUI_PLAN.md` (G-1 … G-15), spec D-100. Built on `tools/gs_log.py` (codec, uplink rule of §8.3, CSV
writer); `gs_log.py` itself is unchanged and stays the command-line tool of the H11b checklist.

Status 2026-12-03: **host-tested only** (`gs_core.py --selftest`, `gs_gui.py --selftest` with a simulated vehicle),
**not yet used on the vehicle or with real serial ports**.

## Install and start

```bash
python3 tools/gs_gui.py --demo                 # try the GUI on two simulated vehicles, no hardware; logs go to a temp folder
python3 -m pip install pyserial matplotlib     # tkinter comes with python.org / Homebrew python-tk / apt python3-tk
python3 tools/gs_gui.py
python3 tools/gs_core.py --selftest            # logic only, no display needed
xvfb-run -a python3 tools/gs_gui.py --selftest # logic + GUI smoke test with fake vehicles (Linux)
```

Files: `tools/gs_gui.py` (Tk windows), `tools/gs_core.py` (everything testable without Tk: build detection, ports,
session folder, H11b checks, doc writer, map tagger).

## Safety and status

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

- **Switch to binary.** A port that is not binary 1.5 s after opening gets the console line `BIN` (up to three tries, every
  2 s). This happens **only until the first binary frame after connecting**: if you then send `#TEXT` or `MODE_TEXT` the port stays text until you send `BIN` yourself (button or console). `BIN` does not make the firmware send `HELLO` (boot and `PING` only), so the tool sends `PING` (up to three times, 3 s apart) when a port is binary and no `HELLO` was seen. A build without the binary protocol (`fw 0.1-phase0`, `7019e63`) never answers: the port is then marked
  "text console only" and the console tab still works. Untick *switch ports to binary* to keep a port in text.
- **com1_mode.** When the radio is binary and the catalogue has parameter 901, the tool reads it and sets it to 1 if it is 0
  (once per session). Parameters live in RAM and `com1_mode` is read at boot (D-93), so the switch that counts now is `BIN`;
  the parameter only matters for a build that stores parameters. Untick *set com1_mode=1* to leave it alone.
- **STOP.** The red button queues, in front of everything else, `s` on a text port and `STOP` + `STOPALL` (vid 0xFF) on a
  binary port. On the radio it still waits for the vehicle's window (§8.3, at most 100 ms).
- **Build.** From the first `HELLO` the tool takes `git_hash`, finds the commit in this repository (7 and 8 hex digits,
  `strtoul` drops a leading zero) and reads `par_table.h` and `msn.h` **at that commit**. That gives the parameter
  catalogue and the names of modes and states of exactly the flashed build. The phase is taken from the catalogue
  (675 or 759 present: phase 7; 901 only: phase 4), not from branch history, because phase 4 is an ancestor of phase 7.
  `HELLO` fw 0.4 does not tell the builds apart (both said `0.4-phase4`); phase 7 reports **0.7** from the next flash on (D-100).
  Unknown hash (e.g. flashed on another computer): choose *phase4* or *phase7* by hand. `DIRTY` means the flashed code had
  uncommitted changes, so the catalogue may not match.

## Tabs

- **Plots.** Source port and time window selectable; **course overlay**: the corner points of a course YAML (dashed, in the course frame of the EKF pose), its landmarks and, while mapping, the map marks as coloured dots (grass, kerb, flat edge, bins); the other port is logged in the background. Panels: track x/y (EKF),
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
  (`lat_en` 675 = 0, `evd_en` 759 = 0), `phase5 landmarks on`, `phase6 evasion on`; apply a phase only after its hardware gate.
- **H11b.** See below.
- **Map.** See below.

## Logs

A session starts at the first *Connect* and writes to `tools/data/<date>/.tmp_<time>/` (hidden folder: after a crash the log is still there, rename it by hand). *End session …* asks for the label and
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

## Map tagger

For the side classes of the course (`bnd_right`) and the bins, along a run. Right side only. Choose the course YAML, **BENCH** or **AUTO**,
the port that delivers the pose, put the vehicle at the start of a line and press **Begin**. Buttons (hotkeys while the Map tab is open):

| Button | Meaning | In the course table |
|---|---|---|
| Grass `g` | grass beside the path | `bnd_right: grass` |
| Kerb (raised) `k` | raised edge, the S2 `EDGE_UP` stretch (D-84) | `bnd_right: edging` |
| Flat edge `f` | flush edge | `bnd_right: none` |
| Bins `b` | on/off overlay; the base class runs on behind the bins | `type: face` landmark with `from`/`to` |
| Corner `c` | next line (BENCH only) | closes the line at its end |

- **Distance** `s` is the straight distance from the pose at the start of the line (`TELEM_FAST` x/y, EKF). In **AUTO** the line
  follows `seg` by itself and **Pause** sends `STOP` (`AUTO_STOPPED`, pose and segment are kept), **Continue** sends `MODE AUTO`, which
  resumes where it stopped (D-87). In **BENCH** you drive with `D`/`W` (fields in the tab: the tool sends `#TEXT`, the command and `BIN` on the
  same port, so one port, also the radio, drives and keeps the pose) and press **Corner** after every turn. Marks are possible while paused.
- **Mode IDLE / Start AUTO (AUTO only).** *Mode IDLE* sends `MODE=0` (any mode to IDLE, wheels off, pose kept). *Start AUTO* asks whether the vehicle stands at the course start, then sends `MODE=3`: from IDLE the firmware sets the EKF pose to the course start (position, heading, their uncertainty; REQ-MSN-02), so no full reset is needed between runs. From `AUTO_STOPPED` the same command only resumes (that is *Continue*). `ZERO` of spec §9 is not implemented in the firmware. A refused start (course, fault, battery, IMU, sensors, moving) shows as `EV_START_REFUSED` in the console tab.
- **Base class over a corner.** At a corner the open base class is carried onto the next line (fewer presses); bins are closed. Press the
  right class again if the feature changes.
- **Proposal.** `map_proposal.yaml` is a complete `legs:` block: lines that were marked are split at the class changes, gaps between
  marks become `none`, distances are scaled so that a line closed by **Corner** ends at its taped length, and the face lines count the split
  legs. Splitting adds segments, so the `seg` numbers of the telemetry change. `p` and `dir_deg` of the faces stay `TODO` (tape). The tool never
  edits `course_jardin.yaml`; review the proposal, then copy it over by hand. *Show proposal* displays it during the run.
- **Accuracy.** The EKF drifts 1–2 m over a circuit (`COURSE_SURVEY.md` §3); the per-line reset at **Corner** and the scaling keep the error
  per line small, not zero. The marks are a first draft of the map, the tape survey stays authoritative.

## Known limits

- Not run on real ports yet. The simulated vehicle (`FakeVehicle` in `gs_gui.py`) answers `BIN`, `PING`, `STOP`, `MODE`, `PARAM_*` and sends
  `TELEM_FAST`/`TELEM_SLOW`; it does not model `CAPTURE`, events or the radio window.
- Raw bytes (`#TEXT`, `BIN`) on a binary radio wait for the vehicle's window like a frame, otherwise the half-duplex HC-12 loses them.
- Text/binary detection of a port is by content (CRLF text lines, non-printable bytes, valid frames), so a short burst of printable bytes
  right after `#TEXT` can be misread for a moment; the transcript and `raw.bin` keep everything.
- Capture data from `CAP_GET` is written to `cap_wheel.csv`, `cap_est.csv`, … but not plotted in the GUI (plot them with a script; the `v_ref`/`v` plot of H11b step 8 is still manual).
- No DRIVE/joystick (dropped), no link map by distance (H11), no automatic commit.
