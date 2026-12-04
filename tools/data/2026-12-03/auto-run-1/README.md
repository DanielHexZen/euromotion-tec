# auto-run-1 (2026-12-03)

AUTO run on `course_jardin`, logged over USB with `tools/gs_gui.py` (first use on the vehicle).

- build: `857f80d`, not dirty, fw 0.7, reset cause 0x02 (USB plugged in)
- GUI session `.tmp_191200` (19:12): *End session* showed no label dialog (macOS), the window was closed, the folder was not
  renamed and `event.csv`/`hello.csv` were empty (still buffered). All CSVs here are rebuilt from `raw.bin`:
  `python3 tools/gs_log.py --file raw.bin --out .` → 9088 frames, frame loss 0.00 %, 46 events.
- no `L` dump in this log (console only, not in `raw.bin`)

## Run (from `telem_fast.csv`, t = vehicle ms)

| t | state | where (EKF) |
|---|---|---|
| 89649 | AUTO, DRIVE seg 0 | start |
| 102949–111149 | 2× RECOVER, `gnd` 24 | leg 1 at x ≈ 3.6–3.8 m, resumed |
| 154049–159349 | FINAL, PRETURN, TURN | end of leg 1, 16.44 m, EKF y −2 mm |
| 203949–211649 | FINAL, PRETURN, TURN | end of leg 2 |
| 263449–274049 | 4× RECOVER, `gnd` 24 | leg 3 ≈ 15.4 m along (raised rubber joint from 10.41 m) |
| 274849 | **FAULT 0x11** `F_GND_INTERLOCK` | leg 3, ≈ 15.9 m along |

## Tape

- end of leg 1 (16 m cross): **30 mm right** of the cross. EKF said y ≈ −2 mm, so the offset was not observed (no edge aiding on leg 1).

Findings go into `docs/PHASE7_INTEGRATION.md`.
