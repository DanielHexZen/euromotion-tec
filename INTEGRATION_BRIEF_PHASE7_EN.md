# Brief: Merge Phases 3–6 into `phase7-integration`

Work in the worktree `/Users/danielappel/Developer/euromotion-tec-phase7` (branch `phase7-integration`).
Read `CLAUDE.md` first (rules, hard rules) and use the `/ponytail` skill. Language with me: German.

## Goal

A single state on `phase7-integration` that we flash once and then enable phase by phase **via parameters**.
After boot on the vehicle, it behaves like Phase 3 (everything from Phases 4–6 off).

## Boundaries

- **Only modify `phase7-integration`.** `phase3-sensors`, `phase4-telemetry`, `phase5-course`,
  `phase6-obstacles`, and `main` remain untouched (we test Phase 4 individually there).
- No CubeMX regeneration, no flashing, no push without my explicit approval.
- One commit per step; commit messages include REQ/D IDs (as usual in the log).
- `docs/PHASE7_INTEGRATION.md` is untracked in the worktree: keep it, update its status, and commit it.

## Steps

1. Clean `git status` (except for the file above), `git fetch`.
2. **Merge `phase3-sensors`** (state `0837beb`; `phase7` only has Phase 3 up to `6f69484`).
   New in it: D-91 (offsets 607–609 `vl_off_*`, `lat_h` 0.0865), D-92 (`POSE` in autoprint,
   `tools/track_plot.py`, `docs/COURSE_SURVEY.md`, `tools/course_jardin.yaml`), test adjustments.
3. **Merge `phase5-course`**, then **`phase6-obstacles`**.
4. After **each** merge: `make -C test` green, `python3 tools/track_plot.py --selftest`,
   `python3 tools/vls_eval.py --selftest`, then merge commit.

Conflict rules:
- `par_table.h`: keep all rows, parameter IDs unique, never reuse (REQ-PAR-05).
- `FIRMWARE_SPEC.md`: keep all decisions D-88 … D-92, sorted by number; set version
  to the highest across branches + 1; parameter table §10.4 complete.
- `msn.c`, `app.c`, `test/Makefile`, `tlm*`: merge both sides semantically, do not discard
  either side. If in doubt, stop and ask me.
- `CLAUDE.md`, `docs/PHASE*.md`: keep content from both sides.

## Afterwards: Switches as Parameters (new commits)

Everything **off** by default, switchable only when stationary (`PAR_S`). Before adding them, verify
that the IDs do not appear on any branch or in any spec table (including as "retired").

| Switch | Implementation |
|---|---|
| Obstacle evasion in AUTO (Phase 6) | new parameter `evd_en` (proposed ID 759), 0 = no `AUTO_EVADE`, behaves like Phase 3 (obstacle: wait/stop) |
| L1 landmarks + S2 masking (Phase 5, currently `FEAT_LAT`) | remove `FEAT_LAT`, code always compiled, new parameter `lat_en` (proposed ID 675), 0 = no landmark updates, no S2 masking |
| Radio port (Phase 4) | `com1_mode` (901) default **0 = text**, until H11b passes |

Remain compile-time switches: `FEAT_IMU`, `FEAT_VL`, `FEAT_CAPTURE`, `FEAT_FWD_ZONES` (0).
One host test per switch that names the REQ ID and demonstrates: default off = Phase 3 behavior,
on = new behavior (`t_msn`, `t_lat`/`t_edge_aid`, `t_link`, etc.). SIL `rect10` green with all off.

Spec: new decision **D-93** (switches as parameters instead of `FEAT_*`, deviation from the rule
in `CLAUDE.md`, rationale: one flash image, enable phases via parameters; `com1_mode` 0 until
H11b) in §18.2, update parameter table §10.4. `CLAUDE.md` "Current state": add one line for Phase 7.

## Check Before Reporting Back

- `make -C test` green (all tests + SIL).
- ARM syntax check of all modified vehicle files using the CubeIDE compiler, e.g.:
  `$(ls -d /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*macosaarch64*/tools/bin)/arm-none-eabi-gcc -std=gnu11 -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F446xx -ICore/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -Wall -Wextra -Wdouble-promotion -Og -fsyntax-only <file>`
  (in the `Challenge_TestHC` directory). I will check the actual Debug/Release build and RAM usage
  (`FEAT_CAPTURE` 48 KB + everything) in CubeIDE.

## Report Back to Me

Brief summary: merge conflicts and how they were resolved, new parameter IDs, test results, open items.
Afterwards on the vehicle (I will do this): H11b on the bench, Phase-0 regression, then enable phases one by one.
