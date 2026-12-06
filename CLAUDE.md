# CLAUDE.md — MR2006B vehicle firmware

STM32F446RE (NUCLEO-F446RE) firmware for an autonomous differential-drive robot. HAL-based C, STM32CubeMX + STM32CubeIDE 2.2 on macOS, Git in the terminal.

**Always use the `/ponytail` skill** for work in this repository.

## Current state
Phase 0 is closed (tag `phase0`; H2 scope check, EN at boot and the runaway EN check done 2026-11-18). Details: `docs/PHASE0_COMMISSIONING.md` Status section.
Phase 1 is closed for now (2026-11-20): feedforward and odometry defaults are compiled; H6 failed on caster slip (spec D-55), UMBmark and H6 are repeated after the caster service (`docs/PHASE1_CALIBRATION.md` Status).
Phase 2 (IMU LSM6DS3 and EKF): **gate passed 2026-11-25** on branch `phase2-imu-ekf` (H7 with D-78, H8 stationary; `imu_gz_scale` 0.9907, glitch filter D-77, `FEAT_IMU` 1). Follow-up: final `ekf_gyro_nd`/`ekf_zupt_floor` from an overnight `IMUS` log (`tools/allan.py`). Set `FEAT_IMU` 0 for the H6 repeat. Details `docs/PHASE2_IMU_EKF.md`.
Phase 3 (ToF sensors, guidance): sensor set reduced, spec D-70 (F1, F2, S2 tilted right, optional L1 on top; no G1–G4, no S1). Host code and SIL done on branch `phase3-finish` (2026-11-28): `gnd`, `fwd`, `map`, `nav`, `msn`, `drv` VEL, S2 edge updates into the EKF (D-85), interlock replacement (D-84), `t_lat_tilt`, `test/sim_vehicle.c` (D-86, run by `make -C test`). `msn` is wired into `app.c` and owns the modes; console `MODE MANUAL|AUTO`, `RUN`, `M` (D-87); BENCH reflex rule (P637) lives in `msn`. `7019e63` flashed 2026-11-29 (bench findings D-91: F2 offset 608, `lat_h` 0.0865, S2/L1 hoods); S2 `PATH` with `st 0`, phase-0 regression runs; `LATCAL` to repeat without a wall. Open: gate H9, H9b, H10, H12 on the vehicle; `F_GND_STALE` for S2; D-15 path offset for S2 (0.436 m, D-85); `lat` (phase 5). Wiring and status in `docs/PHASE3_SENSORS.md`.
Phase 4 (telemetry) on branch `phase4-telemetry` (main and phase 3 merged 2026-11-28): packages 1–6 written, host-tested, not flashed (D-76, D-80); phase-3 telemetry fields and capture sets 2/3 written (D-88, D-89), then gate H11b (bench) and H11. Status and checklists in `docs/PHASE4_TELEMETRY.md`.
Phase 7 (integration) on branch `phase7-integration` (2026-11-30; crab angle `odo_crab` −8.4e-3 rad from leg 1, D-109, not flashed): phases 3 (0837beb), 5 and 6 merged, spec 1.50; vehicle course `course_jardin` from the tape survey (D-94, `tools/course_gen.py`); phases switched by parameters, all off = phase 3 (D-93: `lat_en` 675, `evd_en` 759, `com1_mode` 0 until H11b); host tests and SIL green. Field tests on the Jardín course 2026-12-01/02 (D-95 … D-100, flashed up to `228c37e`): AUTO runs leg 1 to 3–10 cm with a learnt bias and the wheels aligned on a bar; the 45° corner still turns too far (`imu_gz_scale` to set), leg 3 ends at the raised rubber joint. bins on leg 3d as `LM_FACE` landmark since 2026-12-04 (needs `lat_en` 1 and a flash). D-101 (expected raised edge, `094a35a`): leg 3 of `course_jardin.yaml` carries the taped boundaries since 2026-12-03 (grass 2.000 m, rubber joint 2.085 m, none under the bins; leg 3 = seg 4–9), not flashed yet; AUTO run 2026-12-03 ended 1.19 m right after leg 2 (45° corner ≈ 4° too far or carried offset, leg 2 at 0/4/8 m to tape). Radio transmissions disturb the IMU: log over USB. Status `docs/PHASE7_INTEGRATION.md`.
Ground station (D-107, spec 1.50): `tools/gs_gui.py` (live plots, logs per session, parameter panel with log and presets, H11b runner, map tagger and course generator, capture download, gate evaluation H12/H14/H15), usage `docs/GS_GUI.md`, decisions `docs/GS_GUI_PLAN.md`; first used on the vehicle over USB 2026-12-03 (logging ok; End-session dialog fixed to a label field); phase 7 reports fw 0.7 from the next flash on. The radio is only switched to binary on request (a transmitting HC-12 disturbs the IMU).
Two tracks (spec §15, D-29): host track may run ahead of the gates, vehicle track stays gated.

## Sources of truth
- `docs/FIRMWARE_SPEC.md`: normative. Defines what the code does: interfaces, numbers, `REQ-*` IDs. If code disagrees with it, the code is wrong.
- `MR2006B_Vehicle_Technical_Reference_source/MR2006B_Vehicle_Technical_Reference.pdf`: explains why (models, physics, rationale). Read it when a requirement is unclear; do not code from it.
- Never invent a value tagged `[MEASURE]`, `[VERIFY]` or `[DECIDE]`. Make it a parameter in `par_table.h` and flag it.

## Hard rules
- C11 (`gnu11`). No C++, RTOS, `malloc`, recursion or VLAs.
- `float` only: every literal has an `f` suffix, use `sinf`/`fabsf`/…, no `double`. `-Wdouble-promotion` stays clean. Never use `-ffast-math`. No `%f` in printf.
- SI units internally (m, s, rad, V, duty in [−1, 1]). Legacy units (mm, %, ms) exist only in `console.c`.
- Nothing blocks after `app_init()`: no `HAL_Delay`, no HAL call with a timeout, no blocking UART. Use `_IT`/`_DMA` variants. ISRs only snapshot and set flags; no float math in ISRs.
- Pure modules (`prof whl drv att gnd lat fwd ekf map nav evd msn proto par`, `tlm_pure.c`) must not include HAL or `main.h`. They must build on the host.
- `mot_apply()` is the only writer of TIM1 CCR1–4. Write the inactive channel before the active one.
- Fault handlers and `Error_Handler` call `sys_fault_hard_stop()` first.
- Tunables live in `par_table.h` (X-macro). Parameter IDs are never reused.

## CubeMX / Git protocol
- All user code goes in `Core/Src` and `Core/Inc` with module prefixes. `main.c` holds only the 4 USER CODE hooks (spec §16.2). All HAL callbacks go in `app_isr.c`.
- Never add source folders to `.cproject`. Never hand-edit generated code outside USER CODE blocks.
- Commit before every CubeMX regeneration, then run `git diff Core/Src/main.c .cproject Core/Inc/stm32f4xx_hal_conf.h`. Check TIM6 (PSC 89 / ARR 999), TIM2 (PSC 89) and PLLM 4 in the generated code.
- Name the implemented `REQ-*` IDs in commit messages.

## Build & test
- Host unit tests: `make -C test` (`-Werror`, ASan/UBSan). Every pure-module change needs a passing test that names its REQ ID.
- `APP_CALIB=1` builds the calibration firmware (`docs/CALIB_README.md`). Changes to `calib.c` go through review like any other file.
- Debug `-Og`, Release `-O2`. The Release build must run on the vehicle by week 13.

## Working order
- Two tracks (spec §15, D-29). Host track: pure modules, their host tests, the SIL simulation, host tools and the MATLAB design work may be developed ahead, in any phase order; gate is `make -C test` green with tests naming the REQ IDs. Vehicle track: flashing, hardware commissioning and anything that needs the vehicle stay strictly gated, one layer at a time, in phase order. Host-track code is enabled on the vehicle only in its phase, after the previous hardware gate, behind its `FEAT_*` switch where one exists.
- Phase 0 is a pure restructure: `D300`/`D1000`/`D5000` must end within 2 mm, the same as the pre-spec firmware.
- Commission one layer at a time. Any deviation from the spec goes into spec §18.2 with a rationale, not silently into the code.
