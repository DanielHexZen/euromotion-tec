# MR2006B Vehicle Firmware — Implementation Specification

> **Status:** Draft for review
> **Version:** 1.52 (phases 3–6 merged on `phase7-integration`, phase switches as parameters, Jardín course, ground-station GUI (D-107), latest D-109; 2026-12-04)
> **Last Updated:** 2026-11-30 (course week 11 of 16; version 1.0 of 2026-10-14 was written in week 6)
> **Authors:** Dani (system design, goals), Claude (specification)
> **Scope:** all code that runs on the NUCLEO-F446RE of the MR2006B vehicle, and the host-side tools the firmware depends on (course generator, unit tests)
> **Companion documents:** `MR2006B_Vehicle_Technical_Reference.tex/.pdf` (physics, models, rationale — *why*), `PHASE0_COMMISSIONING.md` (phase-0 gate and status), `PHASE1_CALIBRATION.md` (phase-1 procedure, D-31), `PHASE2_IMU_EKF.md` (IMU wiring, phase-2 status and bench checklist), `Matlab/ekf_design/` (EKF reference model, D-30), `BENCH_README.md` (bench firmware), `MR2006B_CubeMX_Konfiguration.xlsx` (current `.ioc` state, in `Challenge_TestHC/`), `CALIB_README.md` (calibration firmware, optional route, D-47), `CONCEPT_REV_F_CHANGES.md`. Not in the repository (checked with `git ls-files`, 2026-11-10): `CONCEPT.md` Rev. E, `TOOLCHAIN.md`, `MR2006B_Pinout.xlsx`

---

## 0. How to read this document

This document is **normative**. It says *what* the firmware must do, with which interfaces, numbers and tolerances. The technical reference says *why*. Where the two disagree, this document wins for code and the technical reference must be corrected.

**Keywords.** MUST / MUST NOT = requirement, a deviation is a defect. SHOULD = recommended, a deviation needs a one-line reason in the code. MAY = optional.

**Requirement IDs.** Every testable requirement has an ID of the form `REQ-<MODULE>-<nn>` (e.g. `REQ-WHL-04`). Tests in §14 reference these IDs. Commit messages that implement a requirement SHOULD name it.

**Value tags** (same convention as `CONCEPT.md`):

| Tag | Meaning for the implementer |
|---|---|
| `[MEASURE]` | The default is a placeholder. Implement it as a parameter (§10) so the measured value can be entered without a code change. |
| `[VERIFY]` | The value comes from a datasheet or memory and has not been checked. Check it against the cited document before relying on it. |
| `[DECIDE]` | A team decision is pending. Implement the default; the alternative must remain possible without restructuring. |
| `[PHASE n]` | Not needed before implementation phase *n* (§15). |

**Units.** Internally all quantities are SI with `float` (32 bit): metre, second, radian, volt, duty as a fraction in [−1, 1]. Console commands keep the legacy units of the teammate's code (mm, mm/s, %) and convert at the boundary (§6.4, §9).

---

## 1. Overview

### 1.1 Problem statement

The vehicle must drive a closed circuit of roughly 150 m on the paved paths of the Jardín de las Carreras autonomously. It must stop for 10 s at each of three waypoints, avoid obstacles, never touch grass and return to the start. The STM32F446RE is the only computer allowed, and the run must finish within 15 min. Speed is not graded. Completion, waypoint accuracy, obstacle handling and STM32-only operation are.

Today the firmware consists of the teammate's single-file `main.c`: two BTS7960 drivers, two encoders, a trapezoid-profile → P-position → feedforward + PI speed cascade at 50 Hz, L/R synchronisation, a `D<mm>` command, and a text console on USART2 and the HC-12 (USART1). There is no IMU, no ground or obstacle sensing, no state estimation, no path following and no mission logic. The code is one file with module-level globals, which will not scale to the remaining eleven modules.

This specification defines the complete target firmware. It also defines a migration path from the existing code that keeps the working drivetrain behaviour intact at every step (§15, §16).

### 1.2 Goals

| ID | Goal | Measurable target |
|---|---|---|
| G1 | Complete the circuit autonomously | ≥ 4 of 5 practice runs complete, no grass contact, ≤ 15 min |
| G2 | Waypoint accuracy | every waypoint within 20 cm (grade ≥ 1.5 of 2); stretch: 10 cm |
| G3 | Obstacle handling | a static obstacle on the path is passed by lateral rerouting (2 points); a temporary obstacle is waited out |
| G4 | STM32 only | no co-processor executes navigation, estimation or control code |
| G5 | Graded milestones | week 8 sensors logged with timestamps; week 10 telemetry for 15 min at 10 Hz; week 14 manual remote control with failsafe; week 15 autonomous circuit; week 16 complete system |
| G6 | Maintainability | each module is unit-testable on the host without hardware; CubeMX regeneration never deletes or silently changes user code |

### 1.3 Non-goals (out of scope)

- Ground-station GUI and analysis tools. Only the wire protocol (§8) is specified here, as the contract between both sides. The ground station has its own spec.
- SLAM, absolute positioning (GNSS/RTK), magnetometer heading, optical flow, camera processing. All were rejected, see technical reference §2.4.
- An RTOS, C++, dynamic memory allocation.
- Persisting parameters to flash (v1). Parameters live in RAM and are dumped as `#define` blocks (D-7 in §18.2).
- The calibration firmware itself (`calib.c`/`calib.h`, in the repository since D-47). Phase 1 does not need it (D-31, `PHASE1_CALIBRATION.md`); this spec only defines how it coexists with the vehicle firmware (§7.27).
- Optimising for speed. Every trade-off between time and accuracy goes to accuracy.

### 1.4 Success criteria

| Criterion | Measurement | Target |
|---|---|---|
| Control-loop timing | start-to-start period of the 50 Hz control slot, measured by the firmware itself with the 1 µs TIM2 time base over 15 min (min, max, mean; reported by `I`, §5.6) | mean 20.000 ms ± 0.01 %, jitter (max − min) < 100 µs |
| CPU load | sum of slot execution times / wall time (§5.6) | < 50 % worst case |
| Stop accuracy, encoder frame | `D300`, `D1000`, `D5000`, 10 runs each | end within 2 mm of target, never reversing |
| Straight-line odometry after UMBmark | return error on a 2 m square, both directions | < 10 mm |
| EKF consistency | normalised estimation error squared over the logged runs of the rectangle test | within the 95 % χ² band ≥ 90 % of the time |
| Path following | 10 × 10 m rectangle | closes within 30 cm (week 13) |
| Waypoint accuracy | full circuit | ≤ 40 cm (week 15), ≤ 20 cm (week 16) |
| Telemetry | 15-min radio log at 10 Hz | < 1 % lost frames at ≤ 30 m range |
| Failsafe | manual mode, radio switched off | vehicle stops within 0.6 s |
| Robustness | no unexplained reset or hang during 5 full circuits | 0 occurrences |

---

## 2. Users and stakeholders

### 2.1 Personas

| Persona | Description | Primary need |
|---|---|---|
| Test operator | Team member on the course with laptop, radio and the vehicle | Start runs, drive manually, stop instantly, see what the vehicle thinks |
| Firmware developer | Team member implementing and tuning modules | Clear module boundaries, testable logic, parameters changeable at run time, high-rate data capture |
| Examiner | Professor during the graded demonstrations | Visible control loop with user reference, telemetry, manual and automatic modes, safe behaviour |

### 2.2 User stories

- As a test operator, I want to start an autonomous run with one button press (B1) or one command, so that the run is reproducible.
- As a test operator, I want any `STOP` command, from either port and in any mode, to stop the vehicle, so that I can always intervene.
- As a test operator, I want the vehicle to stop by itself when the radio link is lost in manual mode, so that a dropped link cannot cause a runaway.
- As a test operator, I want live pose, mode, waypoint index and fault codes at 10 Hz, so that I can tell a sensor problem from a control problem on the spot.
- As a firmware developer, I want to change any gain at run time and print all parameters as a `#define` block, so that tuning does not need a rebuild per iteration.
- As a firmware developer, I want to record 100–200 Hz data in RAM and download it afterwards, so that I can tune loops that the 10 Hz radio cannot show.
- As a firmware developer, I want every logic module to compile and run on my Mac, so that I can test the EKF, the path follower and the state machine before the hardware exists.
- As an examiner, I want to set a speed or distance reference and see the loop follow it, so that requirement R3 of the brief is demonstrated.

### 2.3 Operating modes (instead of roles)

The firmware has no user accounts. Authority comes from the operating mode:

| Mode | Who commands motion | Allowed commands | Leaves the mode by |
|---|---|---|---|
| `IDLE` | nobody, motors disabled | everything except `DRIVE` | `MODE`, console command, B1 |
| `BENCH` | console `D`, `W`, open-loop duty | all console commands | end of move, `s`, `STOP`, fault |
| `MANUAL` | `DRIVE(v, ω)` from radio or console `M` | `DRIVE`, `STOP`, `MODE`, parameter read | `MODE IDLE`, `STOP`, heartbeat loss → `IDLE` |
| `AUTO` | mission state machine | `STOP`, `MODE IDLE`, parameter read, telemetry | finish, `STOP`, fault |
| `FAULT` | nobody, motors disabled | `STATUS`, `CLEAR` (= `r`), parameter read | `CLEAR` after the cause has gone |

`STOP` is accepted in every mode from every port (REQ-COM-01).

---

## 3. Architecture

### 3.1 Layers

```
 ┌─────────────────────────────────────────────────────────────────────────┐
 │  APPLICATION     app  (init sequence, main loop, slot dispatch)          │
 ├─────────────────────────────────────────────────────────────────────────┤
 │  MISSION         msn  (mode + state machine)    evd (1-D evasion)        │
 ├─────────────────────────────────────────────────────────────────────────┤
 │  GUIDANCE        nav  (path follower, turn controller, approach)         │
 │                  map  (course data: segments, corridors, landmarks)      │
 ├─────────────────────────────────────────────────────────────────────────┤
 │  ESTIMATION      ekf  (5-state EKF)   att (roll/pitch)                   │
 │                  gnd  (ground classes, edge events)                      │
 │                  lat  (face fit, post notch)   fwd (reflex, free space)  │
 ├─────────────────────────────────────────────────────────────────────────┤
 │  MOTION          drv  (v,ω / move / turn → wheel references, sync)       │
 │                  whl  (per-wheel P-position + FF + PI speed)  prof       │
 ├─────────────────────────────────────────────────────────────────────────┤
 │  DEVICES         mot  enc  imu  vl  bat  com_uart                        │
 ├─────────────────────────────────────────────────────────────────────────┤
 │  SYSTEM          sys_time  sys_sched  sys_fault  par  tlm  con  proto    │
 ├─────────────────────────────────────────────────────────────────────────┤
 │  VENDOR          CubeMX HAL, CMSIS, VL53L1X ULD, (IMU vendor regs)       │
 └─────────────────────────────────────────────────────────────────────────┘
```

**Dependency rule (REQ-ARC-01).** A module may call only modules in its own layer or below. SYSTEM modules may be called from any layer. Upward communication happens through return values, status structs that the upper layer reads, or event flags. Callbacks pointing upwards are not allowed. The single exception is `sys_fault_raise()`, which every layer may call.

**Pure vs. hardware modules (REQ-ARC-02).** These modules MUST NOT include `main.h`, `stm32f4xx_hal*.h` or any CMSIS header, so they compile on the host: `prof`, `whl`, `drv`, `att`, `gnd`, `lat`, `fwd`, `ekf`, `map`, `nav`, `evd`, `msn`, `proto`, `par`. Their inputs are plain structs; their outputs are plain structs. Only the device and system modules touch hardware.

### 3.2 Data flow per control period

```
 1 kHz tick ISR ──► enc snapshot (cntL, cntR, t_us) ──┐
 IMU DRDY IC ISR ─► SPI DMA ─► imu ring (t_us, ω, a, T)│
 VL I²C ISRs ────► vl results (range, σ, S, t_us)      │
                                                       ▼
 50 Hz   S_CTRL, first step (D-30):
         ekf_predict( Δs_L, Δs_R, ∫ψ̇ dt )  ◄── imu_yaw_integral_at (uses att φ, ϑ)
         ekf_update( ZUPT | edge | face | post )  ◄── gnd, lat
                                                       │ pose x̂, P of this tick
         then    gnd_step ─► fwd_step (reflex) ─► msn_step ─► nav_follow/turn/final ─► drv_step ─► whl_step ─► mot_apply
                                                    ▲            ▲
                                                  evd          map
 10 Hz   tlm_fast ─► proto ─► com_uart (USART1, USART2)
```

### 3.3 Source layout

All user code lives in `Core/Inc` and `Core/Src`. CubeIDE always compiles these folders, and they survive regeneration. Adding source folders to the `.cproject` is not allowed (REQ-ARC-03), because CubeMX 2.x rewrites `.cproject` and would drop them silently.

```
Challenge_TestHC/
├── Challenge_TestHC.ioc                  CubeMX, owned by CubeMX (§4)
├── Core/
│   ├── Inc/
│   │   ├── main.h                        CubeMX
│   │   ├── app.h        app_config.h     build switches, rates, feature flags
│   │   ├── units.h                       constants, conversions, wrap_pi, clampf
│   │   ├── sys_time.h   sys_sched.h   sys_fault.h   par.h   par_table.h
│   │   ├── mot.h  enc.h  imu.h  imu_lsm6ds3.h  vl.h  bat.h  com_uart.h
│   │   ├── prof.h  whl.h  drv.h
│   │   ├── att.h  gnd.h  lat.h  fwd.h  ekf.h
│   │   ├── map.h  nav.h  evd.h  msn.h
│   │   ├── proto.h  con.h  tlm.h
│   │   ├── build_info.h                  generated by the pre-build step (git hash)
│   │   └── calib.h                          optional calibration firmware (D-31, D-47)
│   └── Src/
│       ├── main.c                        CubeMX + 4 USER CODE hooks only (§16.2)
│       ├── stm32f4xx_it.c  stm32f4xx_hal_msp.c   CubeMX (+ fault hooks in USER CODE)
│       ├── app.c  sys_*.c  par.c  …      one .c per header above
│       ├── course_jardin.c               generated by tools/course_gen.py
│       ├── course_rect10.c               test course, 10 × 10 m rectangle
│       ├── calib.c                       optional calibration firmware (D-31, D-47)
│       └── vl53l1x_uld/                  ST Ultra Lite Driver: VL53L1X_api.c,
│                                         VL53L1X_calibration.c, vl53l1_platform.c
├── test/                                 host unit tests (not in the CubeIDE build)
│   ├── Makefile   test_main.c   t_*.c    plant models: sim_plant.c
└── tools/
    ├── straight_scale.py  umbmark.py  ffit.py   phase-1 tools, exist (Python 3 standard library only)
    ├── gen_build_info.sh                 pre-build step, exists
    ├── course_gen.py   course_jardin.yaml   course_rect10.yaml   not yet written
    └── calib_host.py                     optional, belongs to the calibration firmware: parses captured logs, `eval` prints `P` lines / `calib_result.h` (D-47)
```

The ULD folder sits inside `Core/Src`, so it is compiled without changing `.cproject`. **[VERIFY]** that CubeIDE picks up the sub-folder automatically. If it does not, flatten the files into `Core/Src` with prefix `vl53l1x_`.

### 3.4 Build variants

| Switch (`app_config.h`) | Values | Effect |
|---|---|---|
| `APP_CALIB` | 0 / 1 | 1 = calibration firmware (`Calib_Loop`). Optional (D-31); builds since D-47 (`calib.c`/`calib.h` exist, D-27). 0 = vehicle firmware. |
| `FEAT_IMU` | 0 / 1 | 0 = no IMU; EKF uses encoder heading (§7.17.7). For work before the IMU arrives. |
| `FEAT_VL` | 0 / 1 | 0 = no VL53L1X; ground interlock and reflex disabled, AUTO refuses to start unless `msn_allow_nosensors` is set. |
| `FEAT_BIN_PROTO` | 0 / 1 | 0 = text console only on both ports (current behaviour). |
| `FEAT_CAPTURE` | 0 / 1 | RAM capture buffer (48 KB). |
| `FEAT_FWD_ZONES` | 0 / 1 | 1 = F1/F2 cycle three 8×16 ROI zones (REQ-FWD-02, phase 6); 0 = one 16×16 ROI (D-73). |
| — | — | Phases 5 and 6 and the binary radio are not build switches but parameters, all off by default: `lat_en` (675), `evd_en` (759), `com1_mode` (901) (D-93). |
| `WHL_SPEED_EST` | `EST_DIFF` / `EST_MT` | Count difference (current) or sampled M/T method (§7.6.4). |
| `COURSE` | `COURSE_RECT10` / `COURSE_JARDIN` | Which generated course table is linked. |

Build configurations: **Debug** `-Og -g3`, **Release** `-O2 -g`. The competition build is Release. It MUST be built and run on the vehicle for the first time no later than week 13 (REQ-ARC-04), so that missing `volatile` qualifiers surface early.

### 3.5 Technology stack

| Layer | Technology | Rationale |
|---|---|---|
| MCU | STM32F446RET6, Cortex-M4F, 180 MHz, single-precision FPU | given by the course |
| HAL | STM32Cube HAL (F4), generated by STM32CubeMX standalone, edited in STM32CubeIDE 2.2 on macOS | team toolchain; LL only where noted |
| Language | C11 (`-std=gnu11`) | ISR linkage and hidden allocation pitfalls of C++ avoided |
| Compiler | `arm-none-eabi-gcc` from CubeIDE; host tests with Apple clang / gcc | — |
| Libraries | newlib-nano (no float printf), CMSIS, VL53L1X ULD | ULD < 10 KB vs. ~90 KB full API |
| Host tools | Python 3 + numpy, pyserial, matplotlib, PyYAML for the course generator and analysis; the phase-1 tools `straight_scale.py`, `umbmark.py`, `ffit.py` use the standard library only | ground station; `calib_host.py` (D-47) uses the standard library only |
| Version control | Git in Terminal, IDE for editing only | regeneration diffs must be reviewable |

---

## 4. Platform configuration (CubeMX target state)

The `.ioc` belongs to CubeMX. Every value below is entered in CubeMX, not patched in generated code. After every regeneration: `git diff Core/Src/main.c .cproject Core/Inc/stm32f4xx_hal_conf.h` (REQ-PLT-01). The start-up self-check (§5.8) measures the tick rate and the clock tree at run time and reports any mismatch.

**`.ioc` state as of commit `f126577` (2026-11-12).** The `.ioc` holds the complete target state of this section. It was generated with STM32CubeMX 6.18.1 from a scripted `.ioc` edit and reviewed; CSS on and USART1 19200 Bd were then set in the CubeMX GUI by the team before the commit (D-48, D-51). Verified in the generated code: PLLM 4, TIM2 PSC 89, TIM6 89/999, TIM1 ARR 8999, USER CODE hooks intact. New handles `hspi1`, `hi2c1`, `hi2c2`, `hiwdg`, `hdma_spi1_rx/tx`, `hdma_usart1_rx/tx` are not yet in `app_hw_t` and nothing uses them. Compile and link of `Core/Src` with arm-none-eabi-gcc 14.3 (`-Og`, `-O2`, `APP_CALIB` 0 and 1): 0 warnings. Not yet built in CubeIDE, not flashed.

### 4.1 Clock tree (unchanged from the current `.ioc`)

| Setting | Value |
|---|---|
| HSE | **BYPASS**, 8 MHz from the ST-Link MCO; PH1 free |
| PLL | source HSE, M = **4**, N = 180, P = 2 → SYSCLK 180 MHz; VCO input 2 MHz |
| AHB / APB1 / APB2 | /1 / /4 / /2 → HCLK 180, PCLK1 45 (timer clock 90), PCLK2 90 (timer clock 180) MHz |
| Voltage scale / over-drive / flash latency | VOS1 / on / 5 wait states |
| LSE / LSI | off / on (IWDG) |
| HSE start-up timeout | **1000 ms** in `stm32f4xx_hal_conf.h` (`HSE_STARTUP_TIMEOUT`), done 2026-11-12 (O-10) |
| CSS | **on** `[PHASE 2]`; `HAL_RCC_CSSCallback` implemented in `sys_fault.c` (§7.3). **In the `.ioc` since `f126577`** (set in the GUI, D-48); `HAL_RCC_CSSCallback` is not written yet: until then an HSE failure ends in `NMI_Handler` (`sys_fault_hard_stop()`, then halt) without a fault record |

### 4.2 Timers

| Timer | Function | Clock | PSC | ARR | Result | Changes vs. today |
|---|---|---|---|---|---|---|
| TIM1 | PWM CH1–CH4 → BTS7960 | 180 MHz | 0 | **8999** | 20 kHz, 9000 steps | ARR set in CubeMX instead of overwritten by `PWM_Setup()` |
| TIM2 | 32-bit time base + CH2 input capture (IMU DRDY) | 90 MHz | **89** | 0xFFFFFFFF | 1 MHz, wraps every 71.6 min | PSC 0 → 89; started at boot |
| TIM3 | encoder L (PA6/PA7) | 90 MHz | 0 | 65535 | encoder mode TI1+TI2 (×4), IC filter 15, CKD /1 | — |
| TIM8 | encoder R (PC6/PC7) | 180 MHz | 0 | 65535 | as TIM3, CKD /2 | — |
| TIM6 | scheduler tick | 90 MHz | **89** | **999** | **1 kHz** | was PSC 8999 / ARR 119 (83 Hz, wrong) or 199 (50 Hz) |
| SysTick | HAL time base | HCLK | — | — | 1 kHz | stays SysTick (TIM6 must not be the HAL time base) |
| DWT | cycle counter | 180 MHz | — | — | slot timing, calibration firmware | enabled in `sys_time_init()` |

`APP_CALIB = 1` writes TIM6 ARR = 19999 at start (PSC 89 → 50 Hz), so the calibration firmware keeps the tick rate it was verified with (REQ-PLT-02, §7.27).

TIM1 output configuration: PWM mode 1, polarity high, idle state reset, no dead time (the BTS7960 handles it internally), break disabled. With MOE cleared, all four outputs are low.

### 4.3 Pin allocation (complete)

Pins marked **new** are not in the current `.ioc`. XSHUT assignments follow `MR2006B_Pinout.xlsx` of 7 Oct. If that file has been changed since, reconcile it with this table before wiring, and update both.

| Pin | Morpho | Function | Peripheral / mode | Init | Pull | Target |
|---|---|---|---|---|---|---|
| PA8 | CN10-23 | PWM L forward | TIM1_CH1 | — | none | BTS7960 L RPWM |
| PA9 | CN10-21 | PWM L reverse | TIM1_CH2 | — | none | BTS7960 L LPWM |
| PA10 | CN10-33 | PWM R forward | TIM1_CH3 | — | none | BTS7960 R RPWM |
| PA11 | CN10-14 | PWM R reverse | TIM1_CH4 | — | none | BTS7960 R LPWM |
| PB12 | CN10-16 | `EN_L` | GPIO out PP | **low** | pull-down (+ ext. 10 kΩ) | BTS7960 L R_EN+L_EN |
| PB13 | CN10-30 | `EN_R` | GPIO out PP | **low** | pull-down (+ ext. 10 kΩ) | BTS7960 R R_EN+L_EN |
| PA6 / PA7 | CN10-13 / -15 | encoder L A/B | TIM3_CH1/CH2 | — | none (3 kΩ on encoder) | motor L |
| PC6 / PC7 | CN10-4 / -19 | encoder R A/B | TIM8_CH1/CH2 | — | none | motor R |
| PA2 / PA3 | internal | console | USART2 TX/RX | — | none | ST-Link VCP |
| PB6 | CN10-17 | radio TX | USART1_TX | — | none | HC-12 RXD |
| PB7 | CN7-21 | radio RX | USART1_RX | — | **pull-up** (O-15) | HC-12 TXD |
| PC9 | CN10-1 | `HC12_SET` (`.ioc` label `HC12_Set`, D-50) | GPIO out PP | **high** | none | HC-12 SET |
| PB3 / PB4 / PB5 | CN10-31 / -27 / -29 | IMU SPI | SPI1 SCK/MISO/MOSI | — | none | IMU `[PHASE 2]` |
| PA4 | CN7-32 | `IMU_CS` | GPIO out PP, very high speed | **high** | none | IMU CS `[PHASE 2]` |
| PA1 | CN7-30 | IMU DRDY | TIM2_CH2 input capture, rising | — | none | IMU INT1 `[PHASE 2]` |
| PB8 / PB9 | CN10-3 / -5 | ground bus | I2C1 SCL/SDA, 400 kHz | — | ext. 2.2–4.7 kΩ | G1–G4 `[PHASE 3]` — **not fitted (D-70)**: bus stays in the `.ioc`, unused |
| PB10 / PC12 | CN10-25 / CN7-3 | horizontal bus | I2C2 SCL/SDA, 400 kHz | — | ext. 2.2–4.7 kΩ | F1, F2, S2, L1 `[PHASE 3]` (D-70) — PC12 as I2C2_SDA is accepted by CubeMX 6.18.1 (`GPIO_AF4_I2C2` in the generated msp), so the former `[VERIFY]` is resolved; the all-on-I2C1 fallback is not needed |
| PC0 | CN7-38 | `XSHUT_G1` | GPIO out PP | low | none | ground left outer — not fitted (D-70), stays low |
| PC1 | CN7-36 | `XSHUT_G2` | GPIO out PP | low | none | ground left inner — not fitted (D-70), stays low |
| PC2 | CN7-35 | `XSHUT_G3` | GPIO out PP | low | none | ground right inner — not fitted (D-70), stays low |
| PC3 | CN7-37 | `XSHUT_G4` | GPIO out PP | low | none | ground right outer — not fitted (D-70), stays low |
| PB14 | CN10-28 | `XSHUT_F1` | GPIO out PP | low | none | forward left |
| PB15 | CN10-26 | `XSHUT_F2` | GPIO out PP | low | none | forward right |
| PB0 | CN7-34 | `XSHUT_S1` | GPIO out PP | low | none | lateral left — used by **L1** (D-70); label kept |
| PB1 | CN10-24 | `XSHUT_S2` | GPIO out PP | low | none | lateral right |
| PA15 | CN7-17 | `VL_S1_INT` **new** | GPIO EXTI15, falling | — | pull-up | S1 GPIO1 (data ready) `[PHASE 5]` — used by **L1** (D-70) |
| PA12 | CN10-12 | `VL_S2_INT` **new** | GPIO EXTI12, falling | — | pull-up | S2 GPIO1 (data ready) `[PHASE 5]` |
| PA0 | CN7-28 | battery voltage | ADC1_IN0, 480 cycles | — | none | divider 47 k / 10 k, 100 nF at the node |
| PC4 / PC5 | CN10-34 / -6 | reserve analog | ADC1_IN14/IN15 | — | — | unused |
| PC8 | CN10-2 | `PROBE` | GPIO out PP, very high speed | low | none | oscilloscope: slot timing |
| PA5 | CN10-11 | `LED` (`.ioc` label `LD2 [Green Led]`, code uses `LD2_Pin`, D-50) | GPIO out PP | low | none | LD2 status |
| PC13 | CN7-23 | `START_BTN` | GPIO EXTI13, falling | — | none (board pull-up) | B1 |
| PA13 / PA14 | CN7-13 / -15 | SWD | SYS Serial Wire | — | — | ST-Link |
| PH0 | CN7-29 | HSE in | RCC_OSC_IN (BYPASS) | — | — | MCO |

**EXTI rule (REQ-PLT-03).** EXTI lines are shared by pin *number*. In use: 12, 13, 15 (all in `EXTI15_10_IRQHandler`). Any new interrupt input must use a free line number.

**Free after full allocation:** PB2, PC10, PC11 (USART3 reserve), PC14, PC15, PD2, PH1.

### 4.4 Peripherals

| Peripheral | Configuration | Phase |
|---|---|---|
| USART2 | 115200 8N1, TX+RX, oversampling 16, NVIC on. RX by interrupt (1 byte re-armed), TX by interrupt from a double buffer | 1 |
| USART1 | **19200 8N1 in the `.ioc` since `f126577`** (D-51, ahead of H11); both HC-12 modules are set to `AT+B19200` (team report 2026-11-17). 9600 8N1 stays the fallback if H11 fails at 19200 (D-35). The baud rate is changed in CubeMX, never in generated code. RX **DMA circular** 256 B + IDLE-line interrupt, TX **DMA normal** from a double buffer, NVIC on | 1 (IT) → 4 (DMA) Module settings (2026-11-21): both CH001, FU3, P8 (+20 dBm); the vehicle module is fed from 5 V (D-71). |
| SPI1 | full-duplex master, 8 bit, MSB first, CPOL 1 / CPHA 2nd edge (mode 3), software NSS, prescaler **/16** → 5.625 MHz (LSM6DS3 max 10 MHz **[VERIFY]**), RX+TX DMA | 2 |
| I2C1, I2C2 | fast mode 400 kHz, duty 2, 7-bit addressing, **interrupt mode, no DMA**, NVIC EV+ER on | 3 |
| ADC1 | 12 bit, right aligned, single conversion, software start, channel 0, 480 cycles; no DMA | 1 |
| IWDG | LSI, prescaler 32, reload 100 → 100 ms nominal (68–188 ms over the LSI tolerance); started last in `app_init()`. CubeMX generates `MX_IWDG_Init` (non-static, not declared in `main.h`) but not its call (D-49) | 2 |
| DBGMCU | `__HAL_DBGMCU_FREEZE_IWDG()` in Debug builds | 2 |

### 4.5 DMA allocation

**[VERIFY]** each stream/channel against RM0390 Table 29 (DMA2 request mapping) before generating.

| Request | Controller / stream / channel | Mode | Priority |
|---|---|---|---|
| SPI1_RX | DMA2 S0 ch3 | normal | very high |
| SPI1_TX | DMA2 S3 ch3 | normal | high |
| USART1_RX | DMA2 S2 ch4 | circular | medium |
| USART1_TX | DMA2 S7 ch4 | normal | low |
| (reserve) ADC1 | DMA2 S4 ch0 | — | not used, ADC is polled |

DMA1 stays entirely free (I²C reserve).

### 4.6 NVIC

Priority group 4 (4 bits pre-emption, 0 sub-priority). Lower number = higher priority.

| Interrupt | Pre-emption | Why |
|---|---|---|
| SysTick | 0 | `HAL_GetTick()` must advance while any ISR waits on a HAL timeout during init |
| TIM6 (tick) | 1 | encoder snapshot timing |
| TIM2 (IMU DRDY capture) | 2 | hardware latches the timestamp; the ISR only starts the SPI DMA |
| DMA2 S0 / S3 (SPI1) | 2 | completes the IMU read before the next sample |
| USART1, USART2, DMA2 S2 / S7 | 3 | byte rates ≤ 11.5 kHz |
| I2C1 / I2C2 EV + ER | 4 | VL53L1X transactions |
| EXTI15_10 | 4 | start button, lateral data-ready (timestamp read in the ISR, µs latency acceptable) |

### 4.7 Project settings

| Setting | Value |
|---|---|
| Generate peripheral initialisation as .c/.h pairs | off (as today) |
| Keep user code when regenerating | on |
| Minimum stack size | **0x1000** (vsnprintf + EKF locals) |
| Minimum heap size | 0x400 (newlib internal only; user code never calls `malloc`) |
| Use float with printf | **off** |
| C standard | gnu11 |
| Optimisation | Debug `-Og`, Release `-O2` |
| Warnings (global) | `-Wall -Wextra -Wdouble-promotion -Wshadow` |
| Forbidden flag | `-ffast-math` (changes IEEE semantics the EKF relies on) |
| Pre-build step | `../tools/gen_build_info.sh` → `Core/Inc/build_info.h` (git short hash, dirty flag, build date) |
| Post-build | `arm-none-eabi-size`, `-Wl,--print-memory-usage` |

---

## 5. Execution model

### 5.1 Principle

There is no RTOS (cyclic executive). One 1 kHz interrupt (TIM6) is the only scheduling source. The interrupt itself does almost nothing: it takes snapshots and sets flags. All computation runs in the main loop, in a fixed order, from flags. Every measurement carries a 1 µs timestamp from TIM2, taken at acquisition. Integrations use these timestamps, never nominal periods (REQ-EXE-01). *Timestamps beat sample rate.*

### 5.2 Tick ISR (`sys_sched_tick_isr`, called from `HAL_TIM_PeriodElapsedCallback` for TIM6)

In this order, and nothing else (REQ-EXE-02):

1. `t = TIM2->CNT` (µs).
2. `enc_snapshot_isr(t)`: read `TIM3->CNT`, `TIM8->CNT` into the double-buffered snapshot (§7.6).
3. `tick++` (`uint32_t`).
4. For each slot *i*: if `(tick - phase_i) % div_i == 0`: if `pending & bit_i`, then `overrun[i]++`; set `pending |= bit_i`.
5. `PROBE` pin toggle (Debug builds only).

Budget: ≤ 2 µs at 180 MHz. No floating point, no HAL call except the register reads above.

### 5.3 Slots

| Slot | Rate | Divider | Phase (tick) | Work, in this order | Budget |
|---|---|---|---|---|---|
| `S_FAST` | 1 kHz | 1 | 0 | `enc_update()`, `com_uart_poll()` (drain RX into parsers), `imu_drain()` → `att`, `vl_service()` (advance I²C state machines, hand new results to `gnd`/`lat`/`fwd`), `bat_service()` | 150 µs |
| `S_CTRL` | 50 Hz | 20 | **1** | **EKF step first** (D-30): build `ekf_odo_t` from the encoder count differences over the period (1 kHz snapshots) and `imu_yaw_integral_at()` at the encoder timestamp, `ekf_predict()`, then ZUPT and the queued aiding measurements (edge events, face, post) → `gnd_step()`, `fwd_step()` (reflex, staleness) → `msn_step()` (calls `nav_*`, `evd_*`) → `drv_step()` (runs both `whl_step()`) → `mot_set()`/`mot_apply()` | 600 µs, of which the EKF ≤ 300 µs (REQ-NFR-03) |
| `S_TLM` | 10 Hz | 100 | 7 | `tlm_fast()` or every 10th call `tlm_slow()`; console auto-print; LED | 400 µs |
| `S_SLOW` | 1 Hz | 1000 | 13 | statistics, CPU load, `sys_fault` housekeeping | 100 µs |

**EKF inside `S_CTRL` (D-30, REQ-EXE-03).** The EKF step is the first work item of `S_CTRL`; `gnd_step`, `fwd_step`, `msn_step` and `drv_step` of the same tick use the pose of that tick. There is no separate estimation slot and no cross-slot phase rule. The inputs stay timestamp-based (REQ-EXE-01): the encoder count differences over the period from the 1 kHz snapshots, and the yaw integral accumulated at the IMU rate (833 Hz, D-42) in `S_FAST` and read with `imu_yaw_integral_at()` at the encoder timestamp. `imu_drain()` and the attitude filter stay in `S_FAST`. The phase value 1 of `S_CTRL` dates from the former 200 Hz `S_EST` slot; it is kept in the table and has no significance any more (same comment in `sys_sched.c`). Phase 7 and 13 keep slow work out of the control tick.

*Why 50 Hz is enough for the EKF.* All integration uses timestamps, so the result does not depend on the step rate. The only rate-dependent error is the midpoint rule over one step, a relative chord error of Δθ²/24, i.e. Δs·Δθ²/24 in distance. At 0.3 m/s and 1 rad/s one 20 ms step has Δs = 6 mm and Δθ = 0.02 rad, so the error is 6·10⁻³ m · 4·10⁻⁴ / 24 = 1.0·10⁻⁷ m = 0.1 µm per step, 5 µm per second of motion, against 63.6 µm per encoder count (at 200 Hz: 1.6 nm per step). **Confirmed in simulation** (MATLAB study `Matlab/ekf_design/`, run in Octave, 2026-11-11): on identical sensor data the 50 Hz and the 200 Hz filter differ by 0.25 mm RMS in position (0.35 mm with the 833 Hz IMU rate of D-42), the back-shift error of 10–100 ms old queries is 1.27 mm at most at both rates, and rectangle closure, waypoint error and consistency agree within noise. The confirmation on the vehicle (phase 2) is still open.

**Deviation from the concept (D-1, §18.2).** The concept had wheel PI at 200 Hz, path follower at 100 Hz and mission at 20 Hz. This spec runs *mission, guidance, wheel control and (D-30) the EKF in one 50 Hz slot*:
- With count-difference speed estimation, 50 Hz is the correct wheel rate: one count per sample is 3.18 mm/s at 50 Hz, 12.7 mm/s at 200 Hz.
- A path follower faster than the loop that consumes its output adds nothing.
- 20 Hz is not harmonic with 50 Hz (ratio 2.5), and a mission running between control ticks would see half-updated state.
- The EKF in the same slot (D-30, version 1.0 had it at 200 Hz) removes a slot and the cross-slot phase rule, and the guidance always sees a pose of its own tick.

The guidance bandwidth (1.5–2 rad/s) is a factor ≥ 150 below 50 Hz. Raising the wheel loop to 200 Hz is possible later with `WHL_SPEED_EST = EST_MT` (§7.6.4) by changing `S_CTRL` to divider 5. That moves wheel control and the EKF step together (D-30); the cascade and the EKF read Δt from timestamps and are rate-independent (REQ-EXE-04).

### 5.4 Main loop

```c
void app_loop(void)                  /* called forever from main() USER CODE 3 */
{
    uint32_t p = sys_sched_take();   /* atomically read and clear `pending` */
    if (p & S_FAST) app_fast();
    if (p & S_CTRL) app_ctrl();
    if (p & S_TLM)  app_tlm();
    if (p & S_SLOW) app_slow();
    con_poll();                      /* text command execution, non-blocking */
    sys_wdg_service();               /* refresh only if the conditions of §5.7 hold */
    uint32_t pm = sys_irq_save();    /* mask interrupts (PRIMASK)            */
    if (!sys_sched_pending()) { __WFI(); }   /* sleep only if no slot is pending */
    sys_irq_restore(pm);             /* a pending tick is taken here          */
}
```

Every slot function MUST return within its budget and MUST NOT block (REQ-EXE-05). "Block" includes `HAL_Delay`, polling HAL calls with a timeout, busy-waiting on a flag, and blocking UART transmission. Exceptions are allowed only during `app_init()`.

**Sleep gate (REQ-EXE-15, D-32).** The WFI at the end of `app_loop()` MUST be entered with interrupts masked and only if no slot is pending (`sys_sched_pending()`). A plain `__WFI()` after `sys_sched_take()` can lose a tick that fires between the two: its slots then wait until the next interrupt (SysTick or a UART byte) and start up to 1 ms late, which violates REQ-NFR-05. With PRIMASK set, WFI still wakes as soon as an interrupt is pending, and the interrupt is taken at `sys_irq_restore()`. This is the second permitted use of the interrupt mask besides REQ-EXE-07. It adds no latency, because the mask is held for a few instructions and WFI does not sleep when an interrupt is already pending. UART bytes need no check: they are drained in `S_FAST`, at most 1 ms later.

### 5.5 Concurrency rules

| Rule | Requirement |
|---|---|
| REQ-EXE-06 | Data written in an ISR and read in the main loop is either (a) a single aligned 32-bit word declared `volatile`, or (b) a struct protected by a sequence counter (ISR increments `seq` before and after writing; reader retries while `seq` is odd or changed), or (c) a single-producer/single-consumer ring buffer with `volatile` head/tail indices. |
| REQ-EXE-07 | Short critical sections (`__disable_irq()` … `__enable_irq()`) are allowed only for copying ≤ 64 bytes; they MUST restore the previous PRIMASK state (`sys_irq_save()` / `sys_irq_restore()`). The one other permitted use of the interrupt mask is the sleep gate (REQ-EXE-15). |
| REQ-EXE-08 | No floating-point arithmetic in ISRs. Float lazy stacking is on by default, but keeping the FPU out of ISRs keeps their timing bounded and the rule simple. |
| REQ-EXE-09 | No HAL function with an internal timeout (`HAL_I2C_Master_Transmit`, `HAL_UART_Transmit`, `HAL_SPI_TransmitReceive`, `HAL_Delay`) is called from an ISR or from a slot function. Use `_IT` / `_DMA` variants. |
| REQ-EXE-10 | Each module owns its state. Other modules read it only through `const` accessors or by copying a published struct. No module writes another module's variables. |

### 5.6 Timing measurement

Each slot is wrapped by `SYS_SLOT_BEGIN(i)` / `SYS_SLOT_END(i)`, which read `DWT->CYCCNT` and keep `max_cycles[i]` and `sum_cycles[i]`. `S_SLOW` computes the CPU load = Σ slot cycles / 180·10⁶ per second and publishes it in `TELEM_SLOW`. `PROBE` (PC8) is high during `S_CTRL` in Debug builds, so the control slot can also be checked with an oscilloscope (REQ-EXE-11).

**Self-measurement for H2 (REQ-EXE-11, D-32).** `sys_sched` measures two things itself, integer arithmetic only, and `I` reports them (§9):
- the `S_CTRL` start-to-start period with the 1 µs TIM2 time base: minimum, maximum, sum and count of the intervals. The measurement is armed by the first start; the first interval after boot, which is late because of the boot printing, is not counted. TIM2 is used rather than the cycle counter because the main loop sleeps in WFI and the cycle counter is not guaranteed to count during sleep;
- the maximum execution time of the body of `sys_sched_tick_isr()` with `DWT->CYCCNT` (the CPU is awake there, and the limit of 2 µs needs sub-microsecond resolution).

Jitter is defined as max − min of the period. `I` reads the statistics without restarting the CPU-load sums; the console command `r` restarts the period statistics and the slot maxima (overrun counters and the tick count are never reset).

*Known limits.* TIM2, TIM6 and the CPU share one oscillator (HSE), so the mean period shows lost or shifted ticks and wrong dividers, not an oscillator frequency error; only an external instrument (oscilloscope on PC8) can show that. The tick-ISR time excludes exception entry/exit and the HAL dispatch in front of the callback (estimate, not measured: 0.5–1.5 µs more).

**Overrun policy (REQ-EXE-12).** `overrun[i] > 0` for `S_CTRL` (which includes the EKF step, D-30) raises `F_OVERRUN` (warning, logged). More than 10 overruns of `S_CTRL` within 1 s raises it to a controlled stop.

### 5.7 Watchdog

The IWDG is refreshed in `sys_wdg_service()` only if **all** of the following hold (REQ-EXE-13):
- `S_CTRL` completed within the last 30 ms (the EKF step is part of it, D-30);
- the main loop has run within the last 5 ms.

A watchdog reset is detected at the next boot (`RCC_CSR.IWDGRSTF`) and reported as `F_WDG_RESET` in `HELLO` and on the console. The flags are cleared with `__HAL_RCC_CLEAR_RESET_FLAGS()` after reading.

### 5.8 Start-up sequence (`app_init`)

Order is mandatory (REQ-EXE-14). Each step reports `OK` / `FAIL <code>` on USART2. The steps marked *fatal* go to `FAULT` on failure; the others mark the device unavailable.

| # | Step | Fatal |
|---|---|---|
| 1 | `sys_time_init()`: start TIM2 at 1 MHz, enable DWT. Read and clear the reset cause. | yes |
| 2 | `mot_init()`: EN_L/EN_R low, CCR1–4 = 0, start PWM on all four channels | yes |
| 3 | `enc_init()`: start TIM3/TIM8 encoder mode, zero counts | yes |
| 4 | `par_init()`: load compiled defaults, validate ranges | yes |
| 5 | `com_uart_init()`: arm USART2 RX, USART1 RX; print `HELLO` (version, git hash, reset cause, build flags) | no |
| 6 | Clock self-check: count TIM2 µs across 100 SysTick ms. Must be 100 000 ± 100 µs; else `F_CLOCK` (HSE probably not running). | yes |
| 7 | `bat_init()`, first reading. Below cut-off → warning (bench supply allowed). | no |
| 8 | `imu_init()` (if `FEAT_IMU`): WHO_AM_I, configure, start DRDY capture | no |
| 9 | `vl_init()` (if `FEAT_VL`): XSHUT sequence, address assignment, configuration, start ranging | no |
| 10 | `map_init()`: validate course table (§7.18.4) | no (AUTO then unavailable) |
| 11 | `ekf_init()`, `nav_init()`, `msn_init()` | yes |
| 12 | `sys_sched_start()`: start TIM6 interrupt | yes |
| 13 | After 1 s: report the measured tick rate (expect 1000.0 Hz ± 0.1 %) | no |
| 14 | `sys_wdg_start()` (Release always; Debug if `par.wdg_enable`) | — |

`HAL_Delay` is allowed only in steps 1–11.

---

## 6. Coding rules and conventions

### 6.1 Language rules

| ID | Rule |
|---|---|
| REQ-COD-01 | C11 (`gnu11`). No C++, no VLAs, no recursion, no `malloc`/`free`/`calloc`. All buffers are static and sized at compile time. |
| REQ-COD-02 | **Single precision only.** Every floating literal has the `f` suffix (`0.5f`). Use `sinf`, `cosf`, `atan2f`, `sqrtf`, `fabsf`, `fminf`, `fmaxf`. No `double` anywhere in user code. `-Wdouble-promotion` must be warning-free. |
| REQ-COD-03 | No `printf`/`sprintf` with `%f`. Format numbers as integers in scaled units (`fmt_milli()`, §6.5). |
| REQ-COD-04 | Fixed-width integer types (`uint8_t` … `int32_t`) for everything that has a size on the wire, in a register or in an array index. `int` only for loop counters bounded below 32 767. |
| REQ-COD-05 | Variables shared with an ISR are `volatile` and follow REQ-EXE-06. |
| REQ-COD-06 | Every `switch` has a `default`; every state machine handles every state explicitly. |
| REQ-COD-07 | Every loop has a compile-time or checked run-time bound. |
| REQ-COD-08 | `static` for everything that is file-local. Public symbols carry the module prefix. |
| REQ-COD-09 | No magic numbers in logic. Tunables are parameters (§10); physical constants are `#define` in `units.h` or the module header with unit and source in a comment. |
| REQ-COD-10 | Each float result that feeds an actuator or the EKF state is checked with `isfinite()` at the module boundary. A non-finite value raises `F_NUMERIC` (§11). |
| REQ-COD-11 | Angles are wrapped to (−π, π] with `wrap_pi()` after every addition. Differences of angles always go through `wrap_pi()`. |
| REQ-COD-12 | Timestamps are `uint32_t` µs; differences are computed as `(uint32_t)(t1 - t0)`, which is correct across the 71.6-min wrap. |
| REQ-COD-13 | Encoder counts are accumulated as `int32_t` from `int16_t` differences of the 16-bit counters. This is correct while `\|Δ\| < 32768` between two snapshots; the actual maximum is ≈ 11 counts per 1 ms snapshot at no-load speed (10.8·10³ counts/s), and still < 2000 if the main loop were to miss a full second. |

### 6.2 Naming

| Item | Convention | Example |
|---|---|---|
| Public function | `<prefix>_<verb>[_object]` | `whl_step()`, `ekf_update_edge()` |
| Type | `<prefix>_<name>_t` | `whl_state_t`, `proto_frame_t` |
| Enum constant | `<PREFIX>_<NAME>` upper case | `MSN_ST_APPROACH` |
| Macro | upper case with prefix | `WHL_SIDE_L` |
| Unit suffix on every physical variable | `_m`, `_mps`, `_mps2`, `_rad`, `_radps`, `_s`, `_us`, `_ms`, `_v`, `_hz`, `_cnt`, `_d` (duty fraction), `_pct` | `v_ref_mps`, `t_us`, `duty_d` |
| Side index | `WHL_L = 0`, `WHL_R = 1` | arrays `[2]` |

Parameter names (§10) are the exception: they carry no unit suffix, because their unit is part of the parameter descriptor and the catalogue.

Module prefixes: `app`, `sys`, `par`, `mot`, `enc`, `prof`, `whl`, `drv`, `bat`, `imu`, `att`, `vl`, `gnd`, `lat`, `fwd`, `ekf`, `map`, `nav`, `evd`, `msn`, `com`, `con`, `proto`, `tlm`, `cal` (existing `Calib_*` keeps its names).

### 6.3 Status and error returns

```c
typedef enum {
    ST_OK = 0,
    ST_BUSY,        /* operation in progress, call again        */
    ST_TIMEOUT,     /* peripheral did not respond in time        */
    ST_BUS,         /* I²C NACK / bus error / SPI error          */
    ST_RANGE,       /* argument out of the allowed range         */
    ST_STATE,       /* not allowed in the current mode/state     */
    ST_CRC,         /* frame or data integrity error             */
    ST_NODEV,       /* device absent or disabled                 */
    ST_REJECT       /* measurement rejected by a gate            */
} st_t;
```

Functions that can fail return `st_t`. Functions that cannot fail return `void` or the value. A caller MUST handle or explicitly ignore (`(void)`) every `st_t` (REQ-COD-14).

### 6.4 Units and conversions (`units.h`)

```c
#define PI_F          3.14159265f
#define TWO_PI_F      6.28318531f
#define DEG2RAD_F     0.0174532925f
#define RAD2DEG_F     57.2957795f
#define G_MPS2        9.80665f

static inline float wrap_pi(float a);          /* → (−π, π]          */
static inline float clampf(float x, float lo, float hi);
static inline float signf(float x);            /* −1, 0, +1          */
static inline float sqf(float x) { return x * x; }
```

**Console boundary.** Console commands (§9) use mm, mm/s, %, degrees and ms. `con.c` converts on entry and exit; no other module sees legacy units. The table in Appendix 19.2 converts every existing constant of the teammate's `main.c` into the SI parameter it becomes.

### 6.5 Text formatting

`con_printf(port, fmt, ...)` uses `vsnprintf` into a 128-byte stack buffer and hands the result to the port's TX ring (§7.22), dropping on overflow (counted, never blocking). Float values are printed through helpers that convert to scaled integers:

```c
/* fmt_fixed(buf, value, decimals): 1.2345f, 3 → "1.235" ; −0.0004f, 3 → "-0.000" */
int fmt_fixed(char *buf, size_t n, float value, uint8_t decimals);
```

### 6.6 Assertions

`SYS_ASSERT(cond)` → in Debug builds `sys_fault_raise(F_ASSERT, __LINE__)` plus the file ID; in Release builds the same, but only for asserts marked `SYS_ASSERT_SAFETY`. Plain asserts compile to nothing in Release. Assertions MUST NOT have side effects (REQ-COD-15).

### 6.7 Comments and headers

Every public function in a header has a comment with: purpose, units of every argument and return value, which context it may be called from (`ISR`, `main loop`, `init only`), and whether it is pure (REQ-COD-16). Every module `.c` starts with a header block naming the spec section it implements.

### 6.8 Memory budget

| Item | Budget | Expected |
|---|---|---|
| Flash total | < 192 KB (37 %) | 60–100 KB |
| ULD | < 10 KB | — |
| SRAM total | < 112 KB of 128 KB | ~70 KB |
| Capture buffer | 48 KB, static, `FEAT_CAPTURE` | — |
| UART buffers | USART1 RX 256 B + TX 2 × 128 B; USART2 RX 256 B + TX 2 × 256 B | — |
| IMU ring | 32 samples × 24 B | — |
| Event log | 64 × 12 B | — |
| Stack | 0x1000 (4 KB); high-water mark measured at boot by painting (`0xA5`) and reported in `TELEM_SLOW` | < 2.5 KB |

---

## 7. Module specifications

**Conventions for this section.** Pure modules (§3.1) expose `xxx_init(xxx_t *ctx, …)` and `xxx_step(xxx_t *ctx, inputs, outputs)`. `app.c` owns the one instance of each context (`static xxx_t g_xxx;`), so unit tests can create as many as they need. Hardware modules are singletons with plain functions. API listings are normative for names, arguments, units and semantics. Private helpers are free.

### 7.1 `sys_time` — time base

**Responsibility.** 1 µs monotonic time (TIM2), CPU cycle counter (DWT), reset cause.

```c
void     sys_time_init(TIM_HandleTypeDef *htim2);   /* init only: PSC must be 89 */
uint32_t sys_time_us(void);                          /* any context; TIM2->CNT    */
uint32_t sys_cycles(void);                           /* any context; DWT->CYCCNT  */
uint32_t sys_ms(void);                               /* = HAL_GetTick()           */
uint8_t  sys_reset_cause(void);                      /* bit field, read once at boot */
```

- REQ-TIM-01 `sys_time_init` MUST verify `htim2->Init.Prescaler == 89` and the timer clock at run time (§5.8 step 6).
- REQ-TIM-02 Reset cause bits: POR/BOR, pin, software, IWDG, WWDG, low-power. Reported in `HELLO`.

### 7.2 `sys_sched` — tick and slots

```c
st_t     sys_sched_start(TIM_HandleTypeDef *htim6);  /* init: ST_RANGE if PSC/ARR ≠ 89/999, else starts TIM6 IT */
void     sys_sched_tick_isr(void);                   /* ISR: §5.2                       */
uint32_t sys_sched_take(void);                       /* main: atomically fetch+clear    */
bool     sys_sched_pending(void);                    /* main, interrupts masked: a slot is pending (§5.4) */
uint32_t sys_sched_tick(void);                       /* ticks since start               */
void     sys_sched_stats(sys_sched_stats_t *out);    /* S_SLOW: copy, restart the per-second cycle sums */
void     sys_sched_stats_peek(sys_sched_stats_t *out); /* main: copy, sums untouched (console `I`) */
void     sys_sched_stats_reset(void);                /* main: restart slot maxima, period statistics, ISR maximum */
```

- REQ-SCH-01 Slot table (§5.3) is a `const` array; dividers and phases are compile-time constants.
- REQ-SCH-02 At 1 s after start, `tick` must equal 1000 ± 1 relative to `sys_time_us()`. Otherwise print a warning (TIM6 misconfigured — the O-1 class of error).
- REQ-SCH-03 `sys_sched_stats_t` holds: `overrun[]` (since boot, never reset), `max_cycles[]` and the `S_CTRL` period statistics (count, min, max, sum in µs) and `isr_max_cycles` (since boot or the last `sys_sched_stats_reset()`), `sum_cycles[]` (since the previous `sys_sched_stats()`) and `ticks`. The period arithmetic is integer only and lives in the header, so the host tests run it (`t_sched`).

### 7.3 `sys_fault` — faults and events

**Responsibility.** Central registry of fault codes (§11), latching, the reaction class, an event log ring buffer, and the low-level stop path used by `Error_Handler`, `HardFault_Handler`, `NMI_Handler` (CSS) and `HAL_RCC_CSSCallback`.

```c
void        sys_fault_raise(fault_t code, int32_t arg);     /* any context              */
void        sys_fault_clear(void);                          /* main: only if causes gone */
bool        sys_fault_active(fault_t code);
reaction_t  sys_fault_reaction(void);                       /* highest active reaction  */
uint16_t    sys_fault_first(void);                          /* first latched fault      */
void        sys_event(event_t ev, int32_t arg);             /* log + telemetry EVENT    */
void        sys_fault_hard_stop(void);                      /* register-level: EN low, CCR=0 */
```

- REQ-FLT-01 `sys_fault_hard_stop()` uses only direct register writes (`GPIOB->BSRR = (GPIO_PIN_12 | GPIO_PIN_13) << 16; TIM1->CCR1..4 = 0;`). It is safe from any ISR and from fault handlers.
- REQ-FLT-02 `Error_Handler()` (USER CODE in `main.c`), `HardFault_Handler`, `MemManage_Handler`, `BusFault_Handler`, `UsageFault_Handler` and `NMI_Handler` (USER CODE in `stm32f4xx_it.c`) call `sys_fault_hard_stop()` as their first statement. (Open item O-12.)
- REQ-FLT-03 `sys_fault_raise` with reaction ≥ `R_BRAKE` takes effect in the same control tick: `app_ctrl()` checks `sys_fault_reaction()` before `msn_step()`.
- REQ-FLT-04 The event log holds the last 64 events `{t_ms, code, arg}` and survives a fault (not a reset). It is downloadable with `EVLOG` (§9).

### 7.4 `par` — parameters

**Responsibility.** All tunables in one RAM struct, compiled defaults, run-time get/set by ID with range checks, a dump in `#define` format.

```c
typedef struct { /* one field per row of §10, SI units */ } par_t;
extern const par_t PAR_DEFAULT;
void         par_init(void);                       /* copy defaults, validate          */
const par_t *par(void);                            /* read access for everyone         */
st_t         par_set(uint16_t id, float value);    /* range check, apply, log event    */
st_t         par_get(uint16_t id, float *value);
const par_desc_t *par_desc(uint16_t id);           /* name, unit, min, max, flags      */
void         par_dump_defines(com_port_t port);    /* prints `#define PAR_xxx value`   */
```

- REQ-PAR-01 The descriptor table (`par_table.h`) is the single source for ID, name, unit, default, min, max and the flags `LIVE` (may change while moving) / `STOPPED` (only in `IDLE`/`BENCH` with the vehicle stationary). Parameters are declared once in an X-macro list, and the struct, the defaults and the table are generated from it (REQ-PAR-02).
- REQ-PAR-03 `par_set` outside the range or in the wrong mode returns `ST_RANGE` / `ST_STATE` and changes nothing.
- REQ-PAR-04 Modules read parameters through `par()` at every step. They do not cache them, so a live change takes effect at the next tick. Derived constants (e.g. SIMC gains) are recomputed by the owning module when `par_generation()` changes.
- REQ-PAR-05 IDs are stable. A removed parameter's ID is never reused.

### 7.5 `mot` — motor actuation (BTS7960)

**Hardware.** One BTS7960 module per motor. RPWM = forward, LPWM = reverse, R_EN + L_EN bridged on one GPIO per module. With both PWM inputs low and EN high, both low-side switches conduct: the winding is short-circuited (**brake**). With EN low, all switches are off (**coast**, high impedance).

```c
void  mot_init(TIM_HandleTypeDef *htim1);            /* EN low, CCR=0, start 4 PWM ch.   */
void  mot_enable(bool on);                           /* both EN lines                    */
void  mot_set(uint8_t side, float duty_d);           /* command for the next mot_apply() */
void  mot_apply(void);                               /* single writer of CCR1..4         */
void  mot_brake(void);                               /* duty 0 both, EN high             */
float mot_duty(uint8_t side);                        /* last applied, after sign/limits  */
```

| ID | Requirement |
|---|---|
| REQ-MOT-01 | `mot_apply()` is the **only** code that writes CCR1–CCR4 (besides `sys_fault_hard_stop()`). |
| REQ-MOT-02 | Mapping: `m = duty_d · MOT_SIGN[side]`; `m > 0` → forward channel = `round(\|m\| · (ARR+1))`, reverse channel = 0; `m < 0` → mirrored; `m = 0` → both 0. The inactive channel is written **before** the active one. Both channels can never be non-zero at the same time, not even for one instruction. |
| REQ-MOT-03 | `\|duty_d\|` is clamped to `mot_d_max` (default 1.0). Values with `0 < \|m\| < mot_d_min` (driver output floor, `[MEASURE]`, default 0.0) are written as 0. |
| REQ-MOT-04 | `MOT_SIGN_L = −1`, `MOT_SIGN_R = +1` (measured on the vehicle harness 8 Oct). Positive `duty_d` drives the wheel forward. |
| REQ-MOT-05 | EN is high only while the drive layer is in a closed-loop or open-loop mode. `IDLE` and `FAULT` keep EN low. |
| REQ-MOT-06 | Open-loop duty from the console (`BENCH`) is slew-limited to `mot_slew_ol` (2.0 /s = 0→100 % in 0.5 s), and a sign change passes through 50 ms of zero. Closed-loop duty is **not** slew-limited. The loops assume an unlimited actuator. |

### 7.6 `enc` — encoders and odometry increments

#### 7.6.1 Interface

```c
typedef struct {
    int32_t  cnt[2];          /* accumulated counts, wheel-forward positive      */
    uint32_t t_us;            /* TIM2 timestamp of the snapshot                   */
} enc_reading_t;

void enc_init(TIM_HandleTypeDef *htim3, TIM_HandleTypeDef *htim8);
void enc_snapshot_isr(uint32_t t_us);   /* ISR (tick): latch 16-bit CNT + time     */
void enc_update(void);                  /* S_FAST: accumulate int32 totals         */
enc_reading_t enc_read(void);           /* latest accumulated reading              */
void enc_history(uint8_t side, enc_hist_t *out); /* last 64 snapshots (M/T)        */
void enc_zero(void);                    /* only when stationary                    */
```

- REQ-ENC-01 Sign: `ENC_SIGN_L = +1`, `ENC_SIGN_R = −1` (vehicle harness). Forward motion gives positive counts on both wheels.
- REQ-ENC-02 Totals are accumulated from `(int16_t)(cnt_now − cnt_prev)` (REQ-COD-13).
- REQ-ENC-03 Consumers (`drv`, `ekf`, `tlm`) keep their own previous `enc_reading_t` and form differences themselves. `enc` never resets a consumer's view.

#### 7.6.2 Distance per count

`m_per_cnt[side] = odo_m_per_cnt · odo_scale_l/r` with `odo_m_per_cnt = π · 0.0726 m / 3584 = 6.3638·10⁻⁵ m` (calibrated mean, 8 Oct) and `odo_scale_L/R = 1.0` until UMBmark (`[MEASURE]`). Only the ratio D/C is calibrated. If per-wheel CPR values are ever entered, D must rise to ≈ 73.06 mm to keep the mean (open item O-7).

#### 7.6.3 Backlash dead band `[PHASE 5]`

For odometry (EKF input only, not the wheel loops): per wheel, track the direction of the last count change. After a reversal, the first `odo_backlash_l` / `odo_backlash_r` counts (from calibration test `L`, default 0) are not converted to distance. REQ-ENC-04.

#### 7.6.4 Speed estimation

`EST_DIFF` (default, current behaviour). At each control step with snapshot pair (n₀, t₀) → (n₁, t₁):
`v_raw = m_per_cnt · (n₁ − n₀) / ((t₁ − t₀)·10⁻⁶)`, then `v̂ ← v̂ + α (v_raw − v̂)` with `whl_speed_alpha` = 0.5 (τ ≈ 29 ms at 50 Hz). Resolution 3.18 mm/s per count at 50 Hz.

`EST_MT` `[PHASE 5]`. From the 1 kHz history: within the window W = control period, find the first and last snapshot at which the count changed (`k_f`, `k_l`). If at least two changes exist: `v = m_per_cnt · (n_kl − n_kf) / (t_kl − t_kf)`. If fewer and no change for > `enc_mt_zero_s` (0.1 s): v = 0. Otherwise: `v = ±m_per_cnt / (t_now − t_last_change)` (upper bound, decays). This improves low-speed resolution: at 10 mm/s (≈ 3 counts per 20 ms) the count difference is uncertain by ±1 count = ±33 %, the M/T estimate by about ±8 % (1 ms time quantisation at both ends of a ≈ 13 ms interval). REQ-ENC-05: both estimators are unit-tested against the same synthetic edge trains (§14.1).

### 7.7 `prof` — trapezoidal profiles (pure)

```c
typedef struct { float D, V, ta, td, T, t1, t2; int8_t dir; } prof_t;
st_t  prof_plan(prof_t *p, float dist, float v_nom, float t_acc_s, float t_dec_s);
void  prof_eval(const prof_t *p, float t_s, float *x, float *v, float *a);
float prof_duration(const prof_t *p);
```

Units are generic (m or rad).

- Full trapezoid: `T = |D|/V + (ta + td)/2`, t₁ = ta, t₂ = T − td.
- Triangle if `|D| < V (ta + td)/2`: `V' = 2|D|/(ta + td)`, `T = ta + td`.
- REQ-PRF-01 `x(T) = D` exactly (to 1e-6 relative), `v` continuous, `a` piecewise constant. `prof_eval` for `t ≥ T` returns `(D, 0, 0)`.
- REQ-PRF-02 `prof_plan` rejects `V ≤ 0`, `ta < 0.05 s`, `td < 0.05 s`, `|D| > 20 m` with `ST_RANGE`.

The same file provides a rate limiter for online references:
`float ramp_step(ramp_t *r, float target, float rate_up, float rate_down, float dt);`

### 7.8 `whl` — per-wheel controller (pure)

**Responsibility.** For one wheel: P position loop around a reference, model feedforward, PI speed loop, and fault detectors. It contains no mode logic. `drv` decides the references.

```c
typedef struct {
    float x_ref_m, v_ref_mps, a_ref_mps2;  /* reference from drv                  */
    float v_sync_mps;                      /* L/R coupling term from drv          */
    float x_m, v_mps;                      /* measured (enc)                      */
    float u_bat_v;                         /* filtered battery voltage (bat)      */
    float dt_s;                            /* from timestamps                     */
    bool  pos_loop;                        /* false: pure speed control (OPEN-like) */
} whl_in_t;

typedef struct {
    float duty_d;                          /* to mot_set()                        */
    float v_cmd_mps, e_x_m, e_v_mps, integ_d, ff_d;
    uint8_t flags;                         /* WHL_ROLLING, WHL_SAT, WHL_STALL, WHL_RUNAWAY, WHL_TRACK */
} whl_out_t;

void whl_init(whl_t *w, uint8_t side);
void whl_reset(whl_t *w);                  /* integrator 0, detectors cleared     */
void whl_step(whl_t *w, const whl_in_t *in, whl_out_t *out);
```

**Control law (REQ-WHL-01).** With side-specific parameters (§10, group WHL):

```
e_x    = x_ref − x                                          (if pos_loop, else 0)
v_cmd  = v_ref + sat(Kp_x · e_x, ±v_corr_max) + v_sync
e_v    = v_cmd − v̂
rolling: set when |v̂| > v_moving (8 mm/s), cleared when |v̂| < v_stopped (3 mm/s)
Ks*    = rolling ? Ks : Ks_break
ff     = 0                                            if |v_cmd| ≤ v_zero (2 mm/s)
       = sgn(v_cmd)·(Ks* + Kv·|v_cmd|) + Kv·τ_m·a_ref  otherwise
ff     ← ff · (U_ref / clamp(U_bat, 9.5, 12.8))       if ff_norm_en and battery present
u      = ff + Kp_v·e_v + I
I      ← clamp(I + Ki_v·e_v·dt, ±I_max)    only if |u| < 1 (conditional integration)
I      ← 0                                  if |v_cmd| ≤ v_zero and |v_ref| ≤ v_zero
duty   = clamp(u, ±1)
```

- REQ-WHL-02 The kick mechanism of the old code (40 % for up to 5 ticks) is **not** implemented. The `Ks_break` switching replaces it, because the kick acted per wheel independently and let one wheel break away first.
- REQ-WHL-03 Defaults (converted from the identification of 9 Oct, see Appendix 19.2): Kp_v = 0.45 /(m/s), Ki_v = 8.98 /m (SIMC "balanced", τ_c = 2θ), I_max = 0.30, Kp_x = 2.0 /s, v_corr_max = 0.10 m/s, τ_m = 0.050 s; feedforward L: Ks = 0.098, Kv = 1.275 /(m/s); R: Ks = 0.041, Kv = 1.361 /(m/s); Ks_break L/R = 0.141 / 0.169 (bench). All `[MEASURE]` with calibration `G` and `B` on the floor.
- REQ-WHL-04 **Detectors.** Each detector needs its condition for `whl_fault_time` (0.6 s) without interruption:
  - `WHL_STALL`: `|duty| ≥ 0.5` and `|v̂| < 5 mm/s`;
  - `WHL_RUNAWAY`: `duty > 0.1` and `v̂ < −20 mm/s`, or mirrored (wrong motor or encoder sign);
  - `WHL_TRACK`: `|e_x| > whl_track_max` (0.04 m) while `pos_loop`.

  They only *report*. `drv` raises the fault.
- REQ-WHL-05 `dt_s` outside [0.5, 2]·nominal (timing glitch): the step uses the nominal period for the integrator and increments a statistics counter.

### 7.9 `drv` — drive modes and wheel references (pure)

**Responsibility.** Converts the motion command of the upper layers into per-wheel references `(x_ref, v_ref, a_ref)` and runs the two `whl` controllers. It implements the end-of-move rules and L/R synchronisation and raises drivetrain faults.

**Modes.**

| Mode | Command source | References |
|---|---|---|
| `DRV_DISABLED` | — | EN low |
| `DRV_HOLD` | after any stop | EN high, duty 0 (brake); references frozen at the current position |
| `DRV_OPEN` | console open-loop duty | duty set directly, slew-limited (REQ-MOT-06) |
| `DRV_MOVE` | `drv_move(D, V, ta, td)` | straight line: both wheels follow `x0 + dir·x_prof(t)` |
| `DRV_TURN_ENC` | `drv_turn_enc(Δθ, ω, ta)` | turn in place by encoder angle: wheels follow `∓ (b/2)·θ_prof(t)`. Fallback without IMU. |
| `DRV_VEL` | `drv_vel(v, ω)` every control tick | `v_ref_L/R = v ∓ ω·b/2`, `x_ref += v_ref·dt`, `a_ref` from the rate limiter |

```c
void drv_init(drv_t *d);
st_t drv_move(drv_t *d, float dist_m, float v_mps, float t_acc_s, float t_dec_s);
st_t drv_move_from(drv_t *d, float dist_m, float v0_mps, float v_mps, float a_acc, float a_dec);
                                /* MOVE starting at the current speed (§7.19)   */
st_t drv_turn_enc(drv_t *d, float dtheta_rad, float w_radps, float t_acc_s);
void drv_vel(drv_t *d, float v_mps, float w_radps);       /* call every tick in VEL  */
void drv_open(drv_t *d, float duty_l, float duty_r);
void drv_hold(drv_t *d);        /* HOLD at the current position (EN high, duty 0)     */
void drv_stop(drv_t *d);        /* controlled: ramp v,ω → 0 at stop limits, then HOLD */
void drv_brake(drv_t *d);       /* immediate: duty 0, EN high, HOLD                   */
void drv_disable(drv_t *d);     /* EN low                                             */
void drv_step(drv_t *d, const drv_meas_t *m, drv_out_t *out);  /* S_CTRL            */
drv_status_t drv_status(const drv_t *d); /* mode, phase, event, sync max, errors     */
```

| ID | Requirement |
|---|---|
| REQ-DRV-01 | **MOVE** keeps the semantics of the current `D<mm>` command. Phase `MOVE` follows the profile with both `whl` in `pos_loop`. When the profile ends, phase `SETTLE`: a wheel with `dir·e_x < drv_pos_tol` (2 mm) is "reached" and braked (duty 0, integrator 0); a wheel not yet reached gets `v_cmd = clamp(Kp_x·e_x, ±drv_v_settle)` (20 mm/s) and is **never commanded backwards**. Done when both wheels are reached and `\|v̂\| < 10 mm/s` → event `DRV_EV_DONE`. After `drv_settle_timeout` (1.0 s) → `DRV_EV_TIMEOUT` (open item O-6). Then `HOLD`. |
| REQ-DRV-02 | **Synchronisation** in MOVE, TURN_ENC and VEL: `Δ = e_x,L − e_x,R`; `v_sync,L = +½·K_sync·Δ`, `v_sync,R = −½·K_sync·Δ` (K_sync = 3.0 /s, 0 = off). `max \|Δ\|` per move is reported in the status (`sync_max_m`). |
| REQ-DRV-03 | **VEL limits** (in this order): `\|v\| ≤ drv_v_max` (0.45 m/s), `\|ω\| ≤ drv_w_max` (2.5 rad/s), rate limits `drv_a_max` (0.3 m/s²) / `drv_a_stop` (0.5 m/s²) on v and `drv_alpha_max` (3.0 rad/s²) on ω. If `\|v\| + \|ω\|·b/2 > drv_v_whl_max` (0.45 m/s), reduce `\|v\|` and keep ω, so that curvature is preserved where possible. |
| REQ-DRV-04 | **Reference anti-windup** in VEL: `x_ref − x` is clamped to ±`drv_e_ref_max` (0.05 m) per wheel. A blocked wheel therefore cannot accumulate a large position debt that would make it jump when released. |
| REQ-DRV-05 | Mode changes between closed-loop modes are bumpless: the new references start at the measured positions, `a_ref = 0`, and integrators are kept. Changes into `DRV_OPEN` or `DRV_DISABLED` reset them. |
| REQ-DRV-06 | `whl` detector flags → `sys_fault_raise(F_STALL_L/R, F_RUNAWAY_L/R, F_TRACK_L/R)`; `drv` goes to `HOLD` (stall, track) or `DISABLED` (runaway). |
| REQ-DRV-07 | `drv_stop()` is the normal stop. It ramps down with `drv_a_stop`, and is used by STOP commands, mission ends and controlled-stop faults. `drv_brake()` is the reflex and fault stop. |
| REQ-DRV-08 | Wheelbase for the kinematics: `odo_wheelbase` (0.22325 m geometric; effective from UMBmark `[MEASURE]`). |

### 7.10 `bat` — battery voltage

```c
void  bat_init(ADC_HandleTypeDef *hadc1);
void  bat_service(void);   /* S_FAST: start a conversion every 20 ms, read the previous */
float bat_v(void);         /* filtered pack voltage [V], 0 if absent                    */
bool  bat_present(void);
```

- REQ-BAT-01 `U = adc / 4095 · 3.3 V · bat_ratio` with `bat_ratio` = 5.7 nominal (47 k/10 k, `[MEASURE]` with a multimeter). IIR with τ = `bat_tau` (0.2 s).
- REQ-BAT-02 `U < 3.0 V` → battery absent (USB bench). Feedforward normalisation and the cut-off are inactive.
- REQ-BAT-03 `U < bat_warn_v` (10.5 V) for 2 s → event `EV_BAT_WARN`. `U < bat_cut_v` (10.0 V) for 2 s → `F_BAT_LOW` (controlled stop, then `IDLE`; AUTO cannot start). The 2 s filter keeps a stall sag from tripping it.
- REQ-BAT-04 The ADC input has 100 nF to ground at the divider node. Source impedance 8.3 kΩ needs the 480-cycle sampling time.

### 7.11 `imu` — inertial sensor `[PHASE 2]`

**Selection.** The ICM-42688-P is unobtainable. The LSM6DSV (board STEVAL-MKI239A) was the default backend of versions 1.0–1.2, with the ISM330DHCX as backup. Because of availability the team changed the part to the **LSM6DS3** (D-42, decision D-1 in the technical reference). The breakout board is not yet known `[VERIFY]`; the variant is the **plain LSM6DS3** (confirmed by the team, 2026-11-11), not the LSM6DS3TR-C; the probe checks it through WHO_AM_I (§7.11.1). The module is split into a device-independent front end (`imu.c`) and a backend (`imu_lsm6ds3.c`). A different part needs only a new backend.

```c
/* backend interface (imu_xxx.c) */
typedef struct {
    st_t (*probe)(void);                       /* WHO_AM_I                        */
    st_t (*configure)(void);                   /* ODR, ranges, filters, DRDY      */
    void (*start_read_dma)(uint8_t *rx, uint8_t *tx, uint16_t n); /* from DRDY ISR */
    void (*decode)(const uint8_t *rx, int16_t g[3], int16_t a[3], int16_t *t);
    float gyro_lsb_radps, acc_lsb_mps2, temp_lsb_c, temp_off_c;
    float odr_hz;
} imu_backend_t;

/* front end */
st_t  imu_init(SPI_HandleTypeDef *hspi1, TIM_HandleTypeDef *htim2);
void  imu_drdy_capture_isr(uint32_t t_capture_us);  /* TIM2 CC2 ISR: start DMA       */
void  imu_dma_done_isr(void);                       /* SPI RX DMA complete: push ring */
void  imu_drain(att_t *att);                        /* S_FAST: convert, att, integral */
st_t  imu_yaw_integral_at(uint32_t t_us, float *psi_rad); /* ∫ψ̇ dt up to t (§7.11.3) */
bool  imu_alive(void);                              /* sample within imu_timeout    */
float imu_temp_c(void);
```

#### 7.11.1 LSM6DS3 configuration `[VERIFY]` every register value against the LSM6DS3 datasheet

| Item | Value | Note |
|---|---|---|
| WHO_AM_I (0x0F) | 0x69 (LSM6DS3) `[VERIFY]` | probe accepts only the confirmed value, anything else → `ST_NODEV`. The part is the plain LSM6DS3 (confirmed by the team, D-42). The LSM6DS3TR-C would read 0x6A and has slightly different registers, so the probe rejects it |
| Gyro | CTRL2_G (0x11): ODR 833 Hz, FS ±500 dps (17.50 mdps/LSB) | ±250 dps would leave too little margin over the 2.7 rad/s (154 dps) maximum spin |
| Accelerometer | CTRL1_XL (0x10): ODR 833 Hz, FS ±4 g (0.122 mg/LSB) | — |
| ODR | 833 Hz for gyro and accelerometer (the part has 12.5 / 26 / 52 / 104 / 208 / 416 / 833 / 1666 Hz, no 960 Hz `[VERIFY]`) | 833 Hz is the closest rate to the former 960 Hz and keeps the 1 kHz `S_FAST` drain valid (0.83 samples per tick on average). 1666 Hz is the alternative (D-42) |
| Performance mode | high-performance for both sensors (CTRL6_C `XL_HM_MODE` = 0, CTRL7_G `G_HM_MODE` = 0, the reset values `[VERIFY]`) | replaces the high-performance mode selection of the LSM6DSV |
| Filters | gyro high-pass off (CTRL7_G `HP_EN_G` = 0), gyro LPF1 off (CTRL4_C `LPF1_SEL_G` = 0), accelerometer anti-aliasing bandwidth at its reset value (CTRL1_XL `BW_XL`, CTRL4_C `XL_BW_SCAL_ODR` = 0) `[VERIFY]` | no digital filter delay in the yaw path; the analog bandwidths of the part apply |
| BDU | CTRL3_C (0x12) `BDU` = 1 | high/low bytes of one sample are never mixed |
| Auto-increment | CTRL3_C `IF_INC` = 1 | burst read |
| INT1 | INT1_CTRL (0x0D) `INT1_DRDY_G` = 1, push-pull, active high (CTRL3_C `PP_OD` = 0, `H_LACTIVE` = 0), pulsed mode if the part offers it (DRDY_PULSE_CFG_G `[VERIFY]`) | the TIM2 capture sees one rising edge per sample. If the DRDY stays latched, the pin falls only when the data are read, still one edge per sample while the read finishes within one sample period (1.2 ms) |
| Burst read | 14 bytes from OUT_TEMP_L (0x20): temperature, gyro XYZ (OUTX_L_G 0x22), accel XYZ (OUTX_L_XL 0x28) | 15 SPI bytes incl. address, ≈ 21 µs at 5.6 MHz. STATUS_REG (0x1E) is available for diagnostics `[VERIFY]` |

The design does not depend on the ODR. All integration uses timestamps, and 833 Hz is not an integer multiple of the 50 Hz EKF step (REQ-IMU-01). At 833 Hz the sample period is 1.2 ms and 16.7 samples arrive per 20 ms EKF period. Interface: SPI mode 3, at most 10 MHz `[VERIFY]`, 5.625 MHz is used.

**Noise (D-42).** The LSM6DS3 gyro is noisier than the LSM6DSV: typical gyro noise density about 7 mdps/√Hz against about 2.8 mdps/√Hz `[VERIFY]` (7 mdps/√Hz = 1.2·10⁻⁴ rad/s/√Hz). The placeholder default of `ekf_gyro_nd` (1.0·10⁻⁴ rad/s/√Hz) is therefore probably optimistic. It and `ekf_q_bg` stay unchanged `[MEASURE]`: the Allan variance measurement (H7) decides. Any heading accuracy estimate that used the LSM6DSV noise or bias stability must be re-checked with the measured values.

#### 7.11.2 Axis mapping and calibration

- REQ-IMU-02 A constant 3 × 3 signed permutation `IMU_AXIS_MAP` (in `imu.h`) maps sensor axes to body axes (x forward, y left, z up). It is set after mounting `[MEASURE]`: a positive (counter-clockwise) turn must give positive `ω_z`, and a nose-down tilt positive pitch.
- REQ-IMU-03 Temperature model on the z rate: `ω_z ← ω_z − (imu_tc1·ΔT + imu_tc2·ΔT²)` with `ΔT = T − 25 °C`. Coefficients come from a warm-up calibration run, default 0 `[MEASURE]`. The constant bias is *not* compensated here; the EKF estimates it.
- REQ-IMU-04 Mounting: rigid, at the drive-axle midpoint, away from the drivers. A mechanical requirement, recorded here because the kinematics assume it.

#### 7.11.3 Yaw integral

For every sample i (timestamp tᵢ from the input capture, rates in rad/s after mapping), `imu_drain` computes the projected yaw rate with the current attitude from `att` (§7.12):

`ψ̇ᵢ = (q·sin φ + r·cos φ) / cos ϑ`

and accumulates `Ψᵢ = Ψᵢ₋₁ + ψ̇ᵢ · (tᵢ − tᵢ₋₁)`. A ring of the last 32 `(tᵢ, Ψᵢ, ψ̇ᵢ)` is kept. At 833 Hz the 32 samples span 31 sample periods = 37.2 ms, enough for one 20 ms EKF period (D-30): the EKF needs Ψ at the previous and at the current encoder timestamp, at most 20 ms apart, plus the extrapolation of at most `imu_extrap_max` (2 ms).

**Ψ stays bounded (D-40).** The EKF uses only differences of Ψ, and a float32 Ψ loses resolution as the total turned angle grows. When `|Ψ|` of the newest sample exceeds 8 rad, `imu_drain` subtracts that value from all ring entries (re-base) and increments a re-base counter. A consumer must not subtract two Ψ values read across a re-base: the EKF reads Ψ at the previous and at the current encoder timestamp in the same `S_CTRL` step, after `imu_drain` of that tick.

`imu_yaw_integral_at(t)` returns Ψ at an arbitrary time t inside the ring by linear interpolation. Beyond the newest sample, it extrapolates by at most `imu_extrap_max` (2 ms) with the newest rate. Older or newer t → `ST_RANGE` (REQ-IMU-05).

- REQ-IMU-06 No sample for `imu_timeout` (20 ms) → `F_IMU_TIMEOUT` (measured from the last DRDY capture; R1 override until AUTO exists, D-59).
- REQ-IMU-07 Saturated samples (|raw| = 32767/−32768 on any gyro axis) are counted and flagged; three in a row → `F_IMU_SAT` (warning). The EKF inflates `q_θ` × 100 for that step. *(Not wired in the phase-2 code: `ekf_odo_t` has no saturation flag, OQ-11.)*

### 7.12 `att` — roll and pitch (pure) `[PHASE 2]`

Complementary filter, updated for every IMU sample:

```
φ̇ = p + (q sin φ + r cos φ) tan ϑ          ϑ̇ = q cos φ − r sin φ
φ_a = atan2(a_y, a_z)                       ϑ_a = atan2(−a_x, √(a_y² + a_z²))
if | |a| − g | < att_acc_gate · g:   φ += k (φ_a − φ),  ϑ += k (ϑ_a − ϑ),  k = Δt / att_tau
```

with `att_tau` = 1.0 s and `att_acc_gate` = 0.1. Initialised to the mean accelerometer angles over the first 0.5 s at standstill.

```c
void att_init(att_t *a);
void att_update(att_t *a, const float w_radps[3], const float acc_mps2[3], float dt_s);
float att_roll(const att_t *a);   float att_pitch(const att_t *a);
```

- REQ-ATT-01 On level ground at rest, |φ|, |ϑ| < 0.5° after 2 s. On a 6° ramp, ϑ is within 0.5° of the true pitch after 3 s.

---

### 7.13 `vl` — VL53L1X manager `[PHASE 3]`

#### 7.13.1 Sensor table

`const vl_cfg_t VL_CFG[8]` in `vl.c` (REQ-VL-01). **Fitted sensors (D-70, 2026-11-21): F1, F2, S2, optionally L1.** G1–G4 are not fitted and S1 is replaced by L1; the rows stay so the IDs do not change. A not-fitted sensor is marked absent at init (§7.13.2 step 2).

| ID | Name | Bus | XSHUT | 7-bit addr | Role | Mount (body, m) | View | Mode | ROI | Data ready |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | G1 | I2C1 | PC0 | 0x30 | **not fitted (D-70)** ground left outer | `x = gnd_x, y = +gnd_y_out` | down | short | 4×4 | polled |
| 1 | G2 | I2C1 | PC1 | 0x31 | **not fitted (D-70)** ground left inner | `x = gnd_x, y = +gnd_y_in` | down | short | 4×4 | polled |
| 2 | G3 | I2C1 | PC2 | 0x32 | **not fitted (D-70)** ground right inner | `x = gnd_x, y = −gnd_y_in` | down | short | 4×4 | polled |
| 3 | G4 | I2C1 | PC3 | 0x33 | **not fitted (D-70)** ground right outer | `x = gnd_x, y = −gnd_y_out` | down | short | 4×4 | polled |
| 4 | F1 | I2C2 | PB14 | 0x34 | forward left | `x = fwd_x, y = +fwd_y` | +x | short | 16×16 | polled |
| 5 | F2 | I2C2 | PB15 | 0x35 | forward right | `x = fwd_x, y = −fwd_y` | +x | short | 16×16 | polled |
| 6 | L1 | I2C2 | PB0 | 0x36 | landmarks, optional (D-70; replaces S1) | on top: `x = lm_x, y = lm_y`, height `lm_h` 0.175 m (D-95) | horizontal, yaw `lm_yaw` ≈ 45° from +x towards the path `[MEASURE]` | long `[DECIDE]` | 4×4 + baffle | EXTI PA15 |
| 7 | S2 | I2C2 | PB1 | 0x37 | lateral right; also the only ground sensor (D-70) | `x = lat_x, y = −lat_y` | −y, down by `lat_tilt` (§7.13.4) | short | 4×4 + baffle | EXTI PA12 |

Mounting positions are parameters (§10, group GEO) `[MEASURE]` on the finished chassis. Ground sensor lateral offsets default to 0.15 m (inner) and 0.25 m (outer) from the centre line, `[DECIDE]` D-4.

#### 7.13.2 Initialisation (init only, blocking allowed)

1. All XSHUT low (GPIO init state); wait 2 ms.
2. For each sensor in ID order: XSHUT high; poll `VL53L1X_BootState` every 2 ms for up to 100 ms; `VL53L1X_SetI2CAddress(0x29 → addr)`; `VL53L1X_SensorInit`; `SetDistanceMode(short)`; `SetTimingBudgetInMs(vl_tb_ms)`; `SetInterMeasurementInMs(vl_imp_ms)`; `SetROI` + `SetROICenter` per table; for S1/S2 `SetInterruptPolarity(active low)`. A sensor that does not boot is marked absent; the next sensor continues.
3. Start ranging in ID order. F2 starts 10 ms after F1, so the two forward emitters are out of phase.

Defaults `vl_tb_ms = 20`, `vl_imp_ms = 20` (50 Hz). **[VERIFY]** in the ULD documentation (UM2510) whether the inter-measurement period may equal the timing budget; otherwise 24 ms.

ULD platform functions (`vl53l1_platform.c`) are implemented with blocking `HAL_I2C_Mem_Read/Write` and a 5 ms timeout. They are used **only** during initialisation (exception to REQ-EXE-09).

#### 7.13.3 Run-time acquisition (non-blocking)

Each bus has its own state machine, advanced by `vl_service()` in `S_FAST` and by the HAL I²C completion callbacks. One transaction is in flight per bus at any time.

| Step | Transaction | Registers `[VERIFY]` against the ULD source |
|---|---|---|
| 1. ready? | 1-byte read | `GPIO__TIO_HV_STATUS` 0x0031; ready when bit 0 equals the inverted interrupt polarity (as `VL53L1X_CheckForDataReady`) |
| 2. result | 17-byte read from `RESULT__RANGE_STATUS` 0x0089 | decode exactly as `VL53L1X_GetResult` (range status mapping table, distance, ambient, signal per SPAD, SPAD count) |
| 3. clear | 1-byte write 0x01 to `SYSTEM__INTERRUPT_CLEAR` 0x0086 | — |

- REQ-VL-02 Polled sensors are checked every `vl_poll_ms` (5 ms) round-robin on their bus. EXTI sensors skip step 1: the EXTI ISR stores `t_ready = sys_time_us()` and sets a flag.
- REQ-VL-03 **Timestamp** of a result = middle of its integration window: `t_meas = t_ready − vl_tb_ms/2`. For polled sensors `t_ready` = the time the ready bit was first seen minus `vl_poll_ms/2`.
- REQ-VL-04 Transaction timeout 5 ms → abort, bus recovery (de-init, SCL as GPIO, 9 clock pulses, STOP, re-init), retry. Three recoveries within 1 s → `F_VL_BUS` for that bus.
- REQ-VL-05 Per-sensor timeout: no valid result for `vl_timeout` (0.2 s) → the sensor is marked stale. The consumer decides the reaction (§11).
- REQ-VL-06 Output per sensor, published with a sequence counter:

```c
typedef struct {
    float    range_m;       /* raw distance                                    */
    uint8_t  status;        /* ULD range status (0 = valid)                    */
    float    signal_kcps;   /* signal rate per SPAD                            */
    float    ambient_kcps;
    uint32_t t_us;          /* t_meas, REQ-VL-03                               */
    uint16_t seq;
} vl_meas_t;
const vl_meas_t *vl_get(uint8_t id);
```

The ULD result contains no per-measurement sigma value. The spread feature of the classification (§7.14) is therefore computed as the rolling standard deviation of the range over the last `gnd_sd_n` samples (REQ-VL-07). This replaces the "sigma" of the concept.

#### 7.13.4 Lateral sensor tilt (S1/S2) `[PHASE 3]` `[MEASURE]`

**Why.** A lateral sensor mounted flush (horizontal) at the housing wall, at `lat_h` = 0.07 m above the path, with ROI 4×4 (half field of view β = `lat_beta` ≈ 7.5° `[VERIFY]` against UM2510; 13.5° at 16×16) first sees flat ground at `lat_h / tan β` = 53 cm (29 cm at 16×16). A grass edge, edging or kerb closer than that is invisible, and the ground beyond returns only a weak grazing echo. S1/S2 are therefore tilted **down about the body x axis** by `lat_tilt` = θ, so that the beam axis meets the path at the boundary: `θ = arctan(lat_h / D_e)` for a boundary at horizontal distance `D_e` from the sensor.

**Geometry** (flat path, sensor height h = `lat_h`, depression angle θ, half field of view β = `lat_beta`):

| Quantity | Formula |
|---|---|
| beam axis meets the path at | `D_ax = h / tan θ`, slant range `r_ax = h / sin θ` |
| footprint on the path | from `D_near = h / tan(θ + β)` to `D_far = h / tan(θ − β)` (∞ if θ ≤ β); length ≈ 0.26·D²/h for D ≫ h |
| horizontal range of a hit | `r_lat = r·cos θ_eff` |
| height of the hit point above the path | `z = h − r·sin θ_eff` (0 on flat path, > 0 raised, < 0 drop) |
| effective depression with roll φ (`att_roll`, positive lifts the +y side) | `θ_eff = θ − φ` (S1, left), `θ_eff = θ + φ` (S2, right) |
| error of z per degree of uncompensated roll | ≈ `D_ax · 0.0175` m/° |

Expected values for the three test angles (h = 7 cm, ROI 4×4, all lengths in cm):

| θ (`lat_tilt`) | `D_ax` | `D_near` – `D_far` | footprint length | `r_ax` | footprint shift per 1° roll | z error per 1° roll |
|---|---|---|---|---|---|---|
| 13° (0.227 rad) | 30.3 | 18.7 – 72.7 | 54 | 31.1 | 2.4 | 0.53 |
| 15° (0.262 rad) | 26.1 | 16.9 – 53.2 | 36 | 27.0 | 1.8 | 0.46 |
| 19° (0.332 rad) | 20.3 | 14.0 – 34.4 | 20 | 21.5 | 1.15 | 0.35 |

Smaller angles reach further but smear the edge over a longer footprint; larger angles localise the edge better but see less far. Pitch does not enter in first order: the beam axis is the body y axis, and pitch rotates about it (contrast with the G and F sensors, §7.14). Roll does, which is why REQ-LAT-04 compensates it.

- REQ-VL-08 `VL_CFG` carries the tilt per sensor. The body-frame view vector of S1 is `(0, +cos θ, −sin θ)`, of S2 `(0, −cos θ, −sin θ)`, with θ = `lat_tilt`. `lat_tilt` = 0 reproduces the horizontal view of version 1.0.
- REQ-VL-09 Mechanics: a fixed wedge bracket sets θ (no adjustable joint); the sensor window stands proud of the wall; housing opening and baffle clear the cone θ ± β by at least 2° on every side, otherwise the cover reflects into the receiver. `lat_h` is measured to the optical centre of the sensor.
- REQ-VL-10 Tilt check: `LATCAL` (§9) measures the median slant range of S1/S2 over 1 s on level, flat ground at standstill and prints `θ_meas = asin(lat_h / r_med)` next to `lat_tilt`. It does not change the parameter.

### 7.14 `gnd` — ground classification and edge events (pure) `[PHASE 3]`

**D-70:** G1–G4 are not fitted. `gnd` classifies S2 only, with `h := r·sin θ_eff` (θ_eff = `lat_tilt` + φ) and `h0 := lat_h` as in REQ-LAT-07; the table below and the debounce are unchanged. Side states: right only, S2 `PATH` → `GND_FAR`, S2 not `PATH` (except `UNKNOWN`) → `GND_NOMINAL`; left is always `GND_UNKNOWN`. `GND_TOO_CLOSE` and therefore the sensor interlock (REQ-GND-02) cannot be derived from one footprint in the way of the table below; **D-84** replaces it: right side `PATH` → `GND_FAR`, `GRASS` → `GND_NOMINAL`, `EDGE_UP`/`DROP` → `GND_TOO_CLOSE` (interlock); left stays `GND_UNKNOWN` and is covered by an EKF cross-track limit `gnd_ey_max` in `msn` (|e_y| > limit on the current LINE/ARC while driving gives the same interlock reaction, `AUTO_RECOVER`). Edge events (REQ-GND-03) come from S2; their observation point is D-85.

**Per sensor, at every new result:**

1. Height corrected for tilt: `h = range · cos φ · cos ϑ`.
2. Spread `σ_h` = standard deviation of the last `gnd_sd_n` (5) heights.
3. Raw class:

| Class | Condition (first match wins) |
|---|---|
| `UNKNOWN` | `status ≠ 0` and not "signal fail at long range", or sensor stale |
| `DROP` | `h > gnd_h0 + gnd_d_drop` (default h0 = 0.12 m, d_drop = 0.03 m) |
| `GRASS` | `σ_h ≥ gnd_sd_grass` (0.008 m) or `signal < gnd_sig_grass` |
| `EDGE_UP` | `h < gnd_h0 − gnd_d_up` (0.02 m) and `σ_h < gnd_sd_grass` |
| `PATH` | otherwise |

4. Debounce: the published class changes only after `gnd_n_deb` (2) consecutive samples of the new raw class. The event timestamp is that of the **first** of those samples.

All thresholds are `[MEASURE]` (outdoor test, noon and afternoon). The classifier is table-driven so the thresholds can be tuned live (REQ-GND-01).

**Per side (inner, outer):**

| Inner | Outer | Side state |
|---|---|---|
| PATH | PATH | `GND_FAR` — boundary further out than the outer footprint |
| PATH | not PATH | `GND_NOMINAL` — boundary between the footprints |
| not PATH (except UNKNOWN) | any | `GND_TOO_CLOSE` → **interlock** |
| UNKNOWN | any | `GND_UNKNOWN` |

```c
void gnd_init(gnd_t *g);
void gnd_on_meas(gnd_t *g, uint8_t id, const vl_meas_t *m, float roll, float pitch);
void gnd_step(gnd_t *g, uint32_t now_us);              /* staleness, side states    */
gnd_side_t gnd_side(const gnd_t *g, uint8_t side);
bool gnd_interlock(const gnd_t *g);                    /* any side TOO_CLOSE        */
bool gnd_pop_edge_event(gnd_t *g, gnd_edge_ev_t *ev);  /* {sensor id, t_us, from, to} */
```

- REQ-GND-02 **Interlock.** `gnd_interlock()` true → `msn` brakes immediately (`R_BRAKE`) in every mode except `BENCH` with `gnd_interlock_bench = 0`. The interlock is never disabled in `AUTO`, including during evasion.
- REQ-GND-03 Every published transition between `PATH` and {`EDGE_UP`, `DROP`, `GRASS`} creates an edge event (both directions). `UNKNOWN` transitions create none.
- REQ-GND-04 A stale inner sensor in `AUTO` → controlled stop (`F_GND_STALE`). Without it the interlock is blind.

### 7.15 `lat` — lateral landmarks (pure) `[PHASE 5]`

**D-70, D-90:** S1 is not fitted; landmarks come from L1 only (on top, horizontal, perpendicular to the right, `u_s = (0, −1)` from `lm_x`, `lm_y`). The only landmarks are the waste bins (`LM_FACE`). The tilt handling below applied to S1/S2 as landmark sensors; with D-90 REQ-LAT-04 reduces to `r_lat = r·cos φ` and REQ-LAT-05 to `lat_r_max`. S2 samples are kept from `gnd` near landmark windows (`lat_gnd_mask`).

Consumes S1/S2 results, the encoder distance `s_enc`, the roll angle from `att` and the EKF pose history. Active only inside the along-track windows of landmarks that `map` lists for the current segment (§7.18).

**Face fit (`LM_FACE`).**
- Collect `(s_enc,i, r_i)` with `status = 0` and `lat_r_min ≤ r ≤ lat_r_max` (0.05–1.2 m) inside the window, where `r_i` is the **horizontal range** `r_lat` of REQ-LAT-04 (equal to the measured range when `lat_tilt` = 0).
- At the window end, or when `lat_n_max` (400) samples are collected: least-squares line `r = a + b·s`. Accept if N ≥ `lat_n_min` (50), span ≥ `lat_span_min` (1.0 m), residual RMS ≤ `lat_rms_max` (0.03 m), and the EKF heading changed by < 0.5° over the window.
- Heading relative to the face: left sensor `δ = asin(−b)`, right sensor `δ = asin(b)` (CCW positive). Measured heading `θ_m = ψ_face + δ`, variance `σ_δ² = 12·rms² / (N·span²)`, floored at `(lat_sig_face_min)²` (0.05°)².
- Range at the last sample: `r_end = a + b·s_end`, variance rms².
- Output: one `LAT_HEADING` and one `LAT_FACE_RANGE` measurement to the EKF queue (REQ-LAT-01).

**Post notch (`LM_POST`).**
- Background `r_bg` = median of the last 10 samples outside a notch. A notch starts when `r < r_bg − lat_notch_depth` (0.15 m) for 2 samples and ends when it rises again.
- Flank positions `s_in`, `s_out`; centre `s_c = (s_in + s_out)/2`; `r_min` = minimum range inside.
- Accept if the notch width in s is within [0.5, 2.0]·(post diameter + spot width at `r_min`).
- Output: `LAT_POINT` with the landmark id, `t_c` (time of the sample closest to `s_c`), and the body-frame offset `q = r_s + (r_min + r_post)·u_s` (REQ-LAT-02).

**Tilt handling and ground view (`lat_tilt` > 0, §7.13.4).**

- REQ-LAT-04 `lat_on_meas` converts every valid range to the horizontal range `r_lat = r·cos θ_eff` with the roll-compensated depression `θ_eff` (`θ − φ` for S1, `θ + φ` for S2, φ passed in as `roll_rad`). Face fit, notch detection and all outputs use `r_lat` and the horizontal unit view vector `u_s = (0, ±1)`; the EKF therefore needs no change.
- REQ-LAT-05 **Reach.** The tilted beam covers the ground only up to `D_far = lat_h / tan(θ − lat_beta)` (∞ if θ ≤ `lat_beta`); objects farther out are not seen. The effective `lat_r_max` is `min(lat_r_max, D_far)`. `lat_begin_segment` marks a landmark whose nominal horizontal distance from the sensor exceeds it as unusable (listed by the console `SEG`). A bench or table whose face does not reach the ground (open underside) is seen only by its legs at this sensor height and is not a valid `LM_FACE` for S1/S2.
- REQ-LAT-06 **Post notch with tilt.** The background `r_bg` is the ground range, so the notch threshold is `min(lat_notch_depth, 0.5·r_bg)`.
- REQ-LAT-07 **Ground class.** While `lat_tilt` > 0 and `lat_cls_en` = 1, the classifier of §7.14 is applied unchanged to every valid S1/S2 sample with `h := r·sin θ_eff` and `h0 := lat_h` (thresholds `gnd_d_up`, `gnd_d_drop`, `gnd_sd_grass`, `gnd_sd_n`, `gnd_n_deb` are shared). The expected slant range on flat path is `lat_h / sin θ_eff`. The class is published for capture set 3 and the console `VL` table only. It does **not** feed the interlock, the edge updates of the EKF or `msn` until test H9b has fixed the thresholds and a later revision of this document says so (REQ-GND-02 stays with G2/G3).

```c
void lat_init(lat_t *l);
void lat_begin_segment(lat_t *l, const seg_t *sg, const lm_t *lm, uint16_t n_lm);
void lat_on_meas(lat_t *l, uint8_t id, const vl_meas_t *m, float s_enc_m, float roll_rad);
bool lat_pop(lat_t *l, lat_out_t *out);   /* LAT_HEADING | LAT_FACE_RANGE | LAT_POINT */
uint8_t lat_ground_class(const lat_t *l, uint8_t id);  /* REQ-LAT-07; class codes of §7.14 */
```

- REQ-LAT-03 All landmark outputs are suppressed while `|y_off| > 0.1 m` (evasion active) or while the mission is not in `DRIVE`/`APPROACH`.

### 7.16 `fwd` — forward reflex and free space (pure)

**Reflex (REQ-FWD-01, `[PHASE 3]`).**
- Per forward sensor, the filtered range is the median of the last 3 valid samples. A sample is rejected as implausible if it differs from the previous one by more than `|v|·Δt + 0.3 m` (crosstalk from other vehicles' 940 nm emitters).
- Stopping distance:
  `d_stop = |v|·fwd_t_lat + v²/(2·fwd_a_brake) + fwd_margin` with defaults 0.1 s, 0.5 m/s², 0.15 m. At 0.3 m/s that gives 0.27 m.
- `REFLEX` is set when any filtered forward range < `d_stop` while moving forward. It clears only after both ranges are > `d_stop + 0.1 m` for 0.5 s.
- Speed governor: any filtered range < `fwd_slow_range` (1.0 m) → `v_limit = fwd_v_slow` (0.25 m/s).
- Range status "signal fail" (nothing in range) counts as free. Other invalid states count as unknown. Both forward sensors unknown or stale for > 0.2 s in `AUTO` → `F_FWD_STALE` (controlled stop).

**Free-space profile (REQ-FWD-02, `[PHASE 6]`).** Each forward sensor cycles its ROI centre through three zones (left, centre, right; ROI 8 columns × 16 rows). Per zone it keeps the newest range, ≤ 70 ms old for the reflex. Output: up to 6 obstacle points `(bearing, range)` in the body frame, used by `evd`. While the zones cycle, the reflex uses the minimum over all zones of a sensor.

```c
void  fwd_on_meas(fwd_t *f, uint8_t id, const vl_meas_t *m, uint8_t zone);
void  fwd_step(fwd_t *f, float v_mps, uint32_t now_us);
bool  fwd_reflex(const fwd_t *f);
float fwd_v_limit(const fwd_t *f);            /* +inf if no limit                   */
uint8_t fwd_obstacles(const fwd_t *f, fwd_pt_t *pts, uint8_t max);
```

### 7.17 `ekf` — state estimation (pure) `[PHASE 2]`

#### 7.17.1 State and conventions

`x = [x, y, θ, b_g, s]ᵀ`: position of the axle midpoint in the world frame (m), heading (rad, CCW from world x), bias of the projected yaw rate (rad/s), odometry scale (–, ≈ 1). The world frame is the course frame: origin and axes as defined by the course start pose (§7.18). Covariance `P` is 5 × 5 `float`, stored full and symmetrised after every operation (REQ-EKF-01).

```c
void ekf_init(ekf_t *e);                                    /* P0, x = course start  */
void ekf_reset_pose(ekf_t *e, float x, float y, float th);  /* keeps b_g, s          */
void ekf_predict(ekf_t *e, const ekf_odo_t *u);             /* §7.17.2               */
st_t ekf_update_zupt(ekf_t *e, float rate_mean_radps, float T_s);
st_t ekf_update_edge(ekf_t *e, const ekf_line_t *ln, float sx, float sy, const ekf_back_t *bk);
st_t ekf_update_face_range(ekf_t *e, const ekf_line_t *ln, float sx, float sy,
                           float ux, float uy, float r_m, float var, const ekf_back_t *bk);
st_t ekf_update_heading(ekf_t *e, float th_meas, float var);
st_t ekf_update_point(ekf_t *e, float lx, float ly, float qx, float qy, float var,
                      const ekf_back_t *bk);
void ekf_get(const ekf_t *e, ekf_out_t *out);   /* state, P, stats, flags            */
st_t ekf_pose_at(const ekf_t *e, uint32_t t_us, float *x, float *y, float *th);
```

`ekf_odo_t` holds `ds_l, ds_r` (m, after backlash), `dpsi` (rad, from `imu_yaw_integral_at`, or NAN without IMU), `dt` (s, from encoder timestamps, one step per `S_CTRL` period, nominally 20 ms, D-30), `t_us`, and `still` (standstill flag, §7.17.4; set by the drive layer only for HOLD/DISABLED, the encoder-stillness part is derived in `ekf_predict`, which also applies the ZUPT, D-61). `ekf_back_at()` returns the back-shift for a time up to 1.0 s back, `ST_RANGE` beyond that or the ring (D-62).

`ekf_back_t` is the *back-shift* for delayed measurements: `{dx, dy, dth}`, the estimated motion between the measurement time and now, taken from the EKF's own pose history (`ekf_pose_at`, ring of 64 entries at 50 Hz = 1.28 s). The back-shift contains **motion only**: the EKF keeps the running sum `corr` of all measurement corrections applied to `(x, y, θ)`, the ring stores `pose − corr`, and Δ = `(pose − corr)_now − entry` (D-39). Otherwise every correction applied after the measurement time would be undone for the delayed measurement. The measurement is then evaluated at the past pose `p − Δp`, `θ − Δθ`, and Δ is treated as exact (REQ-EKF-02). Measurements older than 1.0 s are discarded.

#### 7.17.2 Prediction

```
Δs_e = (ds_l + ds_r) / 2
Δθ   = still ? 0 : (dpsi − b_g·dt)                          (IMU mode)
Δθ   = still ? 0 : (ds_r − ds_l) / b                        (encoder mode, §7.17.7)
Δs   = still ? 0 : s·Δs_e
φ    = θ + Δθ/2 + odo_crab                                  (D-109)
x   += Δs·cos φ          y += Δs·sin φ          θ = wrap(θ + Δθ)          b_g, s unchanged
```

Jacobian `F` (IMU mode, `c = cos φ`, `n = sin φ`):

```
      ⎡ 1  0  −Δs·n   +½Δs·n·dt   Δs_e·c ⎤
      ⎢ 0  1  +Δs·c   −½Δs·c·dt   Δs_e·n ⎥
F  =  ⎢ 0  0    1        −dt        0    ⎥
      ⎢ 0  0    0         1         0    ⎥
      ⎣ 0  0    0         0         1    ⎦
```

While `still`, Δθ = 0 does not depend on `b_g`, so **`F(3,4)` = 0 while `still`** (and the fourth column of rows 1 and 2 is 0 anyway because Δs = 0). With −dt the heading variance would grow at standstill and every ZUPT would move the frozen heading (D-36).

`P ← F P Fᵀ + Q`, with Q built from (REQ-EKF-03):

| Source | Contribution |
|---|---|
| distance noise | `σ²_ds = ekf_kd·d·(slip ? ekf_slip_infl : 1)` with `d = slip ? (\|ds_l\| + \|ds_r\|)/2 : \|Δs_e\|` (D-45), mapped with `g = [s·c, s·n, 0, 0, 0]ᵀ`: `Q += g σ²_ds gᵀ` |
| gyro white noise | `Q_θθ += ekf_gyro_nd²·dt` (0 when `still`) |
| gyro scale-factor error | `Q_θθ += ekf_gyro_sf²·ekf_sf_corr·\|Δθ\|` (per radian turned, independent of the step rate, D-38) |
| bias random walk | `Q_bb += ekf_q_bg·dt` |
| scale random walk | `Q_ss += ekf_q_s·dt` |

Defaults: `ekf_kd` = 1.0·10⁻⁴ m, `ekf_slip_infl` = 100, `ekf_gyro_nd` = 1.0·10⁻⁴ rad/s/√Hz, `ekf_gyro_sf` = 0.003, `ekf_sf_corr` = 2π rad `[DECIDE]`, `ekf_q_bg` = 1.0·10⁻¹⁰ (rad/s)²/s, `ekf_q_s` = 1.0·10⁻⁹ /s. All `[MEASURE]`: Allan variance of the chosen IMU, repeated `D5000` runs, 10-turn spins.

**Slip detector (REQ-EKF-04).** In IMU mode: `r_slip = (ds_r − ds_l)/(b·dt) − (dpsi/dt − b_g)`. If `|r_slip| > ekf_slip_thr` (0.15 rad/s) for ≥ `ekf_slip_T` (0.04 s, i.e. n = ceil(`ekf_slip_T`/dt) = 2 consecutive steps at the 50 Hz step, D-43), `slip` = true for those steps and while it persists. Each slip episode is counted and logged. Verified in simulation: no false episode even at n = 1; the largest residual without slip is 0.055 rad/s. While `slip` is set, the distance noise uses the mean absolute wheel travel instead of |Δs_e|: `σ²_ds = ekf_kd·(|ds_l| + |ds_r|)/2·ekf_slip_infl`. Without slip the term is unchanged: `σ²_ds = ekf_kd·|Δs_e|`. Reason: in an in-place turn Δs_e ≈ 0, so an inflation of `ekf_kd·|Δs_e|` adds nothing although a slipping wheel makes the vehicle translate (D-45). When both wheels move in the same direction the two forms are equal.

#### 7.17.3 Measurement updates

Common procedure for every update (REQ-EKF-05):

1. Innovation `ν = z − h(x̂)` (angles through `wrap_pi`), `S = H P Hᵀ + R`.
2. Gate: `d² = νᵀ S⁻¹ ν`; reject if `d² > ekf_gate1` (9.0, scalar) or `> ekf_gate2` (9.21, 2-D). Return `ST_REJECT` and count it per type.
3. `K = P Hᵀ S⁻¹`; `x̂ += K ν`; `θ` wrapped.
4. Joseph form `P = (I − K H) P (I − K H)ᵀ + K R Kᵀ`, then `P = ½(P + Pᵀ)`.
5. Health: all elements finite, diagonal > 0, `P_xx, P_yy < 25 m²`, `P_θθ < 1 rad²`. Otherwise `F_EKF` (§11).
6. Accumulate the normalised innovation squared `d²` per type for consistency checks (§14).

2-D updates gate on the joint `d²`, then apply both rows sequentially. R is diagonal.

With `R(θ)` the 2-D rotation, `R'(θ) = dR/dθ`, a body vector `r = (r_x, r_y)`:
`R(θ) r = (c r_x − n r_y, n r_x + c r_y)` and `R'(θ) r = (−n r_x − c r_y, c r_x − n r_y)` with `c = cos θ`, `n = sin θ`.

| Update | `z`, `h(x)` | Non-zero `H` | `R` |
|---|---|---|---|
| **ZUPT** | `z` = mean of `dpsi/dt` over the standstill window of length T; `h = b_g` | `H_bg = 1` | `ekf_gyro_nd²/T + ekf_zupt_floor²` (floor 3.5·10⁻⁵ rad/s) |
| **Edge** | line `{n, d}`: `nᵀq = d`, n points into the path. Footprint `f = p + R(θ)r_s`; `h = nᵀf − d`; `z = 0` | `H_p = nᵀ`, `H_θ = nᵀR'(θ)r_s` | `ekf_sig_edge`² (0.02 m)² |
| **Face range** | sensor ray `f + r·R(θ)u_s`; `g = nᵀR(θ)u_s`, `D = d − nᵀf`; `h = D/g`; `z = r_meas` | `H_p = −nᵀ/g`, `H_θ = (−nᵀR'r_s·g − D·nᵀR'u_s)/g²` | from `lat` (rms²) |
| **Heading** | `h = θ`, `z = θ_m` | `H_θ = 1` | from `lat` (`σ_δ²`) |
| **Point (post)** | `h = p + R(θ)q`, `q` = body offset of the post centre; `z = (l_x, l_y)` surveyed | `H = [I₂ \| R'(θ)q \| 0 \| 0]` | `ekf_sig_post`² (0.03 m)² + survey σ² per axis |

- REQ-EKF-06 Face range is rejected without update if `|g| < 0.3` (ray too oblique).
- REQ-EKF-07 Edge and face updates use the boundary line of the **current** segment on the sensor's side (from `map`). They are skipped within `ekf_edge_skip` (0.25 m) of the segment start or end, and in the first 0.25 m after a TURN (casters still aligning).
- REQ-EKF-07a (D-85) S2 edge events (§7.14) are applied by `msn_aid_edges()` right after `ekf_predict` in `S_CTRL`: the footprint of the update is the body-frame point `(lat_x, −(lat_y + D_obs))` with `D_obs` = `gnd_edge_d`, or `lat_h / tan(lat_tilt)` (beam axis on the path, §7.13.4) if `gnd_edge_d` = 0; the boundary line is the right boundary of the current segment (`map_boundary`, side −1); σ is `ekf_sig_edge` (placeholder `[MEASURE]`, final value from H9b). Events are used in `AUTO` only, with the pose back-shifted to the event time.
- REQ-EKF-08 Landmark, face and heading updates are suppressed while `|y_off| > 0.1 m`. Edge updates remain active.

#### 7.17.4 Standstill and ZUPT

- REQ-EKF-09 `still` = no count change on either wheel for ≥ `ekf_still_s` (0.2 s) **and** the drive layer is in `HOLD`, `DISABLED` or `IDLE` (no motion commanded).
- The standstill time and the ZUPT window are accumulated in **integer microseconds** from the `t_us` differences, not as a float sum of `dt` (50 × 0.02f < 1.0f would shift the ZUPT by one step, D-41). `ekf_init` starts with the standstill time already at `ekf_still_s`, because the vehicle stands at start (D-37); `still` still requires the drive-layer condition.
- While `still`: Δθ = 0 and no θ noise is added (the vehicle cannot rotate). The ZUPT accumulator sums `dpsi` and `dt`. Every `ekf_zupt_T` (1.0 s) one ZUPT update is applied with the mean over that period, and the accumulator restarts. Leaving `still` discards a partial window shorter than 0.5 s.

#### 7.17.5 Initial covariance

`P₀ = diag((0.01 m)², (0.01 m)², (0.5°)², (0.5 °/s)², (0.005)²)`, all parameters. `INIT` is complete when `√P_bg < ekf_bg_conv` (0.02 °/s = 3.5·10⁻⁴ rad/s) and at least `msn_init_min_s` (3 s) of standstill have passed.

#### 7.17.6 Outputs

`ekf_out_t`: state, `P` diagonal, `P_xy`, the cross-track σ with respect to the current segment (`σ_⊥ = √(n_segᵀ P_pp n_seg)`), counters (accepted / rejected per type, slip episodes), mean NIS per type, and flags (`EKF_STILL`, `EKF_SLIP`, `EKF_DEGRADED`).

#### 7.17.7 Encoder-heading mode (`FEAT_IMU = 0`)

Δθ from the wheel difference with `b = odo_wheelbase`. `b_g` is frozen (its row and column of F are identity, no ZUPT). `Q_θθ += ekf_q_th_enc·|ds_r − ds_l|` with default 1·10⁻⁴ rad²/m. The slip detector is off. This mode lets path following and mission logic be developed before the IMU arrives (REQ-EKF-10).

### 7.18 `map` — course representation (pure)

#### 7.18.1 Data structures (`map.h`)

```c
typedef enum { SEG_LINE, SEG_ARC, SEG_TURN, SEG_WAYPOINT, SEG_PAUSE, SEG_FINISH } seg_type_t;
typedef enum { BND_NONE, BND_GRASS, BND_EDGING, BND_KERB_DROP, BND_STEP_DROP, BND_WALL } bnd_t;
enum { SEG_F_STOP_AT_END = 1, SEG_F_NO_EVADE = 2, SEG_F_RAMP = 4, SEG_F_NO_LANDMARKS = 8 };

typedef struct {
    seg_type_t type;
    union {
        struct { float x0, y0, x1, y1; }                          line;  /* m          */
        struct { float cx, cy, r, phi0, phi1; int8_t dir; }       arc;   /* dir +1 CCW */
        struct { float theta; }                                   turn;  /* absolute   */
        struct { uint8_t id; float hold_s; }                      wp;
        struct { float t_s; }                                     pause;
    } g;
    float    v_max;                 /* m/s, ≤ drv limit                              */
    float    w_left, w_right;       /* path line → boundary, m (corridor)            */
    bnd_t    bnd_left, bnd_right;
    int8_t   ref_side;              /* +1 left, −1 right, 0 none (edge tracked)      */
    uint8_t  flags;
    uint16_t lm_first, lm_count;    /* landmarks valid on this segment               */
} seg_t;

typedef enum { LM_FACE, LM_POST } lm_type_t;
typedef struct {
    lm_type_t type;
    int8_t    side;                 /* sensor side that sees it: +1 S1, −1 S2        */
    float     s_from, s_to;         /* along-segment window, m                       */
    float     px, py;               /* post centre, or a point on the face           */
    float     tx, ty;               /* face direction, unit (travel direction)       */
    float     r_post;               /* post radius, m                                */
    float     sigma;                /* survey σ, m                                   */
} lm_t;

typedef struct {
    const char *name; const char *gen_hash;
    float start_x, start_y, start_theta;
    const seg_t *seg; uint16_t n_seg;
    const lm_t  *lm;  uint16_t n_lm;
} course_t;

const course_t *map_course(void);
st_t map_validate(const course_t *c);                         /* §7.18.4 */
void map_seg_frame(const seg_t *sg, float x, float y, float th,
                   map_frame_t *out);   /* s, L, e_y, e_psi, kappa, t̂, n̂ for LINE/ARC */
st_t map_boundary(const seg_t *sg, int8_t side, ekf_line_t *out);  /* edge line, n into path */
```

#### 7.18.2 Geometry

- **LINE** from `p₀` to `p₁`: `t̂ = (p₁ − p₀)/L`, left normal `n̂ = (−t_y, t_x)`. `s = (p − p₀)·t̂`, `e_y = (p − p₀)·n̂` (left positive), `ψ_path = atan2(t_y, t_x)`, `e_ψ = wrap(θ − ψ_path)`, κ = 0.
- **ARC** (dir = +1 CCW, −1 CW), centre c, radius R: `ρ = |p − c|`, `φ = atan2(p − c)`; `ψ_path = φ + dir·π/2`; `e_y = dir·(R − ρ)`; `κ = dir/R`; `s = R·dir·wrap(φ − φ₀)` (unwrapped across ±π by tracking).
- **Boundary lines** for LINE: left boundary through `p₀ + w_left·n̂` with inward normal `−n̂`; right boundary through `p₀ − w_right·n̂` with inward normal `+n̂`; `d = nᵀ·(point)`. ARC boundaries are not used for edge updates in v1 (REQ-MAP-01).

#### 7.18.3 Path placement rule

When a segment has `ref_side ≠ 0`, the generator places the path line at the derived distance ½(`gnd_y_in` + `gnd_y_out`) = 0.20 m from that boundary (the generator reads both values from the YAML `geometry` block, which must match the parameters; `map_validate` prints a warning if they differ), so the nominal ground state is `GND_NOMINAL` (boundary between inner and outer footprint). The other side's corridor width follows from the survey. REQ-MAP-02.

#### 7.18.4 Validation (`map_validate`, at boot)

REQ-MAP-03, all of:
- consecutive geometric segments connect within 1 mm, and a `TURN` sits between two LINEs whose headings differ by the turn angle within 0.1°;
- every `WAYPOINT` and `TURN` is preceded by a segment with `STOP_AT_END`;
- the last segment is `FINISH`, preceded by a segment ending at the start point within 1 mm;
- `0 < v_max ≤ drv_v_max`; `w_left, w_right ≥ 0.25 m`; landmark windows lie within their segment.

A failed validation makes `AUTO` unavailable and prints the first violated rule.

#### 7.18.5 Course generator (`tools/course_gen.py`)

Input YAML, output `Core/Src/course_<name>.c`. The C file is generated, never edited by hand (REQ-MAP-04). Schema:

```yaml
name: rect10
start: {x: 0.0, y: 0.0, theta_deg: 0.0}
defaults: {v_max: 0.30, w_left: 0.60, w_right: 0.60,
           bnd_left: none, bnd_right: none, ref_side: none}
legs:                                   # executed in order
  - line:     {to: [10.0, 0.0]}
  - waypoint: {id: 1, hold_s: 10.5}
  - turn:     {to_deg: 90}
  - line:     {to: [10.0, 10.0], ref_side: right, bnd_right: grass, w_right: 0.20}
  - waypoint: {id: 2, hold_s: 10.5}
  # …
  - finish:   {}
landmarks:
  - {type: face, leg: 4, side: left, from: 2.0, to: 5.0, p: [9.2, 3.0], dir_deg: 90, sigma: 0.02}
  - {type: post, leg: 4, side: right, from: 6.0, to: 8.0, p: [10.6, 7.1], r: 0.05, sigma: 0.03}
```

The generator computes segment geometry, sets `STOP_AT_END` automatically before `waypoint`, `turn` and `finish`, applies the placement rule, runs the same validation as `map_validate`, and writes the git hash of the YAML into `gen_hash`. A line may instead give `len` (along the current heading) and a turn `by_deg` (relative, + CCW), the form a tape survey delivers. `tools/course_gen.py --selftest` regenerates `course_rect10.c` from `tools/course_rect10.yaml` and fails if the committed file differs. `course_jardin.c` is generated from the tape survey (D-94) and is the course `map_course()` returns on the vehicle; the host tests build with `-DMAP_COURSE=course_rect10`.

### 7.19 `nav` — guidance (pure) `[PHASE 3]`

```c
void nav_init(nav_t *n);
void nav_begin_segment(nav_t *n, const seg_t *sg, const ekf_out_t *est, float s_enc);
nav_cmd_t nav_follow(nav_t *n, const ekf_out_t *est, float v_limit, float y_off, float dt);
nav_cmd_t nav_turn(nav_t *n, const ekf_out_t *est, float w_meas, float dt);
nav_cmd_t nav_final(nav_t *n, const ekf_out_t *est, float s_enc);
const nav_dbg_t *nav_debug(const nav_t *n);   /* s, L, e_y, e_psi, v_ref, w_ref        */
```

`nav_cmd_t` is one of `{VEL(v, ω), MOVE_FROM(D, v0), STOP, NONE}` plus `done`, `aligned`, `s_rem`.

**Line and arc following (REQ-NAV-01).**

```
speed:   v_ref = min( v_max_seg, v_limit,
                      √(v_end² + 2·nav_a_dec·max(L − s, 0)),
                      v_prev + nav_a_acc·dt )
         v_end = 0 if STOP_AT_END, else v_max of the next segment
gains:   k_ψ = 2·ζ·ω_n          k_y = ω_n² / max(|v_ref|, nav_v_min)
turn:    ω = κ·v_ref − k_ψ·e_ψ − k_y·(e_y − y_off)   (e_ψ from the course θ̂ + odo_crab, D-109)
limits:  |ω| ≤ nav_w_max;  drv applies the wheel-speed limit (REQ-DRV-03)
```

Defaults: ω_n = 1.5 rad/s, ζ = 0.7, `nav_v_min` = 0.05 m/s, `nav_a_acc` = 0.3 m/s², `nav_a_dec` = 0.3 m/s², `nav_w_max` = 1.0 rad/s. ω_n stays a factor ≥ 4 below the speed-loop crossover (6.8 rad/s), so the cascade separates (technical reference §6.6). The wheel position loop (2 /s) does not limit the path bandwidth: the reference speed is fed forward, and the position loop only trims the integral of the speed error. `t_nav_line` and the SIL run verify the damping with the real cascade in the loop.

**Final stop (REQ-NAV-02).** With `STOP_AT_END`: when `L − s ≤ nav_final_dist` (0.30 m), `|e_y| < 0.05 m` and `|e_ψ| < 3°`, `nav_follow` returns `MOVE_FROM(D = L − s, v0 = current v_ref)` once. The distance target is now frozen in the **encoder** frame. EKF corrections that arrive during the last 0.30 m no longer move the stop point, so the stop is jump-free and never reverses (REQ-DRV-01). This needs the profile variant `prof_plan_v0(p, D, v0, v_nom, a_acc, a_dec)`: start at v0 ≥ 0, optional cruise, stop at D. If `v0²/(2·a_dec) > D`, it raises `a_dec` up to `drv_a_stop` and otherwise stops as early as possible. The residual `L − s` from the EKF after `DRV_EV_DONE` is reported as the waypoint miss estimate. If the alignment condition is not met at 0.30 m, follow continues and the final stop starts as soon as it is met, or at `L − s ≤ 0.10 m` regardless.

**Turn (REQ-NAV-03).** Target heading `θ_t` absolute (from the TURN segment). At the start: `Δ = wrap(θ_t − θ̂)`, angle profile `prof_plan(Δ, nav_turn_w, nav_turn_ta, nav_turn_ta)` (0.8 rad/s, 0.4 s). Each tick:
`ω = θ̇_prof + nav_turn_k·wrap(θ₀ + θ_prof − θ̂)` (k = 2.0 /s), `v = 0`.
Done when `|wrap(θ_t − θ̂)| < nav_turn_tol` (0.2°) and `|ω_gyro| < 0.02 rad/s` for 0.2 s, or 2 s after the profile ended (`done` with the residual reported). Inside 0.5° no reversal is commanded: the residual is accepted rather than paying gearbox backlash. Without IMU: `MOVE`-type `drv_turn_enc(Δ)`.

### 7.20 `evd` — 1-D evasion (pure) `[PHASE 6]`

```c
void evd_init(evd_t *v);
evd_state_t evd_plan(evd_t *v, const fwd_pt_t *pts, uint8_t n, const ekf_out_t *est,
                     const seg_t *sg, const map_frame_t *fr);
float evd_step(evd_t *v, const map_frame_t *fr, gnd_side_t left, gnd_side_t right,
               float dt);                                 /* returns y_off, m         */
bool  evd_active(const evd_t *v);
```

**Plan (REQ-EVD-01).**
1. Transform obstacle points to the path frame `(s_o, y_o)` using the EKF pose.
2. Obstacle band: `[min y_o − m, max y_o + m]` with `m = veh_w/2 + evd_margin` (0.175 + 0.10 m), extended by `evd_obs_extra` (0.10 m) on each side because the sensor sees only the near face.
3. Corridor: `[−w_right + veh_w/2 + evd_edge_margin, +w_left − veh_w/2 − evd_edge_margin]` (`evd_edge_margin` 0.05 m).
4. Free set = corridor minus band (0, 1 or 2 intervals). `y_cmd` = the free value closest to 0. No free value → `EVD_BLOCKED`.
5. `s_clear = max s_o + evd_obs_depth (0.5 m) + veh_rear (0.20 m) + evd_margin`.

**Execution (REQ-EVD-02).** `y_off` follows `y_cmd` with a trapezoidal lateral profile: outward 0.15 m/s and 0.3 m/s², return 0.08 m/s. When `s > s_clear`, `y_cmd = 0`. There is no separate return manoeuvre: the same rule with a free nominal offset brings the vehicle back. If, while moving towards a side, that side's ground state becomes `GND_NOMINAL` or worse (outer footprint on the boundary), `y_off` is frozen at its current value: **the search ends at the measured edge, not the estimated one.** If the frozen offset does not clear the band, return `EVD_BLOCKED`.

- REQ-EVD-03 No evasion on segments flagged `NO_EVADE` or within `evd_wp_guard` (1.5 m) of a waypoint. Waypoint accuracy beats rerouting there.
- REQ-EVD-04 `evd_active()` is true while `|y_off| > 0.01 m` or `s < s_clear`.

### 7.21 `msn` — modes and mission state machine (pure)

#### 7.21.1 Interface

```c
void msn_init(msn_t *m);
void msn_request(msn_t *m, msn_req_t req);       /* from con/proto/B1: IDLE, BENCH,
                                                    MANUAL, AUTO, STOP, CLEAR       */
void msn_manual(msn_t *m, float v, float w, uint32_t t_rx_ms);  /* DRIVE frame      */
void msn_step(msn_t *m, const msn_in_t *in, msn_out_t *out);    /* S_CTRL           */
msn_mode_t  msn_mode(const msn_t *m);
msn_state_t msn_state(const msn_t *m);
```

`msn_in_t` bundles everything the decision needs, copied once per tick: EKF output, `gnd` side states and interlock, `fwd` reflex and speed limit, `evd` status, `drv` status and events, battery, fault reaction, sensor health, `s_enc`, time. `msn_out_t` is the motion command for `drv` (via `nav` where applicable), `y_off`, the current segment index and the events to log. The state machine is a transition table, not nested `if` cascades (REQ-MSN-01). Every state has entry, cycle and exit actions.

#### 7.21.2 Mode transitions

| From | Request / condition | To | Action |
|---|---|---|---|
| any | `STOP` | (same mode) | `drv_stop()`; in AUTO → `AUTO_STOPPED` (§7.21.3) |
| any | fault reaction ≥ `R_STOP` | `FAULT` | `drv_stop()` or `drv_brake()` per reaction, then `drv_disable()` |
| `IDLE` | `BENCH` (any console motion command) | `BENCH` | `drv_hold()` |
| `IDLE` | `MANUAL` | `MANUAL` | `drv_hold()` |
| `IDLE` | `AUTO` (B1, `RUN`, `MODE AUTO`) and **start conditions** | `AUTO` (`AUTO_INIT`) | reset EKF pose to course start |
| `BENCH`/`MANUAL`/`AUTO` | `IDLE` | `IDLE` | `drv_stop()` then `drv_disable()` |
| `FAULT` | `CLEAR` and no active fault with reaction ≥ `R_STOP` | `IDLE` | — |

**AUTO start conditions (REQ-MSN-02):** course valid; no active fault; battery present and above `bat_warn_v` (or `msn_allow_bench_supply` = 1); IMU alive (if `FEAT_IMU`); G1–G4, F1, F2 fresh (if `FEAT_VL`, unless `msn_allow_nosensors` = 1); vehicle stationary. A refused start prints and logs the first unmet condition.

**MANUAL (REQ-MSN-03).** A `DRIVE(v, ω)` frame or console `M` sets the command, clamped to `msn_man_v_max` (0.40 m/s) and `msn_man_w_max` (1.5 rad/s), and `drv_vel()` runs with it. No valid command for `msn_man_timeout` (0.5 s) → `drv_stop()` and event `EV_MAN_TIMEOUT`. The next valid command resumes. The reflex blocks only forward motion (v > 0 → 0); turning and reversing remain possible. The ground interlock brakes and allows only commands that move away (v ≤ 0 or ω away from the tripped side).

#### 7.21.3 AUTO states

| State | Entry | Cycle | Exits (first match wins) |
|---|---|---|---|
| `AUTO_INIT` | `drv_hold()`; start timer | wait (ZUPT runs in the EKF) | converged (§7.17.5) → `AUTO_SEG`; `t > msn_init_max_s` (30 s) → `FAULT(F_INIT)` |
| `AUTO_SEG` | `nav_begin_segment()`; dispatch on segment type | — | LINE/ARC → `AUTO_DRIVE`; TURN → `AUTO_PRETURN`; WAYPOINT → `AUTO_HOLD`; PAUSE → `AUTO_PAUSE`; FINISH → `AUTO_FINISHED` |
| `AUTO_DRIVE` | — | `nav_follow()` with `v_limit = min(fwd, degraded)`, `y_off` from `evd` | interlock → `AUTO_RECOVER`; reflex → `AUTO_OBST_STOP`; `MOVE_FROM` issued → `AUTO_FINAL`; segment end without stop → next segment (`AUTO_SEG`) |
| `AUTO_FINAL` | `drv_move_from(D, v0)` | monitor | `DRV_EV_DONE`/`TIMEOUT` → next segment; reflex → `AUTO_OBST_STOP` (on resume, re-plan the final with the new remaining distance); interlock → `AUTO_RECOVER` |
| `AUTO_PRETURN` | `drv_hold()` | wait for EKF `still` + `msn_preturn_s` (1.0 s), so a ZUPT precedes every turn | done → `AUTO_TURN` |
| `AUTO_TURN` | — | `nav_turn()` | `done` → next segment; interlock → `AUTO_RECOVER` |
| `AUTO_HOLD` | `drv_hold()`; event `EV_WP_ARRIVED(id, x̂, ŷ, σ)` | start the hold timer when EKF `still` is first true | `t_hold ≥ hold_s` (10.5 s) → event `EV_WP_DONE` → next segment |
| `AUTO_PAUSE` | `drv_hold()` | timer | elapsed → next segment |
| `AUTO_OBST_STOP` | `drv_brake()`; event | wait for standstill | still → `AUTO_OBST_WAIT` |
| `AUTO_OBST_WAIT` | timer | `evd_plan()` each tick | reflex clear for 0.5 s → back to the interrupted state (`DRIVE`/`FINAL`); `t ≥ msn_obst_wait_s` (3 s) and plan ≠ BLOCKED and segment allows evasion → `AUTO_EVADE`; otherwise keep waiting (event every 10 s) |
| `AUTO_EVADE` | — | as `AUTO_DRIVE`, with `y_off` from `evd_step()` and `v_limit = fwd_v_slow` | reflex → `AUTO_OBST_STOP`; interlock → `AUTO_RECOVER`; `evd_active()` false → `AUTO_DRIVE` |
| `AUTO_RECOVER` | `drv_brake()`; count++ | 1. wait still; 2. `drv_move(−msn_rec_back_m)` (0.10 m); 3. set lateral bias `msn_rec_bias_m` (0.05 m) away from the tripped side for the next 2 m, then faded over 2 m (D-101) | done → back to `AUTO_DRIVE`; interlock persists after backing → `FAULT(F_GND_INTERLOCK)`; count > 3 on one segment → `FAULT(F_GND_INTERLOCK)` |
| `AUTO_STOPPED` | `drv_stop()` | wait | `AUTO` request → resume the interrupted state; `IDLE` → `IDLE` |
| `AUTO_FINISHED` | `drv_hold()`; event `EV_FINISHED(total time)` | — | after 2 s → mode `IDLE` |

- REQ-MSN-04 **Degraded flag.** If no edge, face or landmark update was accepted for `msn_noref_dist` (30 m) **and** the EKF cross-track σ exceeds `msn_sig_lat_max` (0.30 m), the speed limit drops to `msn_v_degraded` (0.20 m/s) until the next accepted reference. No state change.
- REQ-MSN-05 **Safety precedence** in every AUTO state, checked before the state's own logic: fault reaction → ground interlock → reflex → state logic.
- REQ-MSN-06 Every state change emits `EV_STATE(old, new)`.

### 7.22 `com_uart` — serial ports

```c
typedef enum { COM_USB = 0, COM_RADIO = 1 } com_port_t;
void   com_uart_init(UART_HandleTypeDef *h2, UART_HandleTypeDef *h1);
void   com_uart_poll(void);                         /* S_FAST: move RX bytes to parsers */
size_t com_write(com_port_t p, const uint8_t *d, size_t n);   /* non-blocking, drops   */
bool   com_tx_idle(com_port_t p);
com_stats_t com_stats(com_port_t p);                /* rx bytes, overruns, drops, errors */
```

| ID | Requirement |
|---|---|
| REQ-COM-02 | **TX double buffer.** Each port has two TX buffers. Writes go into the *filling* buffer; when the hardware is idle, the buffers swap and the full one is transmitted (`HAL_UART_Transmit_IT` on USART2, `_DMA` on USART1). The buffer being transmitted is never written. Reason: HAL sets `gState = READY` when the last byte reaches the data register, one character time *before* it leaves the shift register (reproduced on the bench). |
| REQ-COM-03 | `com_write` never blocks. If the filling buffer cannot take all bytes, the write is dropped **whole** (no partial frames) and counted. |
| REQ-COM-04 | **RX USART2**: 1-byte `HAL_UART_Receive_IT`, re-armed in `HAL_UART_RxCpltCallback`, into a 256-byte SPSC ring. **RX USART1** `[PHASE 4]`: DMA circular into 256 B, IDLE-line interrupt; `com_uart_poll` reads up to the DMA write index (NDTR). |
| REQ-COM-05 | `HAL_UART_ErrorCallback` (overrun, framing, noise) clears the error, re-arms reception, and counts the error. Reception must never stay disarmed (a known failure of the first HC-12 version). |
| REQ-COM-06 | Each port has a protocol mode `TEXT` or `BINARY` (§8.1). The mode decides which parser the received bytes go to. |

### 7.23 `con` — text console

Line-based, terminated by CR or LF, max 48 characters. Echo `> <line>` before execution, so a corrupted radio command is visible. Command reference in §9.

- REQ-CON-01 The console runs in the main loop (`con_poll`), never in an ISR. Long outputs (`k`, `L`, help) are emitted in chunks of ≤ 200 bytes per main-loop pass, so TX buffers never overflow.
- REQ-CON-02 Each port has its own line buffer. The current firmware shares one buffer between both ports, which garbles concurrent input.
- REQ-CON-03 Every received byte on a port counts as a sign of life for the open-loop dead-man on that port (2 s, as today).
- REQ-CON-04 Unknown commands answer `ERR unknown, ? for help`; range errors answer `ERR range <min>..<max>`; mode errors `ERR state <mode>`.

### 7.24 `proto` — binary protocol codec (pure) `[PHASE 4]`

Encoder/decoder for §8: COBS framing, CRC-16, header, message structs with explicit little-endian serialisation (no `memcpy` of structs; padding and endianness are explicit, REQ-PRO-01).

```c
size_t proto_encode(uint8_t type, uint8_t seq, const uint8_t *payload, size_t n,
                    uint8_t *out, size_t out_max);         /* returns frame length   */
void   proto_rx_byte(proto_rx_t *rx, uint8_t b);           /* feeds the decoder      */
bool   proto_rx_frame(proto_rx_t *rx, proto_frame_t *f);   /* complete, CRC-checked  */
uint16_t crc16_ccitt(const uint8_t *d, size_t n);          /* CCITT-FALSE            */
/* one pack/unpack function per message in §8.4 */
```

### 7.25 `tlm` — telemetry, events, capture

- `tlm_fast()` / `tlm_slow()` assemble the frames of §8.4 from the published module outputs and send them on every port in `BINARY` mode.
- In `TEXT` mode with auto-print on (`a`), every 250 ms a human-readable status line goes to that port (current behaviour, extended by mode, state and pose).
- **Events** (REQ-TLM-03, D-34). Every port has its own event queue of fixed depth 16 (static, REQ-COD-01). `sys_event` appends to each queue. **Drop policy: when a queue is full the new event is dropped, the oldest entries are kept** (the start of a burst survives), and the drop is counted in `ev_drop` (all queues together, saturating at 255, reported in `TELEM_SLOW`, §8.4). On a port without timing rules (USB) the queue is drained at once, as `EVENT` frames in binary mode. On the radio port in binary mode it is drained only inside the vehicle window of §8.3, after the telemetry and only as far as the frames still fit. On a text port the event is printed as a line. The 64-entry event log (`EV`, REQ-FLT-04) remains the complete record.
- **Capture** (`FEAT_CAPTURE`, REQ-TLM-01). A static buffer of 48 KB. `CAPTURE(set, decim, duration)` starts recording one of the record sets below at the slot rate divided by `decim`. Recording stops when the buffer is full or the duration has passed. `CAP_GET` streams the buffer as `CAP_DATA` frames (index of the first record, up to `n_max` records per frame: 3 for the 24-byte sets, 5 for the 16-byte set; REQ-TLM-02 below). Capture continues across mode changes and stops on `FAULT`, so the run-up to a fault is preserved. With `FEAT_CAPTURE = 0`, `CAPTURE` and `CAP_GET` are answered with `ACK` (`ST_NODEV`) and do nothing else.

| Set | Rate | Record (little-endian, packed) | Size |
|---|---|---|---|
| 0 `WHEEL` | `S_CTRL` (50 Hz) | `u32 t_us; i16 v_ref_L, v_L, v_ref_R, v_R [mm/s]; i16 e_x_L, e_x_R [0.1 mm]; i16 duty_L, duty_R [1e-4]; i16 integ_L, integ_R [1e-4]` | 24 B → 2048 rec = 41 s |
| 1 `EST` | `S_CTRL` (50 Hz, after the EKF step, D-30) | `u32 t_us; i32 x, y [0.1 mm]; i16 th [1e-4 rad]; i16 bg [1e-5 rad/s] (D-80); i16 ds_L, ds_R [µm]; i16 dpsi [1e-5 rad]; u8 flags; u8 reserved` | 24 B → 2048 rec = 41 s |
| 2 `NAV` | `S_CTRL` | `u32 t_us; i16 s [cm]; i16 e_y [0.1 mm]; i16 e_psi [1e-4 rad]; i16 v_ref [mm/s]; i16 w_ref [mrad/s]; i16 y_off [mm]; u8 seg, state; u16 gnd (4 × 4-bit class; D-89: nibble 0 = S2); u8 reserved[4]` | 24 B |
| 3 `VL` | per new result | `u32 t_us; u8 id, status; u16 range [mm]; u16 signal [1/8 kcps]; u16 ambient [1/8 kcps] (D-89); i16 h [0.1 mm]; u8 class; u8 pad` | 16 B → 3072 rec |

For S1/S2 with `lat_tilt` > 0, `h` of set 3 holds `r·sin θ_eff` (the quantity the classifier of REQ-LAT-07 uses) and `range` the raw slant range.

**Capture download** (REQ-TLM-02, D-33):

- **Packing.** A `CAP_DATA` payload is `4 + n·size` bytes and never exceeds the 96 bytes of §8.2, so `n ≤ n_max = floor((96 − 4) / size)`: 3 records for sets 0–2 (24 B, payload 76 B), 5 records for set 3 (16 B, payload 84 B). `index` is the buffer index of the first record in the frame; `set` is the recorded set and gives the record size. The receiver places the records by `index` and `n`. A frame whose `index` differs from the previous `index + n` reveals a lost frame.
- **`CAP_GET(from, count)`.** With `N` records in the buffer when the command arrives, `first = min(from, N)` and `c = min(count, N − first)`. The vehicle replies `ACK` (`ST_OK`), then `ceil(c / n_max)` `CAP_DATA` frames with the records `first … first + c − 1` in ascending order (every frame holds `n_max` records, except the last, which holds the rest), then one end frame with `n = 0` and `index = first + c`. A range past the end is clipped and is not an error; `from ≥ N` or `count = 0` gives only the end frame. The PC fetches a lost frame again with a `CAP_GET` for the missing range. A new `CAP_GET` or `CAPTURE` ends a stream that is still running, without an end frame.
- **USB only.** On the wire a frame is payload + 7 bytes (§8.3). A full `CAP_DATA` frame is 83 bytes ≈ 86.5 ms (24 B sets) or 91 bytes ≈ 94.8 ms (16 B set) at 9600 Bd, more than the 55 ms vehicle window. Even one 24 B record per frame (35 bytes ≈ 36.5 ms) does not fit together with `TELEM_FAST` (40.6 ms). `CAP_DATA` is therefore never sent on the radio port. `CAP_GET` received on the radio port, or in `AUTO`, is answered with `ACK` (`ST_STATE`) and no `CAP_DATA`. At 19200 Bd (D-35) a full frame (83 B ≈ 43.2 ms) still does not fit beside `TELEM_FAST` (20.3 ms) in 55 ms, so the rule is unchanged.

### 7.26 `app` — composition

`app.c` owns all contexts, implements `app_init()` (§5.8), `app_loop()` (§5.4) and the slot functions, and contains the only code that moves data between modules (REQ-APP-01). It is the only place where hardware modules and pure modules meet. `main.c` contains exactly four user hooks (§16.2).

### 7.27 Calibration firmware coexistence

Phase 1 does not depend on the calibration firmware (D-31, `PHASE1_CALIBRATION.md`). `calib.c`/`calib.h` exist in the repository (D-47); REQ-CAL-01 … 03 apply to `APP_CALIB = 1`. Command set and procedure: `CALIB_README.md`.

- REQ-CAL-01 `APP_CALIB = 1` compiles `calib.c` (D-27, D-47; changes to it go through review like any other file) and calls `Calib_Init`/`Calib_Loop` from the same hook position as today. `app.c` is not initialised in this build.
- REQ-CAL-02 Because the `.ioc` now runs TIM6 at 1 kHz, `main.c` (USER CODE 2, `APP_CALIB` branch) writes `htim6.Instance->ARR = 19999` before `Calib_Init`. That gives 50 Hz, the rate the calibration firmware was verified at. Its timing (step cadence, holds, latency) is counted in TIM6 ticks, not with the DWT.
- REQ-CAL-03 Results of the calibration (`P` lines or `calib_result.h` from `calib_host.py eval`) map onto parameters as listed in Appendix 19.2, so they can be entered with `P` commands or pasted as defaults.

---

## 8. Binary protocol `[PHASE 4]`

The protocol is the contract between the firmware and the ground station. Both transports (USB VCP on USART2, radio on USART1) carry the same frames. The radio module is a transparent byte pipe, so the protocol does not change if the HC-12 is replaced (D-2 of the technical reference).

### 8.1 Port modes

| Port | Default mode | Switch to binary | Switch to text |
|---|---|---|---|
| USART2 (USB) | `TEXT` | console command `BIN` | frame `MODE_TEXT`, or the ASCII line `#TEXT` followed by CR/LF |
| USART1 (radio) | `com1_mode`: default `TEXT` until H11b has passed, then `BINARY` (D-93) | as above | as above |

The binary receiver additionally scans the raw byte stream for the literal `#TEXT` + CR/LF, so an operator can always get the text console back (REQ-PRO-02).

### 8.2 Frame format

```
on the wire:   COBS( vid | type | seq | payload[0..96] | crc_lo | crc_hi )  0x00
```

| Field | Size | Meaning |
|---|---|---|
| `vid` | 1 | vehicle ID (`com_vid`, default 0x42). Frames with another ID are dropped, except `STOP` with `vid` 0xFF (broadcast emergency stop) |
| `type` | 1 | message type (§8.4) |
| `seq` | 1 | sender's frame counter, wraps at 255; used for loss statistics and duplicate suppression |
| `payload` | 0–96 | message-specific, little-endian, packed, no padding |
| `crc` | 2 | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0) over `vid … payload`, little-endian. Check value: `"123456789"` → 0x29B1 |

COBS (Consistent Overhead Byte Stuffing) removes all zero bytes, so 0x00 delimits frames unambiguously. Maximum frame: 101 bytes before encoding, ≤ 103 after, plus the delimiter. The decoder drops frames that exceed this length, fail COBS decoding, or fail the CRC, and counts each case (REQ-PRO-03). Floats are IEEE-754 binary32, little-endian. All other quantities are scaled integers with the units given below.

### 8.3 Radio timing (half-duplex)

The HC-12 cannot receive while it transmits. The **vehicle is timing master** (REQ-PRO-04):

```
 t = 0 ms            ≤ 55 ms                          100 ms
 |── vehicle TX ─────|── PC may send one frame ──────|── next period
   [ACK] [TELEM] [EVENTs]   start ≥ 5 ms after the delimiter it received; ≤ 30 ms airtime
```

- Period `tlm_period_ms` = 100 ms. In each period the vehicle transmits, in this priority (REQ-PRO-04, D-34): (1) the pending `ACK`/`PARAM_VAL` (the reply to the one uplink command of the previous period), (2) `TELEM_FAST` (`TELEM_SLOW` in every 10th period), (3) as many pending `EVENT`s of the radio queue (§7.25) as still fit under `tlm_air_max_ms` = 55 ms, oldest first. Events that do not fit wait for the next period. **Telemetry is never skipped or delayed for an event.** The 55 ms limit is a budget for the optional frames (events); replies and telemetry are always sent.
- The PC sends only after it has received a vehicle frame in the current period, at most one command frame per period, ≤ 30 ms airtime (≈ 28 bytes at 9600 Bd, ≈ 57 bytes at 19200 Bd).
- **Airtime at 9600 Bd.** One byte (10 bits) takes 1.0417 ms. On the wire a frame is payload + 7 bytes (header 3 + CRC 2 + 1 COBS byte + delimiter): `TELEM_FAST` 39 bytes ≈ 40.6 ms, `TELEM_SLOW` (35 B payload, with `ev_drop`) 42 bytes ≈ 43.8 ms, `ACK` 10 bytes ≈ 10.4 ms, `PARAM_VAL` 14 bytes ≈ 14.6 ms, `EVENT` 17 bytes ≈ 17.7 ms, `HELLO` 33 bytes ≈ 34.4 ms; uplink `DRIVE` 12 bytes ≈ 12.5 ms, `PARAM_SET` 13 bytes ≈ 13.5 ms.
- **Airtime at 19200 Bd (planned, D-35).** One byte takes 0.5208 ms: `TELEM_FAST` ≈ 20.3 ms, `TELEM_SLOW` ≈ 21.9 ms, `ACK` ≈ 5.2 ms, `PARAM_VAL` ≈ 7.3 ms, `EVENT` ≈ 8.9 ms, `HELLO` ≈ 17.2 ms; uplink `DRIVE` ≈ 6.3 ms, `PARAM_SET` ≈ 6.8 ms. Timing parameters that could then shrink, **without changing their defaults** (they are parameters): `tlm_air_max_ms` (a shorter vehicle window leaves the PC more time) and `tlm_period_ms` (telemetry above 10 Hz). The 5 ms guard is the HC-12 turnaround and does not depend on the baud rate.
- **Window check with the 35-byte `TELEM_SLOW`.** 9600 Bd: `ACK` + `TELEM_FAST` = 10.4 + 40.6 = 51.0 ms and `ACK` + `TELEM_SLOW` = 10.4 + 43.8 = 54.2 ms fit in 55 ms (margin 0.8 ms). `PARAM_VAL` + `TELEM_FAST` = 14.6 + 40.6 = 55.2 ms and `PARAM_VAL` + `TELEM_SLOW` = 14.6 + 43.8 = 58.3 ms do **not**. Decision (D-34): the reply first, then the telemetry, both always sent; the period then runs over 55 ms by up to 3.3 ms, which is harmless because the PC window only has to start 5 ms after the vehicle's last frame and last ≤ 30 ms: 58.3 + 5 + 30 = 93.3 ms < 100 ms. A `HELLO` reply (after the `ACK`: 10.4 + 34.4 = 44.8 ms) replaces that period's telemetry, because `ACK` + `HELLO` + `TELEM_FAST` = 85.4 ms would push the PC window into the next period. 19200 Bd: `ACK` + `TELEM_FAST` = 25.5 ms, `PARAM_VAL` + `TELEM_SLOW` = 29.2 ms; all combinations fit.
- **Events at 9600 Bd `[DECIDE]`.** With `TELEM_FAST` (40.6 ms) one `EVENT` (17.7 ms) makes 58.3 ms > 55 ms, so at the default `tlm_air_max_ms` **no event fits behind the telemetry at 9600 Bd**; the events stay in the queue, are dropped when it is full (counted in `ev_drop`) and remain in the `EV` log. Fix: the 19200 Bd rate (behind `ACK` + `TELEM_FAST` = 25.5 ms, 3 events fit: 25.5 + 3 · 8.9 = 52.1 ms; behind `PARAM_VAL` + `TELEM_SLOW` = 29.2 ms, 2 events) or, for the 9600 Bd fallback, `tlm_air_max_ms` ≥ 59 (60 would admit one event behind `TELEM_FAST`, ending at 58.3 ms, uplink end 93.3 ms; none behind `TELEM_SLOW`). The default stays 55 until decided.
- **[VERIFY]** HC-12 turnaround (FU3) with the radio range test. If the 5 ms guard is too short, raise it. At 19200 Bd (D-35) all airtimes halve.
- On the USB port no timing rules apply; telemetry is sent at the same rate, events are sent at once, and `CAP_DATA` streams as fast as the TX buffer allows. `CAP_DATA` is never sent on the radio port, at either baud rate (§7.25, §8.4, D-33).
- **Radio rate (D-35).** The planned rate for the binary-protocol phase is 19200 Bd; the switch happens only after the range test H11 passes at 19200 Bd (< 1 % frame loss at ≤ 30 m along the course). 9600 Bd is the fallback; the hardware ran it until `f126577` and runs 19200 Bd since then (D-51, ahead of H11). Not above 38400 Bd. `[VERIFY]` against the HC-12 datasheet (from memory): the over-the-air rate in mode FU3 is 15 kbit/s at 4800/9600 Bd, 58 kbit/s at 19200/38400 Bd and 236 kbit/s at 57600/115200 Bd, with roughly 5 dB less receiver sensitivity per step, so the range shrinks. Actions, not done yet: configure **both** modules with `AT+B19200` with SET low (vehicle: `HC12_SET` on PC9; whether the firmware or a one-time bench step sends it is `[DECIDE]`); change the USART1 baud rate in CubeMX, never in generated code; set the ground-station port to match.

### 8.4 Message catalogue

**Vehicle → PC**

| Type | Name | Payload | Bytes | When |
|---|---|---|---|---|
| 0x01 | `HELLO` | `u8 proto_ver (=1); u8 fw_major, fw_minor; u8 reset_cause; u32 git_hash; u8 dirty; u8 features (bit0 IMU, 1 VL, 2 BIN, 3 CAPTURE, 4 EST_MT); char course[8]; u32 last_fault_code; u32 last_fault_pc` | 26 | at boot and on `PING` |
| 0x02 | `TELEM_FAST` | see below | 32 | 10 Hz |
| 0x03 | `TELEM_SLOW` | see below | 35 | 1 Hz |
| 0x04 | `EVENT` | `u32 t_ms; u16 code; i32 arg` | 10 | on event, queued per port (§7.25); radio: inside the window, §8.3 |
| 0x05 | `ACK` | `u8 type; u8 seq; u8 result (st_t)` | 3 | after every uplink command except `DRIVE` |
| 0x06 | `PARAM_VAL` | `u16 id; f32 value; u8 result` | 7 | after `PARAM_GET`/`PARAM_SET` |
| 0x07 | `CAP_DATA` | `u16 index (first record in the frame); u8 set; u8 n; n × record` | 4 + n·size ≤ 96: `n` ≤ 3 (24 B records, ≤ 76) or ≤ 5 (16 B records, ≤ 84); 4 for the end frame (`n` = 0) | after `CAP_GET`, USB port only (§7.25, REQ-TLM-02) |
| 0x08 | `TEXT` | ASCII, not terminated | ≤ 96 | debug messages |

`TELEM_FAST` (32 bytes):

| Offset | Field | Type | Unit / encoding |
|---|---|---|---|
| 0 | `t_ms` | u32 | ms since boot |
| 4 | `mode` | u8 | `msn_mode_t` |
| 5 | `state` | u8 | `msn_state_t` |
| 6 | `flags` | u16 | bit 0 reflex, 1 interlock, 2 still, 3 slip, 4 degraded, 5 evade active, 6 battery warn, 7 fault active, 8 IMU ok, 9 VL ok, 10 manual timeout, 11 capture running, 12–15 reserved |
| 8 | `x` | i32 | mm (EKF) |
| 12 | `y` | i32 | mm |
| 16 | `th` | i16 | 0.01° (−18000 … 18000) |
| 18 | `v` | i16 | mm/s, measured (mean of the wheels) |
| 20 | `w` | i16 | mrad/s, gyro (encoder without IMU) |
| 22 | `duty_l` | i16 | 1/1000 |
| 24 | `duty_r` | i16 | 1/1000 |
| 26 | `seg` | u8 | current segment index |
| 27 | `wp` | u8 | next waypoint ID, 255 = none (D-88) |
| 28 | `e_y` | i16 | mm, cross-track error to the current segment |
| 30 | `gnd` | u8 | bits 0–2 left side state, bits 3–5 right side state |
| 31 | `fwd` | u8 | minimum forward range in cm, 255 = none |

`TELEM_SLOW` (35 bytes):

| Offset | Field | Type | Unit |
|---|---|---|---|
| 0 | `t_ms` | u32 | ms |
| 4 | `bat` | u16 | mV |
| 6 | `sig_x`, `sig_y` | 2 × u16 | mm (√P) |
| 10 | `sig_th` | u16 | 0.01° |
| 12 | `bg` | i16 | 0.001 °/s |
| 14 | `scale` | i16 | ppm, (s − 1)·10⁶ |
| 16 | `imu_t` | i16 | 0.01 °C |
| 18 | `fault_first` | u16 | fault code |
| 20 | `n_faults` | u8 | active faults |
| 21 | `cpu` | u8 | % load (§5.6) |
| 22 | `ovr_ctrl` | u16 | `S_CTRL` overruns since boot |
| 24 | `rx_err` | u16 | radio frame errors since boot |
| 26 | `ekf_acc` | u16 | accepted aiding updates since boot |
| 28 | `ekf_rej` | u16 | rejected aiding updates since boot |
| 30 | `stack_free` | u16 | bytes, high-water mark |
| 32 | `vl_alive` | u8 | bit i = sensor i fresh |
| 33 | `sens` | u8 | bit 0 IMU alive, 1 battery present, 2 course valid |
| 34 | `ev_drop` | u8 | events dropped from the event queues since boot, saturating at 255 (§7.25) |

**PC → vehicle**

| Type | Name | Payload | Bytes | Allowed in | Reply |
|---|---|---|---|---|---|
| 0x20 | `PING` | — | 0 | any | `ACK`, `HELLO` |
| 0x21 | `STOP` | — | 0 | **any** | `ACK` |
| 0x22 | `MODE` | `u8 mode` (0 IDLE, 1 BENCH, 2 MANUAL, 3 AUTO) | 1 | per §7.21.2 | `ACK` (`ST_STATE` + event with the reason if refused) |
| 0x23 | `DRIVE` | `i16 v [mm/s]; i16 w [mrad/s]; u8 flags (reserved)` | 5 | `MANUAL` | none (effect visible in telemetry) |
| 0x24 | `PARAM_GET` | `u16 id` | 2 | any | `PARAM_VAL` |
| 0x25 | `PARAM_SET` | `u16 id; f32 value` | 6 | per parameter flag | `PARAM_VAL` |
| 0x26 | `CAPTURE` | `u8 set; u8 decim; u16 duration [0.1 s]` | 4 | any | `ACK` (`ST_NODEV` with `FEAT_CAPTURE` = 0) |
| 0x27 | `CAP_GET` | `u16 from; u16 count` | 4 | not `AUTO`; USB port only | `ACK`, then the `CAP_DATA` stream, clipped to the recorded range and closed by an end frame with `n` = 0 (§7.25, REQ-TLM-02); `ACK` (`ST_STATE`) alone in `AUTO` or on the radio port; `ACK` (`ST_NODEV`) alone with `FEAT_CAPTURE` = 0 |
| 0x28 | `CLEAR` | — | 0 | `FAULT`, `IDLE` | `ACK` |
| 0x2F | `MODE_TEXT` | — | 0 | any | `ACK`, then the port switches to text |

- REQ-PRO-05 Commands are **absolute and idempotent**. A frame repeated with the same `type` and `seq` within 1 s is acknowledged again but not executed again.
- REQ-PRO-06 **Security.** The link has no authentication. Other teams on the same channel can be filtered (vehicle ID, CRC) but not prevented. Accepted consequence: `STOP` (also broadcast) is honoured from anyone, because a wrong stop is safe and a lost stop is not. `MODE AUTO` and `DRIVE` are honoured only with the own vehicle ID. Agree channels with the other teams (open item O-13).

### 8.5 Failsafe by mode

| Mode | Link lost (no valid frame for `msn_man_timeout`) | `STOP` received |
|---|---|---|
| `MANUAL` | `drv_stop()`, event, stays `MANUAL`; the next `DRIVE` resumes | `drv_stop()` |
| `AUTO` | **no effect**: autonomy must not depend on the link | `AUTO_STOPPED` |
| `BENCH` | text dead-man 2 s for open-loop duty, as today | stop |
| `IDLE` / `FAULT` | — | — |

---

## 9. Text console reference

Line-based, CR or LF terminated, case-sensitive. Values in **legacy units** (mm, mm/s, %, °, ms) unless stated. The first block is identical to the current firmware (REQ-CON-05: existing commands keep their syntax and meaning). Parsing: multi-letter keywords are matched first (longest match), then single-letter commands followed by a number, sign or space.

| Command | Mode | Action |
|---|---|---|
| `?` | any | help |
| `k` | any | print the control parameters (short list) |
| `s` | any | stop / abort (= `STOP`) |
| `r` | `IDLE`, `BENCH` | reset encoder counters (stationary only) and restart the `I` timing statistics and slot maxima (overrun counters are never reset); in `FAULT`: `CLEAR` |
| `p` | any | print status once |
| `a` | any | auto-print every 250 ms on/off: the status line of `p`, `POSE t <ms> x <mm> y <mm> th <deg>` from the EKF (D-92) and `VL <id> <mm>/<status> … S2 <mm>/<status> <class>` (D-99) |
| `D<mm>` | `IDLE`/`BENCH` | straight move, e.g. `D1000`, `D-500` (enters `BENCH`) |
| `V<mm/s>` | any | nominal speed for `D`/`W` (≤ `drv_v_max`) |
| `T<ms>[ <ms>]` | any | acceleration [and deceleration] ramp time |
| `F<Ks %> <Kv %/(mm/s)>` | `IDLE`/`BENCH` | feedforward both wheels |
| `FL…`, `FR…` | `IDLE`/`BENCH` | feedforward one wheel |
| `G<Kp %/(mm/s)> <Ki %/(mm/s·s)>` | any | speed PI gains |
| `Y<K_sync (mm/s)/mm>` | any | L/R synchronisation, 0 = off |
| `-100` … `100` | `IDLE`/`BENCH` | open-loop duty both wheels in %, dead-man 2 s |
| **New** | | |
| `W<deg>` | `IDLE`/`BENCH` | turn in place, CCW positive: gyro-controlled if IMU present, else encoder (implemented as encoder turn plus up to 2 correction turns on the gyro residual ≥ 1.0°, 0.3 s ramp, D-57, D-68) |
| `PWM <l %> <r %>` | `IDLE`/`BENCH` | open-loop duty per wheel, dead-man 2 s |
| `M <v mm/s> <w mrad/s>` | `IDLE`/`MANUAL` | manual velocity; enters `MANUAL`; without a repeat for `msn_man_timeout` (0.5 s, REQ-MSN-03) the vehicle stops (was "console dead-man 2 s", D-87) |
| `MODE IDLE\|BENCH\|MANUAL\|AUTO` | per §7.21.2 | mode request |
| `RUN` | `IDLE` | = `MODE AUTO` (same as button B1) |
| `STOP` | any | = `s` |
| `CLEAR` | `FAULT`, `IDLE` | clear latched faults whose cause is gone |
| `P<id>=<value>` / `P<name>=<value>` | per flag | set parameter, **SI units** (§10) |
| `P<id>?` / `P<name>?` | any | read parameter |
| `L` | any | dump all parameters as `#define PAR_<NAME> <value>` |
| `S` | any | status: mode, state, segment, faults, sensors, battery, EKF σ |
| `I` | any | info, five lines of ≤ 95 characters (D-28, D-32): version and hash, reset cause, tick rate and CPU load, `S_CTRL`/`S_FAST` maxima and overruns, `S_CTRL period min … max … mean … us n …; tick isr max … us` (H2), boot failures, parameter generation, `odo_m_per_cnt`. Does not restart the CPU-load sums |
| `EV` | any | event log (last 64) |
| `FAULTS` | any | active and latched faults with reaction |
| `VL` | any | VL53L1X live table: id, range, status, signal, class (1 s, any key ends); S1/S2 show the lateral ground class when `lat_tilt` > 0 |
| `LATCAL` | `IDLE`/`BENCH` | median slant range of S1/S2 over 1 s on level, flat ground; prints measured tilt `asin(lat_h / r)` next to `lat_tilt` (REQ-VL-10, no parameter change) |
| `VLS [label]` | any, USB only | toggles the S2 stream: one line per S2 result, `VLS <t_us> <seq> <range mm> <status> <signal> <ambient> <h 0.1 mm> <class>`, framed by `VLS ON <label>` / `VLS OFF <label>`; evaluated by `tools/vls_eval.py` (H9b, H9, D-79) |
| `IMU` | any | rates, temperature, roll, pitch, bias (1 s) |
| `IMUS` | any, USB only | toggles the IMU stream: one line per `S_CTRL` period, `IMUS <t_us> <n> <wx> <wy> <wz> <T>` (window mean in mdps, T in 0.01 °C) for H7 and `tools/allan.py` (D-74) |
| `EKF` | any | state, σ, NIS per update type, counters |
| `SEG` | any | course name, segment list, current segment; landmarks out of reach of the tilted S sensors (REQ-LAT-05) |
| `ZERO` | `IDLE` | reset the EKF pose to the course start |
| `CAP <set> <decim> <s>` | any | start capture |
| `CAPDUMP` | `IDLE` | print the capture buffer as CSV (USB; slow over radio) |
| `BIN` | any | switch this port to binary (§8.1) |
| `FAULTINJ <code>` | `IDLE`/`BENCH`, **Debug builds only** | raise a fault for test H5 |

---

## 10. Parameter catalogue

All values are SI. Flag **L** = may change at any time (live), **S** = only while stationary in `IDLE`/`BENCH`. "Source" names where the default comes from: **M** measured, **C** catalogue, **D** design value, **E** estimate. Every `[MEASURE]` default is a placeholder until the named test has run. This table is the content of the X-macro list in `par_table.h` (REQ-PAR-02).

### 10.1 Actuation and wheel control (100–199)

| ID | Name | Default | Unit | Range | Flag | Src | Note |
|---|---|---|---|---|---|---|---|
| 100 | `mot_d_max` | 1.0 | – | 0.5–1.0 | L | D | duty clamp |
| 101 | `mot_d_min` | 0.0 | – | 0–0.2 | L | D | driver output floor `[MEASURE]` oscilloscope |
| 102 | `mot_slew_ol` | 2.0 | 1/s | 0.5–10 | L | D | open loop only |
| 110 | `whl_kp_v` | 0.45 | 1/(m/s) | 0–5 | L | D | SIMC balanced (0.045 %/(mm/s)) |
| 111 | `whl_ki_v` | 8.98 | 1/m | 0–100 | L | D | SIMC balanced (0.898 %/(mm/s·s)) |
| 112 | `whl_i_max` | 0.30 | – | 0–1 | L | D | integrator clamp |
| 113 | `whl_kp_x` | 2.0 | 1/s | 0–10 | L | D | position loop |
| 114 | `whl_v_corr_max` | 0.10 | m/s | 0–0.3 | L | D | position correction clamp |
| 115 | `whl_tau_m` | 0.04975 | s | 0–0.5 | L | M | motor time constant, `K` in air 2026-11-18 (calibration firmware, L 42–44 / R 54–63 ms, mean); floor value from the vehicle identification is 67 ms |
| 116 | `whl_ks_l` | 0.0524 | – | 0–0.5 | L | M | `G` on the floor 2026-11-18 (calibration firmware, `calib_host.py`), nominal `odo_m_per_cnt` |
| 117 | `whl_kv_l` | 1.3605 | 1/(m/s) | 0.5–3 | L | M | idem |
| 118 | `whl_ks_r` | 0.0612 | – | 0–0.5 | L | M | idem |
| 119 | `whl_kv_r` | 1.3077 | 1/(m/s) | 0.5–3 | L | M | idem |
| 120 | `whl_ksb_l` | 0.110 | – | 0–0.6 | L | M | breakaway, `B` in air 2026-11-18 (mean fwd/rev); floor value `[MEASURE]` (§6.2) |
| 121 | `whl_ksb_r` | 0.135 | – | 0–0.6 | L | M | idem |
| 122 | `whl_v_moving` | 0.008 | m/s | 0.002–0.05 | L | D | rolling detection on |
| 123 | `whl_v_stopped` | 0.003 | m/s | 0.001–0.02 | L | D | rolling detection off |
| 124 | `whl_v_zero` | 0.002 | m/s | 0–0.01 | L | D | zero command band |
| 125 | `whl_speed_alpha` | 0.5 | – | 0.05–1 | L | D | IIR speed filter |
| 126 | `whl_fault_time` | 0.6 | s | 0.2–3 | L | D | detector persistence |
| 127 | `whl_track_max` | 0.04 | m | 0.01–0.2 | L | D | tracking fault threshold |
| 128 | `whl_ff_norm_en` | 0 | bool | 0/1 | S | D | battery normalisation of the feedforward |
| 129 | `whl_ff_u_ref` | 12.0 | V | 9–13 | S | E | voltage at which the FF was identified `[VERIFY]` |
| 150 | `drv_pos_tol` | 0.002 | m | 0.0005–0.02 | L | D | MOVE reached tolerance |
| 151 | `drv_v_settle` | 0.020 | m/s | 0.005–0.1 | L | D | settle speed clamp |
| 152 | `drv_settle_timeout` | 1.0 | s | 0.2–5 | L | D | → `DRV_EV_TIMEOUT` |
| 153 | `drv_k_sync` | 3.0 | 1/s | 0–20 | L | D | L/R synchronisation |
| 154 | `drv_v_max` | 0.45 | m/s | 0.1–0.6 | L | M | ≈ 75 % of the weaker wheel at low battery |
| 155 | `drv_w_max` | 2.5 | rad/s | 0.5–4 | L | D | |
| 156 | `drv_a_max` | 0.3 | m/s² | 0.05–1 | L | D | |
| 157 | `drv_a_stop` | 0.5 | m/s² | 0.1–2 | L | D | controlled stop |
| 158 | `drv_alpha_max` | 3.0 | rad/s² | 0.5–10 | L | D | |
| 159 | `drv_v_whl_max` | 0.45 | m/s | 0.1–0.6 | L | D | per-wheel limit |
| 160 | `drv_e_ref_max` | 0.05 | m | 0.01–0.2 | L | D | reference anti-windup |
| 161 | `drv_v_nom` | 0.30 | m/s | 0.02–0.6 | L | D | console `V` default |
| 162 | `drv_t_acc` | 1.0 | s | 0.05–5 | L | D | console `T` default |
| 163 | `drv_t_dec` | 1.0 | s | 0.05–5 | L | D | |

### 10.2 Odometry, battery, IMU (200–499)

| ID | Name | Default | Unit | Range | Flag | Src | Note |
|---|---|---|---|---|---|---|---|
| 200 | `odo_m_per_cnt` | 6.35444e-5 | m | 5e-5–8e-5 | S | M | straight-line scale 2026-11-18, 5 × `D2000` + 3 × `D5000`, sd 0.15 % (`PHASE1_CALIBRATION.md` §4) |
| 201 | `odo_scale_l` | 1.00084 | – | 0.95–1.05 | S | M | lateral drift of 5 × `D5000` 2026-11-21 (D-72); was 1.00189 from UMBmark (D-55) |
| 202 | `odo_scale_r` | 0.99916 | – | 0.95–1.05 | S | M | idem; was 0.99811 |
| 203 | `odo_wheelbase` | 0.21926 | m | 0.15–0.35 | S | M | effective, from 2 × `W360` and 2 × `W-360` with the `SETTLE` shortfall removed, 2026-11-19 (D-55); geometric track 0.22325 |
| 204 | `odo_backlash_l` | 0 | counts | 0–200 | S | D | `[MEASURE]` calibration `L` |
| 205 | `odo_backlash_r` | 0 | counts | 0–200 | S | D | idem |
| 206 | `enc_mt_zero_s` | 0.1 | s | 0.02–1 | L | D | M/T zero-speed timeout |
| 207 | `odo_crab` | −8.4e-3 | rad | −0.05–0.05 | S | M | `[VERIFY]` course over ground minus heading (sideslip, axle skew); EKF position prediction and `nav` heading error; host tests build with 0 (D-109) |
| 300 | `bat_ratio` | 5.7 | – | 4–8 | S | D | divider `[MEASURE]` multimeter |
| 301 | `bat_tau` | 0.2 | s | 0.05–5 | L | D | |
| 302 | `bat_warn_v` | 10.5 | V | 9.5–12 | L | D | |
| 303 | `bat_cut_v` | 10.0 | V | 9.5–11.5 | L | D | 3.33 V/cell |
| 400 | `imu_tc1` | 0 | rad/s/K | ±1e-3 | S | D | `[MEASURE]` temperature run |
| 401 | `imu_tc2` | 0 | rad/s/K² | ±1e-4 | S | D | idem |
| 402 | `imu_gz_scale` | 0.9907 | – | 0.95–1.05 | S | M | measured 2026-11-25, H7 10-turn spin CCW/CW against a wall mark at 4 m (`PHASE2_IMU_EKF.md` §4 step 5b); applied to ω_z before the temperature term (D-65) |
| 403 | `imu_timeout` | 0.020 | s | 0.005–0.2 | L | D | |
| 404 | `imu_extrap_max` | 0.002 | s | 0–0.005 | L | D | |
| 405 | `imu_jump_max` | 1.745 | rad/s | 0.1–10 | L | D | glitch filter (D-77): largest accepted gyro change between two samples (100 °/s in 1.2 ms) `[DECIDE]` |
| 406 | `imu_spi_div` | 16 | – | 2–256 | L | D | SPI1 prescaler applied live, powers of two only (D-82); /16 = 5.6 MHz as in §7.11.1 |
| 410 | `att_tau` | 1.0 | s | 0.1–10 | L | D | complementary filter |
| 411 | `att_acc_gate` | 0.1 | g | 0.02–0.5 | L | D | |

### 10.3 Estimator (500–599)

| ID | Name | Default | Unit | Range | Flag | Src | Note |
|---|---|---|---|---|---|---|---|
| 500 | `ekf_kd` | 1.0e-4 | m | 1e-6–1e-2 | L | E | distance noise `[MEASURE]` repeated D5000 |
| 501 | `ekf_slip_infl` | 100 | – | 1–1e4 | L | D | |
| 502 | `ekf_slip_thr` | 0.15 | rad/s | 0.02–1 | L | D | |
| 503 | `ekf_gyro_nd` | 2.6e-4 | rad/s/√Hz | 1e-6–1e-2 | L | M | Allan, H7 standstill log 2026-11-26 (40 min, z: N 14.8 mdps/√Hz; the 2026-11-25 log gave 8.5, the larger value is taken) |
| 504 | `ekf_gyro_sf` | 0.003 | – | 0–0.05 | L | E | gyro scale-factor uncertainty |
| 505 | `ekf_q_bg` | 1.0e-10 | (rad/s)²/s | 1e-14–1e-6 | L | M | confirmed by Allan 2026-11-26: K 9.9e-6 rad/s/√s, K² = 9.8e-11 |
| 506 | `ekf_q_s` | 1.0e-9 | 1/s | 0–1e-5 | L | E | |
| 507 | `ekf_q_th_enc` | 1.0e-4 | rad²/m | 1e-6–1e-2 | L | E | encoder-heading mode |
| 508 | `ekf_zupt_floor` | 4.6e-5 | rad/s | 0–1e-3 | L | M | Allan 2026-11-26: √(σ_z(1 s)² − N²) = 2.6 mdps; with `ekf_gyro_nd` 2.6e-4 the ZUPT σ is 2.6e-4 rad/s (was 2.2e-4 with the live value 2e-4 of D-69) |
| 509 | `ekf_zupt_T` | 1.0 | s | 0.2–5 | L | D | |
| 510 | `ekf_still_s` | 0.2 | s | 0.05–2 | L | D | |
| 511 | `ekf_gate1` | 9.0 | – | 1–100 | L | D | χ²₁ 99.7 % |
| 512 | `ekf_gate2` | 9.21 | – | 1–100 | L | D | χ²₂ 99 % |
| 513 | `ekf_sig_edge` | 0.02 | m | 0.005–0.2 | L | E | `[MEASURE]` outdoor; for the S2 edge events a placeholder, final value from H9b (D-85) |
| 514 | `ekf_sig_post` | 0.03 | m | 0.005–0.3 | L | E | |
| 515 | `ekf_edge_skip` | 0.25 | m | 0–1 | L | D | segment ends, after turns |
| 516 | `ekf_bg_conv` | 6.0e-5 | rad/s | 1e-5–1e-2 | L | D | 0.0034 °/s, ≈ 20 accepted ZUPTs (D-100; was 3.5e-4) |
| 517 | `ekf_p0_xy` | 0.01 | m | 1e-3–1 | S | D | σ |
| 518 | `ekf_p0_th` | 0.0087 | rad | 1e-3–0.5 | S | D | 0.5° |
| 519 | `ekf_p0_bg` | 0.087 | rad/s | 1e-4–0.1 | S | D | 5 °/s (D-66); was 0.5 °/s |
| 520 | `ekf_p0_s` | 0.005 | – | 1e-4–0.1 | S | D | |
| 521 | `ekf_sf_corr` | 6.2832 | rad | 0.1–100 | L | E | correlation angle of the gyro scale-factor noise, §7.17.2, D-38; `[DECIDE]` 2π: exact for one net revolution, conservative below, overconfident by √(Θ/2π) beyond; adequate while the net turning between heading fixes stays ≤ 2π |
| 522 | `ekf_slip_T` | 0.04 | s | 0.02–0.5 | L | D | minimum duration of the slip residual, §7.17.2, D-43 |
| 523 | `ekf_bg_drive` | −1.31e-3 | rad/s | −0.01–0.01 | L | M | `[VERIFY]` extra gyro z offset while driving (vibration), subtracted with `b_g` when not still; host tests build with 0 (D-97, value D-108) |
| 524 | `ekf_gate_edge` | 100 | - | 1–1000 | L | D | D-101: NIS gate of edge updates on edging/drop/wall boundaries (10σ) |

### 10.4 Sensors and geometry (600–699)

| ID | Name | Default | Unit | Range | Flag | Src | Note |
|---|---|---|---|---|---|---|---|
| 600 | `vl_tb_ms` | 20 | ms | 20–100 | S | D | timing budget |
| 601 | `vl_imp_ms` | 20 | ms | 20–200 | S | D | inter-measurement `[VERIFY]` ≥ TB rule |
| 602 | `vl_poll_ms` | 5 | ms | 2–20 | S | D | |
| 603 | `vl_timeout` | 0.2 | s | 0.05–1 | L | D | stale |
| 604 | `vl_zone_l` | 167 | SPAD | 0–255 | S | D | ULD centre SPAD of the left 8×16 ROI zone of F1/F2 (REQ-FWD-02, `FEAT_FWD_ZONES`); phase-6 proposal, D entry open (`PHASE6_OBSTACLES.md`) `[VERIFY]` |
| 605 | `vl_zone_c` | 199 | SPAD | 0–255 | S | D | centre zone, idem `[VERIFY]` |
| 606 | `vl_zone_r` | 231 | SPAD | 0–255 | S | D | right zone, idem `[VERIFY]` |
| 607 | `vl_off_f1` | 0 | m | −0.05–0.05 | L | D | range offset of F1, added to every reported range (D-91) `[MEASURE]` |
| 608 | `vl_off_f2` | 0.017 | m | −0.05–0.05 | L | D | range offset of F2 (D-91): bench 2026-11-29 read 16–19 mm short at 20–40 cm, F1 within 2 mm `[MEASURE]` |
| 609 | `vl_off_s2` | 0 | m | −0.05–0.05 | L | D | range offset of S2 (D-91) `[MEASURE]` |
| 610 | `gnd_x` | 0.15 | m | −0.3–0.3 | S | D | footprint ahead of the axle `[MEASURE]` |
| 611 | `gnd_y_in` | 0.15 | m | 0–0.3 | S | D | `[DECIDE]` D-4 |
| 612 | `gnd_y_out` | 0.25 | m | 0–0.4 | S | D | `[DECIDE]` D-4 |
| 613 | `gnd_h0` | 0.12 | m | 0.05–0.3 | S | D | mounting height over paving `[MEASURE]` |
| 614 | `gnd_d_drop` | 0.03 | m | 0.01–0.1 | L | D | `[MEASURE]` |
| 615 | `gnd_d_up` | 0.02 | m | 0.01–0.1 | L | D | `[MEASURE]` edging height |
| 616 | `gnd_sd_grass` | 0.008 | m | 0.001–0.05 | L | E | `[MEASURE]` |
| 617 | `gnd_sig_grass` | 0 | kcps/SPAD | 0–100 | L | D | 0 = criterion off until measured |
| 618 | `gnd_sd_n` | 5 | – | 3–15 | S | D | |
| 619 | `gnd_n_deb` | 2 | – | 1–5 | L | D | |
| 620 | `gnd_interlock_bench` | 0 | bool | 0/1 | L | D | interlock in `BENCH` |
| 621 | `gnd_ey_max` | 0.15 | m | 0.05–0.5 | L | D | EKF cross-track limit \|e_y\| replacing the left ground interlock, in `AUTO` on a LINE/ARC (D-84) `[MEASURE]` placeholder |
| 622 | `gnd_edge_d` | 0 | m | 0–0.6 | L | D | horizontal distance of the S2 edge-event observation point from the sensor; 0 = `lat_h / tan(lat_tilt)` ≈ 0.152 m at `lat_h` 0.088, 30° (D-85, D-96) `[MEASURE]` (H9b) |
| 630 | `fwd_x` | 0.20 | m | 0–0.4 | S | D | `[MEASURE]` |
| 631 | `fwd_y` | 0.08 | m | 0–0.2 | S | D | `[MEASURE]` |
| 632 | `fwd_t_lat` | 0.10 | s | 0.02–0.5 | L | D | |
| 633 | `fwd_a_brake` | 0.5 | m/s² | 0.1–3 | L | D | `[MEASURE]` braking test |
| 634 | `fwd_margin` | 0.15 | m | 0.05–0.5 | L | D | |
| 635 | `fwd_slow_range` | 0.6 | m | 0.3–2 | L | D | D-100: F1/F2 see the ground at ≈ 0.7 m (was 1.0) |
| 636 | `fwd_v_slow` | 0.25 | m/s | 0.05–0.45 | L | D | |
| 637 | `fwd_reflex_bench` | 0 | bool | 0/1 | L | D | reflex brakes forward moves in `BENCH` (D-83, H10) |
| 638 | `fwd_zone_ang` | 0.118 | rad | 0.02–0.3 | S | D | bearing of the left/right ROI zone off the boresight (REQ-FWD-02); phase-6 proposal, D entry open `[VERIFY]` |
| 639 | `fwd_alias_r` | 0 | m | 0–0.5 | L | D | D-105: a valid F1/F2 reading nearer than this with signal < 640 counts as free (unflagged wrap); 0 = off |
| 640 | `fwd_alias_sig` | 5000 | kcps | 0–60000 | L | D | D-105: [MEASURE] signal of a real target at `fwd_alias_r` |
| 650 | `lat_x` | 0.0 | m | −0.3–0.3 | S | D | `[MEASURE]` |
| 651 | `lat_y` | 0.215 | m | 0–0.3 | S | D | `[VERIFY]` D-95: `veh_w`/2 + 0.040 m, S2 sticks out 40 mm beyond the outer body edge, over the wheel; was 0.175; `veh_w` itself is still `[MEASURE]` |
| 652 | `lat_r_min` | 0.05 | m | 0.04–0.5 | L | D | |
| 653 | `lat_r_max` | 1.2 | m | 0.3–3 | L | D | |
| 654 | `lat_n_min` | 50 | – | 10–400 | L | D | |
| 655 | `lat_n_max` | 400 | – | 50–1000 | S | D | buffer size |
| 656 | `lat_span_min` | 1.0 | m | 0.3–5 | L | D | |
| 657 | `lat_rms_max` | 0.03 | m | 0.005–0.1 | L | D | |
| 658 | `lat_notch_depth` | 0.15 | m | 0.05–1 | L | D | |
| 659 | `lat_sig_face_min` | 8.7e-4 | rad | 0–0.01 | L | D | 0.05° |
| 660 | `veh_w` | 0.35 | m | 0.2–0.5 | S | D | `[MEASURE]` |
| 661 | `veh_rear` | 0.20 | m | 0.05–0.4 | S | D | axle → rear |
| 662 | `veh_front` | 0.20 | m | 0.05–0.4 | S | D | axle → front |
| 670 | `lat_tilt` | 0.5236 | rad | 0–0.7 | S | M | S2 depression angle: 30° after the remount over the wheel, measured 2026-12-02 (D-96; was 15°, D-79); check with `LATCAL` (REQ-VL-10) |
| 671 | `lat_h` | 0.088 | m | 0.03–0.4 | S | D | optical centre of S1/S2 above the path; S2 measured 88 mm after the remount 2026-12-02 (D-96; was 86.5 mm, D-91) |
| 672 | `lat_beta` | 0.131 | rad | 0.05–0.25 | S | D | half field of view of the S ROI (4×4 ≈ 15° → 7.5°) `[VERIFY]` UM2510 |
| 673 | `lat_cls_en` | 1 | bool | 0/1 | L | D | publish the ground class of S1/S2 (capture and console only, REQ-LAT-07) |
| 674 | `lat_gnd_mask` | 0.5 | m | 0–2 | L | D | S2 is not fed to `gnd` within this distance of a landmark window (D-90) `[MEASURE]` |
| 675 | `lat_en` | 0 | bool | 0/1 | S | D | phase 5 on: L1 landmark updates (`msn_aid_landmarks`) and S2 masking near landmark windows (`lat_near_window`); 0 = phase-3 behaviour (D-93) |
| 680 | `lm_x` | 0.0 | m | −0.3–0.3 | S | D | L1 position (D-70) `[MEASURE]`; added to `par_table.h` with `lat` (phase 5) |
| 681 | `lm_y` | 0.0 | m | −0.3–0.3 | S | D | `[MEASURE]` |
| 682 | `lm_h` | 0.175 | m | 0.05–0.5 | S | D | height of L1 above the path, measured 2026-12-02 (D-95) |
| 683 | `lm_yaw` | — | rad | — | — | — | **retired by D-90** (L1 looks perpendicular to the right); ID not reused |

### 10.5 Guidance, evasion, mission, communication (700–999)

| ID | Name | Default | Unit | Range | Flag | Src | Note |
|---|---|---|---|---|---|---|---|
| 700 | `nav_wn` | 1.5 | rad/s | 0.3–3 | L | D | path-loop natural frequency |
| 701 | `nav_zeta` | 0.7 | – | 0.3–1.5 | L | D | |
| 702 | `nav_v_min` | 0.05 | m/s | 0.01–0.2 | L | D | gain scheduling floor |
| 703 | `nav_a_acc` | 0.3 | m/s² | 0.05–1 | L | D | |
| 704 | `nav_a_dec` | 0.3 | m/s² | 0.05–1 | L | D | |
| 705 | `nav_w_max` | 1.0 | rad/s | 0.2–2.5 | L | D | |
| 706 | `nav_final_dist` | 0.30 | m | 0.1–1 | L | D | encoder-frame final stop |
| 707 | `nav_turn_w` | 0.8 | rad/s | 0.1–2.5 | L | D | |
| 708 | `nav_turn_ta` | 0.4 | s | 0.1–2 | L | D | |
| 709 | `nav_turn_k` | 2.0 | 1/s | 0–10 | L | D | |
| 710 | `nav_turn_tol` | 0.0035 | rad | 0.0005–0.05 | L | D | 0.2° |
| 750 | `evd_margin` | 0.10 | m | 0–0.5 | L | D | |
| 751 | `evd_obs_extra` | 0.10 | m | 0–0.5 | L | D | |
| 752 | `evd_edge_margin` | 0.05 | m | 0–0.3 | L | D | |
| 753 | `evd_obs_depth` | 0.5 | m | 0.1–2 | L | D | assumed obstacle depth |
| 754 | `evd_vy_out` | 0.15 | m/s | 0.02–0.3 | L | D | |
| 755 | `evd_vy_back` | 0.08 | m/s | 0.02–0.3 | L | D | |
| 756 | `evd_ay` | 0.3 | m/s² | 0.05–1 | L | D | |
| 757 | `evd_wp_guard` | 1.5 | m | 0–5 | L | D | no evasion near waypoints |
| 758 | `evd_back_m` | 0 | m | 0–2 | L | D | `AUTO_EVADE` backs off this far with `drv_move` before the lateral move; 0 = §7.21 as written (phase-6 finding 2, D entry open; the SIL evasion scenario sets 0.8) `[DECIDE]` |
| 759 | `evd_en` | 0 | bool | 0/1 | S | D | phase 6 on: `AUTO_OBST_WAIT` plans and enters `AUTO_EVADE`; 0 = wait and resume as phase 3 (D-93) |
| 760 | `evd_fly_range` | 0 | m | 0–1.3 | L | D | D-103: > 0 plans the evasion while driving when an obstacle is nearer; 1.0 for the indoor demo |
| 761 | `evd_blk_s` | 3.0 | s | 0.5–30 | L | D | D-104: EVADE held at v = 0 by a point ahead this long → `AUTO_OBST_STOP`; [DECIDE] |
| 800 | `msn_init_min_s` | 20 | s | 1–60 | L | D | D-100 (was 3) |
| 801 | `msn_init_max_s` | 60 | s | 5–300 | L | D | D-100 (was 30) |
| 802 | `msn_preturn_s` | 1.0 | s | 0–5 | L | D | ZUPT before turns |
| 803 | `msn_obst_wait_s` | 3.0 | s | 0–60 | L | D | wait before evasion |
| 804 | `msn_rec_back_m` | 0.10 | m | 0.02–0.5 | L | D | |
| 805 | `msn_rec_bias_m` | 0.05 | m | 0–0.2 | L | D | |
| 806 | `msn_noref_dist` | 30 | m | 5–200 | L | D | degraded detection |
| 807 | `msn_sig_lat_max` | 0.30 | m | 0.05–2 | L | D | |
| 808 | `msn_v_degraded` | 0.30 | m/s | 0.05–0.45 | L | D | D-98: equal to the Jardín `v_max`, so REQ-MSN-04 does not slow down (was 0.20) |
| 809 | `msn_man_v_max` | 0.40 | m/s | 0.05–0.6 | L | D | |
| 810 | `msn_man_w_max` | 1.5 | rad/s | 0.2–2.5 | L | D | |
| 811 | `msn_man_timeout` | 0.5 | s | 0.2–2 | L | D | radio heartbeat |
| 812 | `msn_allow_nosensors` | 0 | bool | 0/1 | S | D | development only |
| 813 | `msn_allow_bench_supply` | 0 | bool | 0/1 | S | D | development only |
| 814 | `msn_wp_hold` | 10.5 | s | 10–30 | S | D | default hold (course may override) |
| 815 | `msn_edge_psi_max` | 0.35 | rad | 0.05–1.0 | L | D | D-101: an expected edge reached steeper than this towards it trips the interlock |
| 816 | `msn_edge_t_max` | 3.0 | s | 0.5–10 | L | D | D-101: an expected edge touched longer than this trips the interlock |
| 817 | `msn_edge_bias_m` | 0.20 | m | 0–0.5 | L | D | D-101: path shifted left while S2 touches an expected edge (held 2 m, faded over 2 m) |
| 900 | `com_vid` | 66 (0x42) | – | 1–254 | S | D | vehicle ID |
| 901 | `com1_mode` | 0 | enum | 0 text / 1 binary | S | D | radio mode at boot; 0 until H11b has passed (D-93), then 1 |
| 902 | `tlm_period_ms` | 100 | ms | 50–1000 | L | D | |
| 903 | `tlm_air_max_ms` | 55 | ms | 20–90 | L | D | budget for the optional frames (events), §8.3; stays 55 until H11 has verified 19200 Bd (D-34); at 9600 Bd no event fits |
| 904 | `con_deadman_s` | 2.0 | s | 0.5–10 | L | D | |
| 905 | `wdg_enable` | 1 | bool | 0/1 | S | D | Debug builds only; Release always on |

---

## 11. Fault catalogue

**Reaction classes** (REQ-FLT-05):

| Class | Meaning |
|---|---|
| `R0` | log + event only |
| `R1` | degrade: feature off, warning, mission continues if safe |
| `R2` | controlled stop (`drv_stop`), then `FAULT` mode |
| `R3` | immediate brake (`drv_brake`), then `FAULT` |
| `R4` | hard stop (`sys_fault_hard_stop`: EN low, CCR 0) at once, then `FAULT` |

All faults with class ≥ R2 latch until `CLEAR` and the condition has gone.

| Code | Name | Source | Condition | Reaction |
|---|---|---|---|---|
| 0x01 | `F_CLOCK` | app | boot clock check failed (§5.8 step 6) | R4, boot stops in `FAULT` |
| 0x02 | `F_HARDFAULT` | handlers | HardFault/MemManage/BusFault/UsageFault/NMI | R4, then spin until the IWDG resets. Code, PC and LR are stored in RTC backup registers BKP0R–BKP3R (survive a reset, no linker change needed; requires PWR clock + DBP, **[VERIFY]** whether RTCEN is needed for register access on the F446) and reported in `HELLO` |
| 0x03 | `F_WDG_RESET` | boot | `RCC_CSR.IWDGRSTF` set | R0 |
| 0x04 / 0x05 | `F_STALL_L` / `_R` | drv | REQ-WHL-04 stall | R3 |
| 0x06 / 0x07 | `F_RUNAWAY_L` / `_R` | drv | REQ-WHL-04 runaway (sign error) | R4 |
| 0x08 / 0x09 | `F_TRACK_L` / `_R` | drv | REQ-WHL-04 tracking | R3 |
| 0x0A | `F_BAT_LOW` | bat | REQ-BAT-03 cut-off | R2 |
| 0x0B | `F_IMU_TIMEOUT` | imu | REQ-IMU-06 | `AUTO`: R3; else R1 (EKF to encoder mode) |
| 0x0C | `F_IMU_SAT` | imu | REQ-IMU-07 | R0 |
| 0x0D / 0x0E | `F_VL_BUS1` / `2` | vl | REQ-VL-04 | `AUTO`: R3; else R1 |
| 0x0F | `F_GND_STALE` | gnd | inner ground sensor stale in `AUTO` | R2 |
| 0x10 | `F_FWD_STALE` | fwd | both forward sensors stale in `AUTO` | R2; `MANUAL`: R1 (forward motion limited to 0.15 m/s) |
| 0x11 | `F_GND_INTERLOCK` | msn | interlock persists after recovery, or > 3 recoveries per segment | R3 |
| 0x12 | `F_EKF` | ekf | non-finite state or P, P bounds exceeded | R3; EKF re-initialised in `IDLE` |
| 0x13 | `F_NUMERIC` | any | non-finite value at an actuator boundary (REQ-COD-10) | R4 |
| 0x14 | `F_OVERRUN` | sched | slot overrun (REQ-EXE-12) | R0; R2 if > 10 `S_CTRL` overruns/s |
| 0x15 | `F_INIT` | msn | `AUTO_INIT` timeout | R2 |
| 0x16 | `F_MAP` | map | course validation failed | R0 (AUTO unavailable) |
| 0x17 | `F_COM` | com | UART error burst (> 100/s) | R0 |
| 0x18 | `F_ASSERT` | any | `SYS_ASSERT` failed | R3 |
| 0x19 | `F_CSS` | RCC | HSE failure (CSS NMI) | R4 |
| 0x1A | `F_STACK` | sys | stack high-water mark < 256 B | R0 |
| 0x1B | `F_PARAM` | par | defaults fail validation at boot | R4 (boot stops) |

---

## 12. Operational flows

**Flow A — Bench move (regression reference for phase 0).**
1. Operator: `D1000` on USB or radio. `con` converts to `drv_move(1.000 m, V, T, T)`; mode `IDLE` → `BENCH`; EN high.
2. `drv` runs the profile; both `whl` track with position loop, feedforward, PI and sync.
3. Profile ends → `SETTLE`; each wheel brakes when reached; never reverses.
4. Both reached and slow → `DRV_EV_DONE`. The console prints `DONE L=<mm> R=<mm> sync_max=<mm> t=<ms>`. After 1 s without reaching → `TIMEOUT …` instead.
5. Stall, track or runaway during the move → fault reaction, `FAULT`, message with the code.

**Flow B — Manual driving over radio.**
1. PC: `MODE MANUAL` → `ACK OK`. Vehicle in `MANUAL`, `HOLD`.
2. PC: `DRIVE(v, ω)` every 100 ms in its uplink window. The vehicle clamps and runs `drv_vel`.
3. Forward obstacle → reflex: v > 0 is zeroed; turning and reversing allowed. Ground interlock → brake; only motion away from the tripped side allowed.
4. Link lost for 0.5 s → `drv_stop`, `EVENT MAN_TIMEOUT`. A new `DRIVE` resumes.
5. `STOP` or `MODE IDLE` → stop, then EN low.

**Flow C — Autonomous circuit.**
1. Vehicle at X, aligned with the start jig (defines the world frame). 10 min warm-up (operational rule, gyro temperature).
2. B1 or `RUN` → start conditions checked → `AUTO_INIT`: EKF pose = course start; standstill ZUPT until the bias has converged (≥ 3 s).
3. Per segment: `AUTO_DRIVE` (follow with edge and landmark aiding) → `AUTO_FINAL` (encoder-frame stop in the last 0.30 m) → `AUTO_HOLD` 10.5 s at a waypoint (ZUPT runs; `EV_WP_ARRIVED` with estimated pose and σ) → `AUTO_PRETURN` 1 s ZUPT → `AUTO_TURN` on the gyro → next `AUTO_DRIVE`.
4. Back at X: `FINISH` → `AUTO_FINISHED` → `IDLE`. Event with the total time.

**Flow D — Static obstacle on the path.**
1. `AUTO_DRIVE`; the forward range falls below 1.0 m → speed limited to 0.25 m/s.
2. Range < `d_stop` → `AUTO_OBST_STOP` (brake) → `AUTO_OBST_WAIT`.
3. After 3 s still blocked: `evd_plan` finds a free lateral offset → `AUTO_EVADE`. The offset moves out at 0.15 m/s; landmark updates are suppressed beyond 0.1 m offset; edge updates continue.
4. If the outer ground sensor on that side reaches the boundary before the offset clears the obstacle, the offset freezes; if it does not clear → `EVD_BLOCKED` → wait.
5. Past `s_clear` → offset returns at 0.08 m/s → `AUTO_DRIVE`.
6. Within 1.5 m of a waypoint: no evasion; wait. If the obstacle stays, the operator decides (stop/continue).

**Flow E — Ground interlock.**
1. An inner ground sensor reports grass, drop or edging → brake at once (`AUTO_RECOVER`).
2. Standstill → back up 0.10 m straight → lateral bias 0.05 m away from that side for 2 m, faded over the next 2 m (D-101) → `AUTO_DRIVE`.
3. Interlock still active after backing, or the fourth recovery on one segment → `FAULT F_GND_INTERLOCK`.

**Flow F — Fault in AUTO.**
1. E.g. IMU timeout → `F_IMU_TIMEOUT` (R3) → brake → `FAULT`. Event with code; `TELEM_FAST` flag 7; `TELEM_SLOW.fault_first`.
2. The operator inspects (`FAULTS`, `EV`), fixes, `CLEAR` → `IDLE`. A new run starts from X.

---

## 13. Non-functional requirements

### 13.1 Timing and performance

| Metric | Requirement | ID |
|---|---|---|
| Tick ISR execution | ≤ 2 µs | REQ-NFR-01 |
| `S_CTRL` execution (includes the EKF part) | ≤ 600 µs worst case (measured, §5.6) | REQ-NFR-02 |
| EKF part of `S_CTRL` (`ekf_predict` + updates, D-30) | ≤ 300 µs worst case, bracketed with its own cycle count | REQ-NFR-03 |
| CPU load | < 50 % worst-case 1 s window | REQ-NFR-04 |
| Control period | 20.000 ms mean, jitter < 100 µs | REQ-NFR-05 |
| Reflex latency (sensor data ready → brake applied) | ≤ 30 ms (poll interval 5 ms + I²C read ≈ 1 ms + up to one `S_CTRL` period); covered by `fwd_t_lat` = 0.1 s | REQ-NFR-06 |
| `STOP` latency (last byte received → drive braking) | ≤ 25 ms on USB, ≤ 25 ms after frame reception on radio | REQ-NFR-07 |
| Timestamp resolution | 1 µs; error between physical event and stamp < 50 µs (IMU, encoders), < 3 ms (VL53L1X) | REQ-NFR-08 |
| Boot to ready (`IDLE`) | < 2 s (without VL53L1X boot), < 3 s with | REQ-NFR-09 |

### 13.2 Reliability

- REQ-NFR-10 Five full circuits in a row without an unexplained reset, hang or fault. Every reset has a reported cause.
- REQ-NFR-11 Any single sensor failure is detected within 0.2 s and handled per §11; there is no silent use of stale data.
- REQ-NFR-12 Every UART error re-arms reception; the console never goes deaf.
- REQ-NFR-13 15 minutes of continuous operation with all features: no buffer overflow, no stack high-water mark below 512 B, no growing counters other than statistics.

### 13.3 Safety

Safety-relevant mechanisms and the requirement that defines each:

| Hazard | Mechanism | Requirement |
|---|---|---|
| Both PWM inputs of a half-bridge pair active | single writer, inactive channel first | REQ-MOT-01/02 |
| Undefined outputs during reset or a firmware fault | EN pull-downs; hard stop in all fault handlers | REQ-FLT-01/02 |
| Driving off a kerb or onto grass | inner ground interlock, never disabled in AUTO | REQ-GND-02 |
| Collision | reflex layer, bypasses planning | REQ-FWD-01, REQ-MSN-05 |
| Runaway from a sign error | runaway detector → EN low | REQ-WHL-04, §11 |
| Lost radio in manual mode | 0.5 s heartbeat | REQ-MSN-03 |
| Firmware hang | IWDG with liveness conditions | REQ-EXE-13 |
| Clock failure | CSS → NMI → hard stop | §4.1, REQ-FLT-02 |
| Battery deep discharge / brown-out | cut-off at 10.0 V; buck minimum input `[VERIFY]` | REQ-BAT-03 |
| Firmware-independent stop | **recommended:** mechanical E-stop in series with both EN lines (decision D-6 of the technical reference) | hardware |

### 13.4 Security

There are no secrets, user data or external services. The only attack surface is the radio link: it is unauthenticated, and REQ-PRO-06 defines the accepted behaviour. No compliance regime applies to the firmware. The regulatory status of the 433 MHz band in Mexico is a hardware/radio decision (open question Q-8), not a firmware requirement.

### 13.5 Observability

The firmware is observable without a debugger: `HELLO` with reset cause and last hard fault; 10 Hz `TELEM_FAST`, 1 Hz `TELEM_SLOW`; events; the 64-entry event log; the capture buffer; the console status commands (`S`, `I`, `EKF`, `VL`, `IMU`, `FAULTS`). The live-expression debug views in CubeIDE remain available. All published module outputs are plain structs, ready to be added to Live Expressions.

---

## 14. Testing and verification

### 14.1 Host unit tests (`test/`, `make test` on the Mac)

Pure modules compile with the host compiler using `-std=gnu11 -Wall -Wextra -Wdouble-promotion -Wconversion -Wshadow -Werror -fsanitize=address,undefined` (REQ-TST-01). The framework is a 50-line assertion header (`test.h`), with no external dependency. Every test names the requirement it covers.

| Test | Covers | Pass criterion |
|---|---|---|
| `t_crc` | proto | `crc16("123456789") == 0x29B1` |
| `t_cobs` | proto | round-trip of 10⁴ random frames 0–101 B incl. all-zero and no-zero; decoder rejects corrupted frames |
| `t_proto_msgs` | §8.4, REQ-TLM-02 | pack/unpack of every message matches the byte offsets of the tables; `CAP_DATA` is packed at `n_max` for each record size (3 × 24 B → 76 B, 5 × 16 B → 84 B) and its payload never exceeds 96 bytes; `TELEM_SLOW` is 35 bytes with `ev_drop` at offset 34 |
| `t_tlm_cap` | REQ-TLM-01/02, REQ-PRO-05, D-80 | capture start/decimation/duration/full stop; `CAP_GET` range clipping; set 0 and 1 record bytes; duplicate window 1 s |
| `t_link` | REQ-PRO-02/04/05/06, REQ-TLM-02/03, REQ-COM-06 | `tlm.c` against stubbed ports: boot HELLO, reply before telemetry in the radio window, duplicates, broadcast STOP, events in the window, `MODE_TEXT`/`#TEXT`, `BIN` on USB, `CAP_DATA` stream with end frame and back-pressure |
| `t_prof` | REQ-PRF-01/02 | x(T) = D within 1e-6 relative for trapezoid and triangle; v continuous; `prof_plan_v0` stops at D from v0 ∈ {0, 0.1, 0.3} |
| `t_whl_law` | REQ-WHL-01..05 | feedforward values equal hand-computed ones; integrator clamps; conditional integration; breakaway switching with hysteresis; detectors fire after exactly 0.6 s |
| `t_drv_move` | REQ-DRV-01/02 | with `sim_plant` (first-order wheels K = 7.6, τ = 50 ms, Coulomb friction, ±10 % L/R mismatch): `D300`, `D1000`, `D5000` end within 2 mm, never reverse; sync max < 3 mm |
| `t_drv_vel` | REQ-DRV-03/04/05 | limits respected; curvature preserved under wheel saturation; reference anti-windup; bumpless mode switches |
| `t_enc_est` | REQ-ENC-05 | synthetic edge trains 5–500 mm/s: DIFF error ≤ one count/period; MT error ≤ 10 % at ≥ 10 mm/s |
| `t_att` | REQ-ATT-01 | synthetic IMU at 6° static pitch converges within 0.5° in 3 s; rejects 0.3 g lateral acceleration (contradicts `att_acc_gate` 0.1: 0.3 g lateral gives \|a\| = 1.044 g, inside the gate; the test uses 0.5 g, OQ-11) |
| `t_ekf_static` | REQ-EKF-01/05/09 | stepped at 50 Hz like `S_CTRL`: 60 s stationary with bias 0.5 °/s + noise: σ_bg < 0.02 °/s after 3 s; heading drift < 0.01° (fails with `F(3,4)` = −dt while `still`: 0.45°, D-36); `still` is set in the first step after `ekf_init` and, with steps of 20 000 µs, the first ZUPT is applied in step 50 (step 51 with a float sum of `dt`, D-41; step 59 with the standstill time started at 0, D-37); P symmetric, positive definite after 10⁶ steps |
| `t_ekf_line` | §7.17 | stepped at 50 Hz: simulated 40 m straight with scale error 0.5 %, gyro bias drift, edge events every 0.5 m: cross-track error < 3 cm; NIS within the 95 % band ≥ 90 % |
| `t_ekf_gate` | REQ-EKF-05 | a 10σ edge outlier is rejected; a 2σ one is accepted |
| `t_ekf_jacobians` | §7.17.2, §7.17.3 | every analytic H and F matches central finite differences to 1e-3 relative; F is checked in IMU mode moving, in IMU mode while `still` (`F(3,4)` = 0, D-36) and in encoder mode |
| `t_ekf_sf_q` | REQ-EKF-03 | one 90° in-place turn at 0.8 rad/s, stepped at 50 Hz and at 200 Hz: `P_θθ` after the turn is equal at both rates within 1 %, and its increase over the same run with `ekf_gyro_sf` = 0 is `ekf_gyro_sf²·ekf_sf_corr·π/2` within 1 % (per radian, independent of the step rate, D-38) |
| `t_ekf_backshift` | REQ-EKF-02 | history entries 20 ms apart on an arc (0.3 m/s, 1 rad/s): the back-shift for a time between two entries is within 2 mm of the true motion; an edge correction of 20 mm applied after the measurement time changes the back-shift by < 0.1 mm (the ring stores `pose − corr`, D-39); a measurement older than 1.0 s is discarded |
| `t_ekf_slip` | REQ-EKF-04 | residual above `ekf_slip_thr` for one 20 ms step: no flag; for two: `slip` set in the second step, one episode counted; the same residual at 5 ms steps: set in the 8th step (n = ceil(`ekf_slip_T`/dt), D-43). In-place turn with `slip` set (`ds_l` = −`ds_r` = d, s = 1): the position variance along the heading grows by `ekf_kd·d·ekf_slip_infl` per step, and by 0 without `slip`; straight with `slip` (`ds_l` = `ds_r`): equal to `ekf_kd·\|Δs_e\|·ekf_slip_infl` (D-45) |
| `t_imu_yaw` | REQ-IMU-05 | yaw-ring arithmetic of §7.11.3 built on the host without the SPI backend, fed with 833 Hz samples: a query 37 ms back is answered, 38 ms back and more than `imu_extrap_max` ahead give `ST_RANGE`; when `\|Ψ\|` passes 8 rad the ring is re-based and the re-base counter increments; the difference of two Ψ read after the same drain equals rate × Δt within 1·10⁻⁵ rad, also after 1000 rad of total turning (D-40) |
| `t_map` | REQ-MAP-01..03 | frame quantities for LINE/ARC; boundary lines; validation catches each rule violation (one test course per rule) |
| `t_nav_line` | REQ-NAV-01 | closed loop with unicycle + first-order wheels: 0.2 m initial offset converges with overshoot < 10 % (ζ = 0.7); steady cross-track error < 2 mm on an ARC (curvature feedforward) |
| `t_nav_final` | REQ-NAV-02 | final stop in the encoder frame is unaffected by an EKF jump of 5 cm injected at 0.2 m before the end |
| `t_nav_turn` | REQ-NAV-03 | 90° turns end within 0.2°, no reversal inside 0.5° (**test asserts 0.35°**, D-75: stiction hunting in the simulated wheel, vehicle check open) |
| `t_gnd` | REQ-GND-01..03 | synthetic height/σ sequences produce the expected classes, debounce, events, side states and interlock |
| `t_lat` | REQ-LAT-01/02 | face fit recovers a 0.5° heading within 0.05° from 250 noisy samples (σ_r 2 cm, span 2 m); notch centre within 1 cm |
| `t_lat_tilt` | REQ-LAT-04..07, REQ-VL-08 | for θ ∈ {13°, 15°, 19°} and roll ∈ {−2°, 0, +2°}: `r_lat` and `z` of a synthetic flat path, edging and wall match the geometry of §7.13.4 within 2 mm; with roll compensation the class of a flat path stays PATH; reach limit and notch threshold behave as specified |
| `t_fwd` | REQ-FWD-01 | d_stop formula; reflex set/clear hysteresis; implausible jumps rejected |
| `t_evd` | REQ-EVD-01..04 | free-set cases: obstacle centre/left/right/full width; edge freeze; waypoint guard |
| `t_msn` | §7.21 | every row of the transition tables of §7.21.2–3 is exercised by a scripted input sequence |
| `t_par` | REQ-PAR-01..05 | every default is inside its range; IDs unique; set/get round trip; flags enforced |

The EKF is designed and verified first in MATLAB/Simulink under `Matlab/ekf_design/`, the reference model for `ekf.c`. The script part has run in GNU Octave; the Simulink model builder has not been executed yet. D-30 (50 Hz against 200 Hz) is confirmed in simulation (0.35 mm RMS difference at the 833 Hz sample rate); the study also produced the corrections D-36 to D-41, D-43 and D-45, each of which has a regression test in the table above.

### 14.2 Software-in-the-loop

`test/sim_vehicle.c` links **all pure modules** with a vehicle model: unicycle kinematics, first-order wheels with friction and backlash, encoder quantisation, gyro with bias and noise, VL53L1X ground sensors over a synthetic course with boundaries and noise. It replays `course_rect10` and the Jardín course (once surveyed) end to end (REQ-TST-02). Pass: course completed, every waypoint estimate within 5 cm of truth, every true waypoint error < 15 cm (both `[VERIFY]`, D-44: the MATLAB Monte Carlo with the §10 defaults reaches 18.0 cm and 17.6 cm), no interlock trip at nominal tracking. Run before every hardware session in phases 3–7. **Phase-3 gate criterion (D-86):** course completed, no interlock trip and no fault at nominal tracking, every true waypoint error < 20 cm; the tighter limits above stay `[VERIFY]`. `make -C test` builds and runs `sim_vehicle` after the unit tests. The existing calibration simulator (`sim/` of `CALIB_README.md`) stays separate.

### 14.3 Hardware-in-the-loop and vehicle tests

| ID | Test | Set-up | Pass | Phase |
|---|---|---|---|---|
| H1 | Tick and clock self-check | bench, USB | 1000.0 Hz ± 0.1 %; clock check OK; `I` prints rates | 0 |
| H2 | Slot timing | firmware self-measurement read with `I` (§5.6, D-32), Debug build: 15 min idle, and a loaded run (`r`, auto print on, 3 × `D1000`, `I`; once with the console on the radio port). Oscilloscope on PC8 optional (the only check of the absolute frequency) | period mean 20.000 ms ± 0.01 % (19998.0–20002.0 µs), max − min < 100 µs, tick ISR ≤ 2 µs, `S_CTRL` ≤ 600 µs, CPU < 50 %, no overruns (REQ-NFR-01..05) | 0, 3, 6 |
| H3 | Regression `D` | floor | `D300`, `D1000`, `D5000` × 10 each: end within 2 mm (encoder), no reversal; same as the old firmware | 0 |
| H4 | Truth of signs | wheels in the air | calibration `C` passes; runaway detector trips when a sign is flipped deliberately | 0 |
| H5 | Faults | bench | each R3/R4 fault injected via a debug command (`FAULTINJ <code>`, Debug builds only) stops within one tick; `Error_Handler` and HardFault paths drive EN low (verified with a scope) | 0 |
| H6 | Calibration chain | floor, vehicle firmware with the normal console and the host tools `tools/straight_scale.py`, `umbmark.py`, `ffit.py` (`PHASE1_CALIBRATION.md`, D-31): straight-line scale, UMBmark 5 runs CW and 5 CCW, feedforward steps (steady state and breakaway), `D5000` × 3. Deferred: `whl_tau_m` (needs 50 Hz capture, phase 2), `odo_backlash_l/r` (phase 5), `whl_ff_u_ref` and `whl_ff_norm_en` (battery divider not wired) | UMBmark return error < 10 mm after correction (every single run); `D5000` × 3 end within 2 mm; defaults committed with the logs | 1 |
| H7 | IMU | bench | DRDY capture rate stable, no gaps, deviation from the ODR documented (D-78; was ± 0.1 %); Allan variance logged; 10-turn spin residual < 0.5° after `imu_gz_scale` | 2 |
| H8 | EKF stationary + pushed | bench, floor | bias converges; hand-pushed 10 m straight: estimate within 10 cm | 2 (week 10) |
| H9 | Ground sensors outdoors (S2 only, D-70) | course, noon + afternoon | classes correct on paving/edging/grass/kerb ≥ 99 % of samples; thresholds recorded | 3 |
| H9b | Lateral tilt test (D-79: S2 only, 15° only, crosstalk with F1/F2; recorded with `VLS`, evaluated with `vls_eval.py`) | test strip or course edge (path, grass, edging), S sensor on a wedge at h = 7 cm | For each θ ∈ {13°, 15°, 19°} and each edge distance D ∈ {15, 20, 25, 30, 40} cm: 1000 samples at rest, once with G1/G4 active (crosstalk, log status and ambient); the same at ±2° roll on a wedge; a post and a wall inside the footprint. Record range, status, signal, spread, class. Pass: on flat path `LATCAL` within ±5 % of `lat_h / sin θ`; class PATH / GRASS / EDGE_UP correct ≥ 95 % when the edge lies between `D_near` and `D_far`; with roll compensation z changes by < 1 cm at ±2°; no false class on bare path. Result: choose the `lat_tilt` default and the maximum usable edge distance, record them in the log | 3 |
| H10 | Reflex | floor, box obstacle | stops before contact at 0.1, 0.3, 0.45 m/s; stopping distance logged | 3 |
| H11 | Telemetry | 15 min, radio at 19200 Bd (both HC-12 modules `AT+B19200`); on failure repeated at 9600 Bd | < 1 % frame loss at ≤ 30 m; link map recorded along the course. Passing at 19200 Bd is the condition for the switch (D-35); otherwise 9600 Bd stays | 4 (week 10) |
| H11b | Telemetry on the bench (D-80) | bench, wheels in the air, USB and radio ≤ 3 m apart, `tools/gs_log.py`; checklist in `PHASE4_TELEMETRY.md` §4 | (1) USB after `BIN`: HELLO, 15 min with 0 frames lost, `TELEM_FAST` 10 Hz, `TELEM_SLOW` 1 Hz, values agree with `S`/`EKF`; `#TEXT` and `MODE_TEXT` return to the console. (2) Radio at 19200 Bd: 15 min < 1 % frame loss, `rx_err` 0; `PING` → `ACK` + `HELLO`, `PARAM_GET`/`PARAM_SET` → `PARAM_VAL` in the next window. (3) `STOP` (own vid and 0xFF) stops a running `D`; `MODE` IDLE/BENCH acknowledged, MANUAL/AUTO `ST_STATE`; a repeated frame is acknowledged, not executed. (4) Events: USB at once, radio inside the window, `ev_drop` 0. (5) `CAPTURE` sets 0 and 1 during `D1000`; `CAP_GET` on USB downloads every record (indices continuous); on the radio `ST_STATE`. (6) `I` with both ports binary: no new `S_CTRL` overrun; `stack_free` ≥ 2048 B. Repeated for the fields that phase 3 adds | 4 (before H11) |
| H12 | Rectangle | 10 × 10 m | closes within 30 cm, waypoint estimates within 10 cm of tape | 3 (week 13) |
| H13 | Manual + failsafe | radio | drives on command; radio off → stops within 0.6 s | 6 (week 14) |
| H14 | Full circuit, no obstacles | course | completes; waypoints within 40 cm | 7 (week 15) |
| H15 | Full system | course, static obstacle | completes; waypoints within 20 cm; obstacle passed by rerouting | 7 (week 16) |
| H16 | Release build | course | H3, H12 repeated with `-O2`; identical behaviour | 7 (week 13) |

### 14.4 Test data

Synthetic data is generated by the host tests themselves (seeded PRNG, deterministic). Recorded vehicle data (captures, logs) is kept under `tools/data/<date>/` with a README naming firmware hash, parameters (`L` dump) and conditions. A recorded log can be replayed through `ekf`, `gnd` and `lat` on the host (`test/replay.c`) to tune thresholds offline (REQ-TST-03).

---

## 15. Implementation order

Each phase ends with a gate. Since D-29 there are two tracks:

- **Host track:** the pure modules (the REQ-ARC-02 list), their host unit tests, the software-in-the-loop simulation, host tools and the MATLAB design work may be developed ahead, in any phase order, as soon as their inputs are specified. Their gate is `make -C test` green, with tests naming the REQ IDs.
- **Vehicle track:** flashing, hardware commissioning and anything that needs the vehicle stay strictly gated, one layer at a time, in phase order. Code from the host track is enabled on the vehicle only in its phase, after the previous hardware gate has passed, behind its `FEAT_*` switch where one exists.

A failed gate is a finding, not a delay to hide. Weeks refer to the 16-week course; 14 Oct 2026 was week 6, 10 Nov 2026 is about week 10. Phase 0 (planned weeks 6–7) is not closed: H3, H3b and the H2 period measurement are open (`PHASE0_COMMISSIONING.md`).

| Phase | Weeks | Content | Gate (all must pass) |
|---|---|---|---|
| **0 — Restructure** | 6–7 | CubeMX target state §4 except phase-tagged peripherals (TIM6 1 kHz, TIM2 1 MHz, TIM1 ARR 8999, build flags). Modules `sys_*`, `par`, `units`, `mot`, `enc` (DIFF), `prof`, `whl`, `drv` (MOVE, TURN_ENC, OPEN, HOLD), `bat`, `com_uart` (IT both ports), `con` with all legacy commands, `app`, `app_isr`. Fault handlers. `test/` with `t_prof`, `t_whl_law`, `t_drv_move`, `t_par`, `t_crc`. | H1, H2, H3, H4, H5. The `D` regression matches the old firmware. Host tests green. |
| **1 — Calibrate** | 7 | Follow `PHASE1_CALIBRATION.md` with the vehicle firmware and its console (D-31): straight-line scale (`odo_m_per_cnt`), UMBmark (`odo_scale_l/r`, `odo_wheelbase`), feedforward (`whl_ks_*`, `whl_kv_*`, `whl_ksb_*`) with the host tools. Enter results as defaults. Deferred: `whl_tau_m` (phase 2), `odo_backlash_l/r` (phase 5), feedforward normalisation (battery divider). | H6. Parameter defaults updated and committed with the calibration logs. |
| **2 — IMU and EKF** | 7–9 | `imu` (LSM6DS3 backend), `att`, `ekf` (prediction, ZUPT, encoder fallback; one step per `S_CTRL` period at 50 Hz, D-30), TIM2 capture, SPI DMA, IWDG, capture buffer (sets 0, 1; **deferred**, needs `tlm`, the 48 KB buffer and the phase-4 protocol, OQ-11). Console `IMU`, `EKF`, `W` with gyro. | H7, H8 (stationary part). `t_att`, `t_ekf_*` green. **Week-8 milestone:** IMU and encoders logged with timestamps. |
| **3 — Sensing and guidance** | 8–11 | `vl`, `gnd`, `fwd` (reflex, governor), edge updates in `ekf`, `map` + `course_rect10`, `nav` (follow, final, turn), `msn` (AUTO without evasion, RECOVER), `drv` VEL mode. Lateral tilt test of S2 (§7.13.4; sensor set D-70). SIL simulation. | H9, H9b, H10, SIL pass on `rect10`, `t_gnd`, `t_fwd`, `t_map`, `t_nav_*`, `t_msn`, `t_lat_tilt` green. **Week-8 milestone** extended by ToF logging. |
| **4 — Telemetry** | 9–10 | `proto`, `tlm` (FAST, SLOW, EVENT), USART1 DMA, port modes, `HELLO`, radio timing, capture sets 0/1 (`FEAT_CAPTURE`, OQ-11). Ground station logging (`tools/gs_log.py`). | H11b, H11. `t_cobs`, `t_proto_msgs`, `t_tlm`, `t_tlm_cap`, `t_link` green. **Week-10 milestone.** The phase-3 fields of the telemetry and capture sets 2/3 follow with phase 3 and repeat H11b (D-80). |
| **5 — Course aiding** | 10–12 | Course survey → `course_jardin.yaml`. `lat` (face, post), landmark updates, backlash model, optional `EST_MT`. Replay tool. | H8 (pushed), H12 (rectangle ≤ 30 cm, week 13 at the latest). `t_lat`, `t_enc_est` green. |
| **6 — Obstacles and manual** | 12–14 | `evd`, `fwd` ROI profile, `AUTO_EVADE`; `MANUAL` via `DRIVE` with heartbeat. | H13. `t_evd` green. **Week-14 milestone.** |
| **7 — Integration** | 13–16 | Release build first in week 13 (H16). Full-circuit runs, tuning with captures, offline optimisation of scale, wheelbase and landmark offsets from recorded runs. | H14 (**week 15**), H15 (**week 16**). |

**Host track per phase (D-29).** Phase 0: `prof`, `whl`, `drv`, `par`, CRC and their tests. Phase 1: the tools `straight_scale.py`, `umbmark.py`, `ffit.py`. Phase 2: `att`, `ekf` (all three variants), their tests and the MATLAB study. Phase 3: `gnd`, `fwd`, `map`, `nav`, `msn`, `drv` VEL mode, `course_gen.py`, SIL, their tests. Phase 4: `proto` and its tests, the ground-station side. Phase 5: `lat`, `EST_MT`, replay tool. Phase 6: `evd`, the `fwd` ROI logic. The vehicle track is everything else in the table (CubeMX peripherals, device modules `imu` `vl` `enc` `mot` `bat` `com_uart` `tlm`, flashing, H1–H16).

**Critical path.** Course survey (phase 5 input, needed early for wheel/caster size and the error budget) → IMU delivery (phase 2) → ground sensors (phase 3). Phases 2 and 3 can overlap if the IMU is late: `FEAT_IMU = 0` runs the EKF in encoder mode, so guidance and mission logic do not wait for the IMU. With two tracks, host-track modules are not on the critical path at all; only their enabling on the vehicle is.

---

## 16. Migration from the current `main.c`

### 16.1 Function mapping

| Current (`main.c`, 10 Oct) | Target |
|---|---|
| `Wheel_t` (`enc`, channels, signs, `ks`, `kv`, `ks_break`, `total`, `mmpc`, `speed`, `integ`, `duty`, `moved`, `kick_ticks`, `fault_cnt`) | split: hardware fields → `enc`/`mot` tables; controller state → `whl_t`; parameters → `par` |
| `Wheel_UpdateEncoder` | `enc_update` (1 kHz accumulation) + speed estimate in `drv_step` input preparation |
| `Wheel_SetDuty` | `mot_set` + `mot_apply` |
| `Wheel_Control` | `whl_step` (without the kick; REQ-WHL-02) |
| `Wheel_Faulty` | `whl` detectors (REQ-WHL-04) + `drv` fault raising |
| `Profile_Eval`, move planning in `Move_Start` | `prof_plan`, `prof_eval` |
| `Control_Tick` (TIM6 ISR, 50 Hz) | `app_ctrl` in the main loop (`S_CTRL`), body in `drv_step` |
| `Move_Start`, `Move_Abort`, phases `PH_MOVE/SETTLE/IDLE/FAULT` | `drv_move`, `drv_stop`/`drv_brake`, `drv` phases |
| `Motors_Stop` | `drv_brake` (normal), `sys_fault_hard_stop` (faults) |
| `Car_Init` | `app_init` |
| `Car_Loop` | `app_loop` |
| `Serial_HandleCommand`, `Serial_Print`, `rx_line`, `line_ready`, `rx_byte`, `rx_byte1` | `con` (per-port line buffers) + `com_uart` (rings, double-buffered TX) |
| `PWM_Setup` | TIM1 ARR 8999 in CubeMX; `mot_init` verifies ARR |
| `#define`s in USER CODE PD | `par_table.h` defaults (converted, Appendix 19.2) |
| `open_loop`, `t_last_rx`, dead-man in `Car_Loop` | `drv` OPEN mode + `con` dead-man per port |

### 16.2 `main.c` after migration

Only these USER CODE blocks contain code (REQ-MIG-01):

```c
/* USER CODE BEGIN Includes */
#include "app.h"
#include "calib.h"
/* USER CODE END Includes */

/* USER CODE BEGIN 2 */
#if APP_CALIB
  htim6.Instance->ARR = 19999U;                  /* 50 Hz for the calibration firmware */
  Calib_Init(&htim1, &htim3, &htim8, &htim6, &huart2, &huart1);
  for (;;) { Calib_Loop(); }
#else
  app_init(&(app_hw_t){ .tim1 = &htim1, .tim2 = &htim2, .tim3 = &htim3, .tim6 = &htim6,
                        .tim8 = &htim8, .uart1 = &huart1, .uart2 = &huart2,
                        .adc1 = &hadc1, .spi1 = &hspi1, .i2c1 = &hi2c1, .i2c2 = &hi2c2 });
#endif
/* USER CODE END 2 */

/* USER CODE BEGIN 3 */               /* inside while (1) */
  app_loop();
/* USER CODE END 3 */

/* USER CODE BEGIN Error_Handler_Debug */
  sys_fault_hard_stop();
  sys_fault_record_hard(F_HARDFAULT, __get_MSP());
/* USER CODE END Error_Handler_Debug */
```

All HAL callbacks (`HAL_TIM_PeriodElapsedCallback`, `HAL_TIM_IC_CaptureCallback`, `HAL_UART_RxCpltCallback`, `HAL_UART_TxCpltCallback`, `HAL_UART_ErrorCallback`, `HAL_UARTEx_RxEventCallback`, `HAL_SPI_TxRxCpltCallback`, `HAL_I2C_MemRxCpltCallback`, `HAL_I2C_MemTxCpltCallback`, `HAL_I2C_ErrorCallback`, `HAL_GPIO_EXTI_Callback`, `HAL_RCC_CSSCallback`) are defined in exactly one file, `app_isr.c`, and dispatch on the instance. In the `APP_CALIB` build, `app_isr.c` forwards TIM6 to `Calib_Tick()` instead (REQ-MIG-02). The `.ioc` handle names above must exist; phase-tagged handles are added to `app_hw_t` when their peripheral is generated.

### 16.3 Migration procedure

1. Tag the current working state in Git (`pre-spec-v1`). Record `D300`/`D1000`/`D5000` results × 10 with that firmware as the regression baseline.
2. CubeMX changes of phase 0 only; regenerate; `git diff`; verify TIM6 and TIM2 values in the generated code.
3. Move code module by module. After each module: build, flash, `D1000`. Keep the old `main.c` code compiled out with `#if 0` until H3 passes, then delete it.
4. Unit tests for each moved pure module before moving the next one.
5. H1–H5. Tag `phase0`.

---

## 17. Dependencies and risks

### 17.1 External dependencies

| Dependency | Purpose | If unavailable |
|---|---|---|
| STM32Cube HAL F4 | peripheral access | none (fundamental) |
| VL53L1X ULD (ST, BSD-3) | sensor init | port of the documented register sequence; hot path is already own code |
| LSM6DS3 breakout (board `[VERIFY]`; or replacement) | heading | `FEAT_IMU = 0`: encoder-heading EKF; accuracy budget then relies on boundary and face updates only |
| HC-12 (or certified replacement) | telemetry, remote control; 19200 Bd since `f126577` (D-51, modules reconfigured 2026-11-17), 9600 Bd fallback (D-35) | USB cable for development; radio required only for the week-10 and week-14 demonstrations |
| Python 3, numpy, pyserial, PyYAML | host tools (course generator, ground station) | — |
| Python 3 standard library | phase-1 tools `tools/straight_scale.py`, `umbmark.py`, `ffit.py` | — |
| Calibration firmware (`calib.c`, `calib.h`, `CALIB_README.md`, `tools/calib_host.py`) | optional; in the repository since D-47 | phase 1 runs on the vehicle firmware with the host tools (D-31); the calibration firmware is a second route; `U`/`A` answer `ERR not available` (divider not wired) |
| Course survey | `course_jardin.yaml`, thresholds, landmarks | rectangle and simulated course only; no AUTO run on the real circuit |

### 17.2 Implementation risks

| Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|
| CubeMX regeneration reverts TIM6/TIM2 values or build flags | high | wrong rates, lost warnings | REQ-PLT-01 diff; boot self-check of tick and clock rates (§5.8) |
| HSE BYPASS without USB fails on battery | medium | no autonomous run | boot clock check reports it; open item O-3 (crystal at X3 or power bank) |
| IMU not delivered before week 9 | medium | late heading aiding | encoder-heading mode; phase overlap |
| I²C bus lock-up by one VL53L1X | medium | blind interlock | non-blocking transactions, timeouts, bus recovery, split buses (REQ-VL-04) |
| Restructuring breaks the working drivetrain | medium | lost week | regression baseline, module-by-module migration (§16.3) |
| `-O2` exposes missing `volatile` late | medium | heisenbugs in week 16 | Release build in week 13 (REQ-ARC-04), REQ-EXE-06 |
| EKF numerical drift in float32 | low | divergence | Joseph form, symmetrisation, health checks (REQ-EKF-05) |
| Half-duplex collisions on the radio | high without timing rules | manual mode looks broken | vehicle as timing master (§8.3) |
| 19200 Bd shortens the HC-12 range (about 5 dB less sensitivity per rate step, `[VERIFY]`) | medium | frame loss at the far end of the course | H11 at 19200 Bd before switching; 9600 Bd fallback (D-35) |
| Thresholds of the ground classifier wrong in sun | medium | grass contact → invalid run | outdoor test at noon and afternoon (H9); live-tunable parameters; replay tool |
| Course furniture moved on exam day | unknown | landmark updates wrong | gate rejects; no fix is the normal case (P3); question Q-7 |
| A single low, tilted lateral sensor sees neither the boundary reliably nor the landmarks (compromise) | medium | no early boundary cue; `LM_FACE`/`LM_POST` lost beyond `D_far` | H9b picks the angle; OQ-10 (second, horizontal sensor per side) |

---

## 18. Open questions and decision log

### 18.1 Open questions that affect the code

*These must be answered before the named phase.*

| # | Question | Owner | Needed by |
|---|---|---|---|
| OQ-1 | **Decided (D-42): LSM6DS3.** Variant: plain LSM6DS3 (confirmed 2026-11-11). **Closed 2026-11-20:** the mounted breakout board reads WHO_AM_I 0x69 over SPI1. Determines the register values of §7.11.1. | team | phase 2 (week 7) |
| OQ-2 | Ground-sensor mounting: height `gnd_h0`, lateral offsets `gnd_y_in/out`, distance ahead of the axle `gnd_x`. | team | phase 3 |
| OQ-3 | Course survey: segment geometry, boundary types and corridor widths, landmark positions, ramp and step (F-1 … F-14 of the technical reference). | team | phase 5 (geometry earlier for wheel size) |
| OQ-4 | Radio: **decided (D-35): 19200 Bd, pending the range test H11 at 19200**, 9600 Bd as fallback. Still open: replace the HC-12 with a certified module? Only §8.3 timing numbers change. | team / professor (Q-8) | phase 4 |
| OQ-5 | May the PC receive telemetry during graded AUTO runs? If not, `com1` stays silent in AUTO (`tlm_period_ms` = 0). | professor (Q-11) | phase 4 |
| OQ-6 | How many vehicles on the course at once? Affects the reflex plausibility gate and the radio channel plan. | professor (Q-6) | phase 6 |
| OQ-7 | Is waypoint accuracy taken per waypoint, as a mean, or as the worst case? Affects `nav_final_dist` and the hold logic only marginally, but decides tuning priorities. | professor (Q-12) | phase 7 |
| OQ-8 | Does the start-heading jig exist? Without it the world frame is defined by placement accuracy (≈ 1°). | team | phase 3 |
| OQ-9 | Will a mechanical E-stop be wired into the EN lines? | team | phase 0 (wiring) |
| OQ-10 | A second, **horizontal** lateral sensor per side (S3/S4, mounted at 25–35 cm for bench faces and posts up to `lat_r_max`) in addition to the tilted S1/S2? The tilted beam reaches only `D_far` (34–73 cm at the test angles) and at 7 cm sees only legs of benches. Costs two more VL53L1X (XSHUT pins, I2C2 addresses, `VL_CFG[10]`, polled). `[DECIDE]` after H9b **Superseded by D-70:** one landmark sensor L1 on top, horizontal, ≈ 45°; no S3/S4. | team | phase 3 (after H9b), before phase 5 |
| OQ-11 | Phase-2 code leftovers: (1) capture sets 0/1 deferred (`tlm`, 48 KB buffer, phase-4 protocol); (2) REQ-IMU-07 "q_θ ×100 on saturation" not wired; (3) §14 `t_att` "rejects 0.3 g" contradicts `att_acc_gate` 0.1 (decide gate or test); (4) `IMU`/`EKF` console commands print one snapshot, "(1 s)" unclear; (5) no roll/pitch mounting-offset parameter (`att` assumes the board level); (6) `[VERIFY]` at first power-up: §7.11.1 register values, `DRDY_PULSE_CFG_G`, CTRL4_C `I2C_disable` (not set), temperature raw/16 + 25 °C, WHO_AM_I 0x69 vs 0x6A, `IMU_AXIS_MAP` identity `[MEASURE]`. See `PHASE2_IMU_EKF.md` | team | phase 2 bench |
| OQ-12 | Consequences of the reduced sensor set (D-70): (1) **decided D-84** (ground interlock: S2 `EDGE_UP`/`DROP` on the right, EKF cross-track limit `gnd_ey_max` for the blind left; placeholder value `[MEASURE]`); (2) observation point and σ of S2 edge events: **decided D-85** (footprint centre at `lat_h / tan(lat_tilt)`, parameter 622, σ = `ekf_sig_edge` placeholder, final values from H9b); **still open:** the path-line offset of D-15 for S2 (0.20 m does not hold, see D-85); (3) L1 geometry for `lat` (45° view: face fit, post notch, reach); (4) L1 distance mode and ROI; (5) found by `t_gnd`: a height step raises the spread `σ_h`, so every transition passes through `GRASS` for up to `gnd_sd_n` samples. Events into an edge class keep the time of the step, events back to `PATH` come ≈ 100 ms (≈ 3 cm at 0.3 m/s) late and with `from = GRASS`. Applies to G1–G4 as well | team | (1), (2) phase 3 before H12; (3), (4) before phase 5 |

### 18.2 Decisions taken in this specification

Each decision has a short rationale. Each can be reversed; the column "To reverse" names what would change.

| # | Decision | Rationale | To reverse |
|---|---|---|---|
| D-1 | Mission, guidance and wheel control in **one 50 Hz slot**; the EKF ran at 200 Hz in version 1.0 and runs in the same slot since D-30 | count-difference speed is right at 50 Hz; no cross-rate inconsistency; guidance bandwidth ≪ 50 Hz | `S_CTRL` divider 5 + `EST_MT` (wheel control and EKF move together, D-30) |
| D-2 | **Unified reference tracking**: every closed-loop mode feeds `(x_ref, v_ref, a_ref)` to the same `whl` controller | one tested controller for D-moves, turns, path following and manual driving | separate speed-only mode (`pos_loop = false` exists) |
| D-3 | **SI units** internally, legacy units only at the console | one unit system for the EKF and guidance; float32 is ample (20 µm at 200 m) | — |
| D-4 | TIM6 at **1 kHz** as the only scheduler; the calibration build forces 50 Hz | encoder snapshots and slot phases need a fast base tick | — |
| D-5 | VL53L1X: lateral sensors on **EXTI** (PA15, PA12) with timestamps, the others **polled** | timing matters for landmarks, not for the ground and forward sensors; saves six pins | GPIO1 of the others on free EXTI lines |
| D-6 | VL53L1X **hot path non-blocking** with own register-level code; ULD only for init | blocking HAL I²C would cost ~25 % of the main loop and violate REQ-EXE-05 | — |
| D-7 | Parameters **in RAM**, no flash persistence; `L` dumps `#define`s | no flash wear or sector-erase stalls; defaults stay reviewable in Git | flash sector 7 with CRC |
| D-8 | **Binary protocol** on the radio, text on USB, both switchable | radio airtime; human console on the cable | — |
| D-9 | Normal stop = **brake** (EN high, duty 0); EN low only in `IDLE`/`FAULT` and hard stops | defined stopping; coast is uncontrolled | — |
| D-10 | IMU through a **backend interface**; LSM6DSV default at 960 Hz, ±500 dps; SPI at 5.6 MHz. **Part and ODR replaced by D-42** (LSM6DS3 at 833 Hz); the interface, range and SPI rate stay | ODR-independent integration | — |
| D-11 | **Final 0.30 m in the encoder frame** (`MOVE_FROM`), target frozen | jump-free stop, reuses the proven `D` end-of-move logic | stop on the EKF estimate |
| D-12 | **Heading frozen at standstill** (zero-rate assumption) | no drift during 10.5 s holds | — |
| D-13 | **NHC not implemented** as an update | already contained in the 5-state process model (technical reference §7.2) | add a lateral-velocity state |
| D-14 | Gyro noise as **q_θ·dt** plus scale-factor term instead of `G M Gᵀ` | equivalent for the θ row; simpler, directly from the Allan variance | — |
| D-15 | Path line placed **0.20 m from the reference edge** (midpoint of the ground footprints) | nominal ground state "edge between sensors" gives continuous edge events | per-segment offset in YAML |
| D-16 | Ground classification uses the **rolling range spread**, not a sigma output | the ULD result has no sigma value | full ST API (+80 KB) |
| D-17 | **ADC polled**, no DMA | one channel at 50 Hz; frees DMA2 S4 | DMA circular if channels are added |
| D-18 | **Kick removed**, breakaway feedforward switching instead | the kick acted per wheel and caused heading errors at start | `KICK` parameters re-added |
| D-19 | Hard-fault record in **RTC backup registers** | survives reset without editing the linker script | `.noinit` section |
| D-20 | Mission frequency **50 Hz instead of 20 Hz** | see D-1 (the EKF follows into the same slot, D-30) | — |
| D-21 | **Phase-0 API adjustments for pure modules.** `par_dump_defines(com_port_t)` becomes `par_format_define(i, buf, n)`, one line per call; PAR_S gating uses `par_set_stationary(bool)`; the `par_set` event is logged by the caller. `drv` returns the drivetrain fault in `drv_out_t.fault` instead of calling `sys_fault_raise()`; `app` raises it. `con_poll()` returns the parsed command; `app_cmd.c` executes it. | `par`, `drv` and `con`'s callers must not depend on `com_uart`/`sys_fault.c` (REQ-ARC-02) so the host tests link; `app` is the only place that moves data between modules (REQ-APP-01) | `par`/`drv` call the system modules directly and the tests stub them |
| D-22 | `whl`: the integrator is cleared **before** it is used when command and reference are both zero (spec §7.8 lists the clear last) | identical to the old `Wheel_Control`; the other order feeds one control tick of stale integrator into a stopped wheel | move the reset below the `u` computation |
| D-23 | `PROBE` (PC8) is high during `S_CTRL` (§5.6, REQ-EXE-11); the tick-ISR toggle of §5.2 step 5 is not implemented | both cannot drive one pin; H2 measures the slot; the tick-ISR time is measured with the cycle counter instead (D-32) | add a second probe pin |
| D-24 | `W<deg>` in phase 0 uses `drv_v_nom` and `drv_t_acc` for the wheels (ω = v_nom / (b/2)) | there is no turn-rate parameter before `nav_turn_w` (phase 3) | `W` takes `nav_turn_w`/`nav_turn_ta` once `nav` exists |
| D-25 | Boot-time platform mismatches (TIM1 ARR ≠ 8999, TIM6 PSC/ARR ≠ 89/999, TIM2 PSC ≠ 89, clock check) all raise `F_CLOCK` (R4) | the catalogue has no code for "CubeMX not regenerated"; the reaction wanted is the same | add `F_PLATFORM` |
| D-26 | The hard-fault record in the backup registers holds the code, MSP and the first 12 stack words raw, not PC/LR | the handler's own prologue shifts the exception frame by an unknown amount, so PC/LR cannot be picked reliably from MSP | naked-asm entry that selects the frame from `EXC_RETURN` |
| D-27 | `main.c` includes `calib.h` only under `APP_CALIB`; the pre-spec code is kept under `#if 0` until H3 passes (§16.3 step 3); `app_hw_t` has `adc1` as `void *` until CubeMX generates ADC1 | `calib.c` was absent when written (now present, D-47); the vehicle build must not depend on it (phase 1 does not need it, D-31) | delete the `#if 0` blocks after H3; type `adc1` when ADC1 exists |
| D-28 | `I` is a chunked console job (`CON_JOB_INFO`). `console.c` stays host-buildable and asks the application for line *i* through `con_info_line()`, defined in `app_cmd.c`. Phase-0 content: version and hash, reset cause, tick rate and CPU, `S_CTRL`/`S_FAST` maxima and overruns, the `S_CTRL` period and tick-ISR line (D-32), boot failures, parameter generation, `odo_m_per_cnt`: five lines, each at most 95 characters (the console line limit). Memory use and the hard-fault record of §9 are not part of it (the record is printed once in `HELLO`) | the four lines are ~230 bytes; the radio TX buffer holds 128, and `com_write` drops a line that does not fit, so only two lines arrived over the radio (REQ-CON-01); verified on the vehicle 2026-11-09 | one `con_printf` per line again, USB only |
| D-29 | **Two-track implementation order** replaces "no phase before the previous gate passes" (§15). Host track: pure modules, host unit tests, SIL, host tools and MATLAB design may be developed ahead in any phase order once their inputs are specified; gate = `make -C test` green with tests naming the REQ IDs. Vehicle track: flashing, hardware commissioning and anything that needs the vehicle stay strictly gated, one layer at a time in phase order; host-track code is enabled on the vehicle only in its phase, after the previous hardware gate, behind its `FEAT_*` switch where one exists. A failed gate is still a finding; phase 0 is still not closed | by the calendar of version 1.0 (14 Oct 2026 = week 6) today, 2026-11-10, is about week 10; phase 0 (planned weeks 6–7) is open because of hardware-side items (H3 baseline, Release build), and the pure modules do not need hardware | the strict serial rule of version 1.0 |
| D-30 | **The EKF runs at 50 Hz as the first step of `S_CTRL`; the 200 Hz `S_EST` slot is removed.** Inputs stay timestamp-based: encoder count differences over the period from the 1 kHz snapshots, and the yaw integral accumulated at 833 Hz (D-42, 960 Hz in version 1.2) and read with `imu_yaw_integral_at()` at the encoder timestamp. `imu_drain()` and `att` stay in `S_FAST`. Consequences: `S_CTRL` budget 600 µs includes the EKF (≤ 300 µs, REQ-NFR-03); pose history 64 entries = 1.28 s; slip detector time-based since D-43 (0.04 s = 2 steps); capture set `EST` 50 Hz, 41 s; yaw ring 32 samples = 37.2 ms covers one 20 ms period | all integration uses timestamps (REQ-EXE-01), so the result does not depend on the step rate; the midpoint error of one step is Δs·Δθ²/24 = 6 mm · (0.02 rad)² / 24 = 0.1 µm at 0.3 m/s and 1 rad/s (5 µm/s, against 63.6 µm per count); one slot and the cross-slot phase rule disappear; the guidance always uses a pose of its own tick. **Confirmed in simulation** (`Matlab/ekf_design/`, 2026-11-11): 0.25 mm RMS position difference between 50 Hz and 200 Hz on identical data (0.35 mm at the 833 Hz IMU rate, D-42), back-shift error ≤ 1.27 mm at both rates; confirmation on the vehicle open (phase 2) | re-add `S_EST` with divider 5 and call `ekf_predict` there (REQ-EXE-03, §5.3, §5.7, §7.17 history size) |
| D-31 | **Phase 1 runs on the vehicle firmware; the calibration firmware is optional.** Phase 1 follows `PHASE1_CALIBRATION.md` with the normal console and the host tools `tools/straight_scale.py`, `umbmark.py`, `ffit.py` (Python 3 standard library only). Covered: `odo_m_per_cnt`, `odo_scale_l/r`, `odo_wheelbase`, `whl_ks_*`, `whl_kv_*`, `whl_ksb_*`. Deferred: `whl_tau_m` (needs 50 Hz capture, phase 2), `odo_backlash_l/r` (phase 5), `whl_ff_u_ref` and `whl_ff_norm_en` (battery divider not wired). §7.27 applies to `APP_CALIB = 1`; the calibration firmware was supplied later (D-47), as a second route | phase 1 must not wait for a teammate's files; the console already provides what the odometry and feedforward fits need (D-27) | use the calibration firmware (§7.27, `CALIB_README.md`, D-47) |
| D-32 | **H2 by firmware self-measurement; race-free sleep in the main loop.** `sys_sched` measures the `S_CTRL` start-to-start period with TIM2 (1 µs; min, max, sum, count; armed by the first start) and the maximum time of the `sys_sched_tick_isr()` body with `DWT->CYCCNT`; `I` prints them (fifth of five lines, D-28), reads with `sys_sched_stats_peek()` and no longer restarts the CPU-load sums; `r` restarts the timing statistics and slot maxima, overrun counters are never reset. `app_loop()` ends with: save and mask interrupts, `if (!sys_sched_pending()) { __WFI(); }`, restore (REQ-EXE-15). New API: `sys_sched_pending()`, `sys_sched_stats_peek()`, `sys_sched_stats_reset()`; `sys_sched_start()` returns `st_t`. Known limits (§5.6): TIM2, TIM6 and the CPU share one oscillator, so the mean shows lost or shifted ticks, not an oscillator error; the ISR time excludes exception entry/exit and the HAL dispatch. Implemented in code 2026-11-10, not yet built for the target nor run on the vehicle | the oscilloscope on PC8 is not always at hand and the question "is the period 20.000 ms with < 100 µs jitter" can be answered by the firmware; TIM2 rather than the cycle counter for the period because the loop sleeps in WFI and the cycle counter is not guaranteed to count during sleep. A plain `__WFI()` after `sys_sched_take()` can lose a tick that fired in between and delay its slots by up to 1 ms (until SysTick or a UART interrupt), violating REQ-NFR-05; found by review, never observed | H2 with an instrument on PC8 only; plain `__WFI()` |
| D-33 | A `CAP_DATA` frame carries at most `n_max = floor((96 − 4) / size)` records: **3** of 24 B (sets 0–2), **5** of 16 B (set 3), not "up to 4". `index` is the first record of the frame. `CAP_GET` is acknowledged, clipped to the recorded range and closed by an end frame with `n` = 0. Capture download is **USB only**; on the radio port `CAP_GET` gets `ACK` (`ST_STATE`) (§7.25 REQ-TLM-02, §8.4) | 4 records of 24 B need 4 + 96 = 100 B, more than the 96 B payload of §8.2, on which the COBS and airtime numbers of §8.2/§8.3 rest. On the radio a full frame is 83–91 bytes ≈ 86.5–94.8 ms, and even one 24 B record (≈ 36.5 ms) does not fit the 55 ms window together with `TELEM_FAST`. The end frame marks the end also when the last data frame is full | raise the payload limit to 100 B (4 × 24 B) and recompute §8.2 (maximum frame 105 B, ≤ 107 after COBS) and §8.3; for radio download send one record per frame in place of `TELEM_FAST` (2048 records ≈ 3.4 min) |
| D-34 | **Event timing on the radio.** `sys_event` entries are queued per port (depth 16; **oldest kept, a new event is dropped when full** and counted in `ev_drop`). USB: drained at once. Radio: drained only inside the vehicle window (§8.3), in the priority pending `ACK`/`PARAM_VAL`, then `TELEM_FAST` (`TELEM_SLOW` every 10th period), then as many `EVENT`s as still fit; the rest wait for the next period; telemetry is never skipped for an event. Text ports print the event as a line; the 64-entry log (`EV`) stays the complete record. `TELEM_SLOW` gets `ev_drop` (u8, offset 34): payload 35 bytes, 42 on the wire ≈ 43.8 ms at 9600 Bd; `ACK` + `TELEM_SLOW` = 54.2 ms ≤ 55 ms. `CAP_DATA` is never sent on the radio; with `FEAT_CAPTURE = 0`, `CAPTURE`/`CAP_GET` are answered with `ACK` (`ST_NODEV`). **Finding `[DECIDE]`:** at 9600 Bd and `tlm_air_max_ms` = 55 no `EVENT` (17.7 ms) fits behind `TELEM_FAST` (40.6 + 17.7 = 58.3 ms), so events leave the radio only at 19200 Bd (D-35) or with `tlm_air_max_ms` ≥ 59 (§8.3). **Decided 2026-11-11:** `tlm_air_max_ms` stays 55; radio events wait until H11 has verified 19200 Bd. Until then events reach the ground station on USB and through the `EV` log only | the old order (`ACK`, events, telemetry) cost a telemetry frame for every event, because one `EVENT` (17.7 ms) plus `TELEM_FAST` (40.6 ms) is 58.3 ms > 55 ms; telemetry at 10 Hz is the contract of the week-10 milestone. Queues stay static and bounded (REQ-COD-01); dropping the newest keeps the cause of a burst | events first (the old order, §8.3); `TELEM_SLOW` back to 34 bytes |
| D-35 | **Planned radio rate 19200 Bd, conditional on the range test.** The binary-protocol phase is planned at 19200 Bd; the switch happens only after H11 passes at 19200 Bd (< 1 % frame loss at ≤ 30 m along the course). 9600 Bd is the fallback and is what the hardware runs today (phase 0). Not above 38400 Bd. Actions, not done: both modules `AT+B19200` with SET low (vehicle `HC12_SET` on PC9; firmware or one-time bench step `[DECIDE]`); USART1 baud changed in CubeMX, never in generated code; ground-station port to match. §8.3 lists the 19200 Bd airtimes (0.5208 ms per byte); `tlm_period_ms`/`tlm_air_max_ms` defaults unchanged. HC-12 statements `[VERIFY]` against the datasheet: over-the-air 15 kbit/s at 4800/9600 Bd, 58 kbit/s at 19200/38400 Bd, 236 kbit/s at 57600/115200 Bd (FU3), about 5 dB less sensitivity per step. (Replaces the "D-11 of the technical reference" wording of earlier text, a different numbering) | halves every airtime and leaves room for events and for a higher telemetry rate (`TELEM_FAST` 20.3 ms instead of 40.6 ms); the over-the-air rate is not the limit; the price is range, hence the condition | stay at 9600 Bd (no change to the airtimes of §8.3 beyond the 35-byte `TELEM_SLOW`) |
| D-36 | **`F(3,4)` = 0 while `still`** (version 1.1 listed −dt unconditionally) | Δθ is forced to 0 at standstill and does not depend on `b_g`; with −dt a θ–`b_g` correlation builds up and every ZUPT moves the frozen heading. MATLAB study finding F-1: 60 s standing gives 0.45° heading drift with −dt, 0.00° with 0 | −dt unconditionally (§7.17.2) |
| D-37 | **`ekf_init` starts with the standstill time at `ekf_still_s`** | the vehicle stands at start; otherwise the first 0.2 s are predicted as motion. Finding F-2: σ(`b_g`) after 3 s 0.0035 °/s instead of 0.0043 °/s | start the timer at 0 (§7.17.4) |
| D-38 | **Gyro scale-factor noise per radian: `Q_θθ += ekf_gyro_sf²·ekf_sf_corr·\|Δθ\|`**, new parameter 521 `ekf_sf_corr` (2π rad, `[DECIDE]`) | `(ekf_gyro_sf·Δθ)²` per step treats a constant scale error as white: the variance depends on the step rate and σ for one 90° turn is 0.027° at 50 Hz and 0.014° at 200 Hz against a true 0.27° (finding F-3). The per-radian form is rate-independent and equals `(sf·Θ)²` for Θ = `ekf_sf_corr`. The value 2π is a modelling choice, not a measurement | `Q_θθ += (ekf_gyro_sf·Δθ)²` (§7.17.2); remove parameter 521 (ID not reused) |
| D-39 | **The pose history stores `pose − corr`** (`corr` = running sum of all measurement corrections); the back-shift is motion only | with raw poses, a correction applied after the measurement time leaks into the back-shift of a delayed measurement (finding F-6: 19.9 mm leak, 0 with the correction). Cost: 3 floats and 3 additions per update | store raw poses (§7.17.1) |
| D-40 | **Ψ is re-based when `\|Ψ\|` > 8 rad** (subtract from all ring entries; no difference across a re-base) | float32 resolution of an unbounded Ψ (finding F-7): the ZUPT bias error grows from 1.9·10⁻⁵ rad/s at Ψ = 0 to 9.4·10⁻⁵ at 100 rad and 8.7·10⁻³ at 1000 rad; the bias convergence limit `ekf_bg_conv` is 3.5·10⁻⁴ rad/s. The threshold 8 rad is a design choice | unbounded Ψ (§7.11.3) |
| D-41 | **Standstill time and ZUPT window in integer microseconds** | a float sum of `dt` is precision-dependent (50 × 0.02f = 0.99999958f < 1.0f): the ZUPT comes one step later in float32 than in the float64 reference (finding F-8) | float accumulation (§7.17.4) |
| D-42 | **IMU is the LSM6DS3, not the LSM6DSV (availability).** Changes: backend `imu_lsm6ds3.h/.c`; ODR 960 Hz → **833 Hz** (the LSM6DS3 has 12.5 … 833 / 1666 Hz, no 960 Hz `[VERIFY]`); yaw ring 32 samples = 37.2 ms (31 periods; was 32.3 ms), sample period 1.2 ms, 0.83 samples per 1 ms drain, 16.7 per 20 ms; WHO_AM_I 0x69 (was 0x70); register map rewritten (CTRL1_XL 0x10, CTRL2_G 0x11, CTRL3_C 0x12, INT1_CTRL 0x0D, OUT_TEMP_L 0x20, OUTX_L_G 0x22, OUTX_L_XL 0x28, STATUS_REG 0x1E); LSM6DSV high-performance mode bit replaced by the LSM6DS3 `HM_MODE` bits (reset value = enabled); no LSM6DSV-specific features (embedded functions, SFLP) were used. Unchanged: ±500 dps (17.50 mdps/LSB), ±4 g (0.122 mg/LSB), SPI mode 3 at 5.625 MHz (max 10 MHz `[VERIFY]`), 1 kHz `S_FAST` drain, TIM2 capture, all `[MEASURE]` defaults. Gyro noise is higher (about 7 against 2.8 mdps/√Hz `[VERIFY]`): `ekf_gyro_nd` default is probably optimistic, the Allan measurement decides; heading accuracy estimates based on the LSM6DSV must be re-checked. **Variant: plain LSM6DS3** (confirmed by the team, 2026-11-11). The LSM6DS3TR-C differs (WHO_AM_I 0x6A, slightly different registers) and is rejected by the probe, which accepts only 0x69. The board (the LSM6DSV board STEVAL-MKI239A is dropped) is `[VERIFY]` | the LSM6DSV is not obtainable; 833 Hz is the ODR closest to 960 Hz, keeps the 1 kHz drain valid and the yaw ring covers one 20 ms period plus 2 ms extrapolation (37.2 ms). 1666 Hz is the alternative: the ring must then hold 64 samples (31/1666 Hz = 18.6 ms would be too short) and the SPI/DMA interrupt load doubles | revert to the LSM6DSV: restore backend and table of version 1.2 (`git show` of the version-1.2 spec), 960 Hz, ring 32. Change to 1666 Hz: ring 64, `imu_odr` in the backend, re-run H7 |
| D-43 | **Slip detector is time-based: `ekf_slip_T` = 0.04 s (parameter 522), 2 steps at 50 Hz**, instead of "3 consecutive steps" | 3 steps at 50 Hz are 60 ms. MATLAB study, 35 slip events above the threshold: 3 steps at 50 Hz detect 27 (delay ≤ 61 ms, ≤ 9.1 mm error before the flag), 2 steps detect 33 (≤ 41 ms, ≤ 6.1 mm), 3 steps at 200 Hz detect 35 (15 ms, 3.1 mm). No false episode at any count, also not at 1 step; at 50 Hz the residual without slip is smaller (0.055 rad/s) than at 200 Hz (0.142 rad/s) because one encoder count weighs less. A time makes the rule independent of the step rate. Simulation only; `[VERIFY]` on the vehicle in phase 2 | "≥ 3 consecutive steps" (§7.17.2); remove parameter 522 (ID not reused) |
| D-44 | **The SIL pass limit "waypoint estimate within 5 cm of truth" is `[VERIFY]`, not met with the §10 defaults.** Monte Carlo of `course_rect10` (N = 10): waypoint estimate up to 18.0 cm from truth, true waypoint error up to 17.6 cm (week-16 goal ≤ 20 cm met, 15 cm missed) | the filter's own σ at the first waypoint is 89 mm cross-track (start heading 0.5° over 10 m) and 60 mm along-track (scale 0.5 %, `ekf_kd`), so 5 cm is outside what the priors allow; 3 of 30 boundary legs produced no edge event. With start heading 0.1°, scale 0.1 %, `ekf_kd` 1·10⁻⁵ m and a boundary on every leg the maximum was 3.3 cm (N = 3). The limit is not changed; what decides is the start jig (OQ-8), the phase-1 scale calibration and the measured `ekf_kd` | — |
| D-45 | **Slip inflation uses the mean absolute wheel travel: while `slip` is set, `σ²_ds = ekf_kd·(\|ds_l\| + \|ds_r\|)/2·ekf_slip_infl`** instead of `ekf_kd·\|Δs_e\|·ekf_slip_infl`. Without slip the term is unchanged (`ekf_kd·\|Δs_e\|`); the mapping along `g` is unchanged (§7.17.2) | in an in-place turn Δs_e ≈ 0, so the old form added no variance for a detected slip (finding F-11). MATLAB study, in-place turn at 0.8 rad/s, one wheel without grip for 300 ms, detected after 41 ms: 13.4 mm position error; σ added by the flag 0.00 mm (old) against 15.8 mm (new, error/σ = 0.85). The five detected in-place events (30 to 300 ms): error/σ 0.32 to 0.85 (old: no σ added). The error lies along the heading (a wheel that spins in place moves the centre along the heading), so the mapping along `g` covers it: across the main axis of the added covariance the error is at most 0.12 mm against σ 0.50 mm. The simulation has no lateral wheel slip; a sideways slide is not covered by this term. With both wheels moving in the same direction the two forms are equal: the straight and arc cases of the study and all runs without slip are unchanged. Simulation only; `[VERIFY]` on the vehicle in phase 2 | `ekf_kd·\|Δs_e\|·ekf_slip_infl` while `slip` (§7.17.2, version 1.4); `mx_slip_abs` = 0 in `Matlab/ekf_design` |
| D-46 | Lateral sensors S1/S2 **tilted down** by `lat_tilt` (test 13° / 15° / 19°, default 19°); ranges converted to horizontal range and height with roll compensation; their ground class is log-only | flush at 7 cm the beam reaches the path only beyond 53 cm; the tilt puts the footprint on boundaries within about 15–35 cm; pitch does not matter because the beam axis is the pitch axis | `lat_tilt` = 0 (horizontal view) |
| D-47 | **The calibration firmware is supplied.** `Challenge_TestHC/Core/Src/calib.c` and `Core/Inc/calib.h` exist (written at the user's request, overriding the old "do not rewrite" rule), with `docs/CALIB_README.md` and `tools/calib_host.py`; `APP_CALIB = 1` builds. Commands `?`, `s` (abort, in the RX ISR via `sys_fault_hard_stop()`), `r`, `odo`, `C` (sign check ±30 % per wheel), `G` (steady state 15–60 %, both directions, 6 s holds), `B` (breakaway 8–34 %, 1 % steps of 1.8 s), `K [pct]` (step at 50 Hz, default 40 %), `L` (reversal: motor-side counts and latency only), `U`/`A` → `ERR not available`. Duty clamp 0.6; stall/sign guard (≥ 35 % duty, no progress 0.5 s → FAULT). Timing counts TIM6 ticks (50 Hz), not DWT (§7.27). `G` and `B` print the vehicle console's status lines so `tools/ffit.py` can read them. D-31 stands: phase 1 runs on the vehicle firmware, this is a second route | phase 1 can use a dedicated firmware where the console route is awkward; D-31 only removed the dependency. Real gear backlash is not observable with motor-side encoders, so `odo_backlash_l/r` stay deferred (phase 5, D-31) | changes to `calib.c` go through review like any other file; not yet run on the vehicle |
| D-48 | **CSS is on in the `.ioc` before its callback exists.** Headless CubeMX drops `RCC.EnbaleCSS`; the team ticked it in the CubeMX GUI before commit `f126577`, so `SystemClock_Config` calls `HAL_RCC_EnableCSS()`. `HAL_RCC_CSSCallback` (§7.3, `F_CSS`) follows in phase 2 (written 2026-11-18 in `sys_fault.c`, not run). Until then an HSE failure reaches `NMI_Handler`: `sys_fault_hard_stop()` (bridge off), `HAL_RCC_NMI_IRQHandler()`, halt; no fault record, looks like a hang | the bridge is off on HSE loss either way, and the `.ioc` already holds its target state | leave CSS off until phase 2 |
| D-49 | **The IWDG init call is not generated.** The `.ioc` has the IWDG (prescaler 32, reload 100) and CubeMX generates `MX_IWDG_Init` (non-static, not in `main.h`), but not its call. `app_init()` starts it last in phase 2 (§5, REQ-EXE-13; written 2026-11-18 as `sys_wdg_start()`/`sys_wdg_service()`, `wdg_enable` 905, not run, D-64) | a started IWDG cannot be stopped; it must run only once `sys_wdg_service()` exists | — |
| D-54 | **The calibration firmware gets the `X` excitation tests for system identification** (2026-11-18, assessment: least-squares identification of longitudinal and lateral dynamics). `X<p> [base_pct] [diff_pct]` (`S` step staircase, `P` PRBS, `N` chirp, `L`/`D` lane changes) runs open loop on the floor and logs duty of both wheels and counts per 20 ms, dumped like K (`calib.c`, `docs/CALIB_README.md` §3). The vehicle firmware is unchanged | 50 Hz logging of the wheel counts needs the CAP timer capture (phase 2); K already records at 50 Hz, so the calibration firmware is the shortest route to identification data now. The K recorder is generalised (both duties, 520 records), not duplicated | add the logging to the vehicle firmware once phase 2 exists |
| D-55 | **`odo_wheelbase` from a rotation test, not from UMBmark; H6 not reached because of the casters** (2026-11-19). UMBmark (10 valid runs, tiled floor) gives 3.1–4.4° over-rotation per corner (P203 0.2108–0.2135), falling over the session; 2 × `W360` / 2 × `W-360` give 1.43° per 90° (P203 0.21926). The extra corner error is caster swing at the start of each leg after a turn: the vehicle turns while the wheels slip, invisible to the encoders, so no odometry parameter can absorb it. P203 is taken from the rotation, the scales from UMBmark (E_d 0.996 in every subset, matching the straight-line ratio 0.9944). Verification with the new values (4 runs): 20–50 mm return error without a caster event, about 300 mm with a caster that hung after a turn (before: 115–1000 mm). The H6 limit (every run < 10 mm) is not met | the odometry must match what the encoders can see; the caster effect is mechanical | caster service and 10 verification runs measured to the mm; then H6 again |
| D-56 | **Phase 2 (IMU, EKF) starts on the vehicle before H6 passed** (2026-11-20, team decision). H6 failed only on caster slip at the start of legs (D-55); straight scale, wheel ratio and effective wheelbase are measured and compiled, and the odometry is good to 20–50 mm on a 2 m square without a caster event. The gyroscope is independent of the casters and is the sensor that observes exactly that error | the remaining H6 gap is mechanical, not an odometry parameter; waiting would not change phase 2 | stop phase 2 on the vehicle until UMBmark and H6 are repeated |
| D-53 | **H3: `sync_max` above 3 mm on reversal and turn accepted for phase 0** (2026-11-17). New firmware `a17bfac`: `D-500` `sync_max` 6.1 mm, `W90` 4.3 and 3.1 mm in 2 of 5 runs (limit 3 mm, §14.3 H3); `W90` L ends 0.04–0.14 mm outside 2 mm. No baseline exists: the old firmware prints no `sync_max` and has no `W` command. Rationale: the excess appears only when the wheels start in a new direction; on `D-500` the old firmware ends further from the target than the new one (R −4.3…−4.6 mm against −1.6 mm), both lose about 4 % ground distance on reversal, and with the casters already aligned backwards the ground distance improves by about 10 mm (team test) — caster swivel and wheel slip, i.e. mechanics, not the phase-0 restructure. Forward series (`D300`, `D1000`, `D5000`) keep `sync_max` 2.3–3.8 mm. Revisit in phase 1 (reverse scale, UMBmark turns) and when the heading controller exists |
| D-52 | **`-Wno-unused-parameter` for the `Drivers` folder only** (2026-11-17, commit `8c4a225`). Debug and Release build `Core/Src` with `-Wall -Wextra -Wdouble-promotion -Wshadow` (§4, REQ-ARC-04). The generated HAL file `stm32f4xx_hal_flash_ex.c` gives three `-Wunused-parameter` warnings (`Banks`) under `-Wextra`; generated code is never hand-edited (CLAUDE.md), so the warning is switched off as a folder setting of `Drivers` in both configurations. User code keeps every warning. Same commission: CubeIDE had no optimisation level for Debug (`-O0`) and `-Os` for Release; set to `-Og`/`-O2` as in §4 (`a17bfac`); the `-O0` builds failed REQ-NFR-01 (tick ISR 2.6 µs, 1.2–1.3 µs after the fix) |
| D-51 | **USART1 runs at 19200 Bd before H11.** Set in the CubeMX GUI by the team before commit `f126577` (deviation from D-35, which switches only after H11 passes). Both HC-12 modules need `AT+B19200` (SET low); the radio checks of phase 0 (HELLO, `p`, `I`, `s` over radio, replug) were made at 9600 and are repeated at 19200 (status 2026-11-17: both modules reconfigured to `AT+B19200`, radio link at 19200 tested per team report; `I` with 5 lines over radio still open in H2). If H11 fails at 19200, the `.ioc` goes back to 9600 (D-35 fallback) | team decision; all §8.3 airtimes halve | stay at 9600 until H11 |
| D-50 | **CubeMX labels are kept as they are:** PA5 `LD2 [Green Led]` (spec `LED`), PC9 `HC12_Set` (spec `HC12_SET`), PA0 `hadc1`. Code uses `LD2_Pin` and the generated names; the spec tables name the logical signal, §4.3 notes the label | renaming in the `.ioc` changes generated defines the phase-0 code already uses, with no gain | rename in CubeMX and in the code together |
| D-57 | **`W<deg>` with IMU: encoder turn (`drv_turn_enc`), then up to 2 correction turns** while the residual `target − Σdψ` ≥ 1.0° (was 0.5°), each with a 0.3 s ramp (D-68; `#define`s in `app.c`, `[DECIDE]`) | §9 says "gyro-controlled" but §7.9 has no gyro turn mode; reuses the proven encoder turn and still ends on the gyro | add a gyro turn mode to `drv` (§7.9) |
| D-58 | **`imu_yaw.c/h` split out of `imu.c`** as a pure file (no HAL) | `t_imu_yaw` runs on the host (REQ-IMU-05, D-40); `imu.c` keeps the SPI/DRDY code | merge back, drop the host test |
| D-59 | **IMU timeout measured from the last DRDY capture, raised as `F_IMU_TIMEOUT` with R1 override** (no AUTO mode yet; R3 would stop BENCH moves). `main` re-kicks one SPI read every `imu_timeout` to restart a latched DRDY (REQ-IMU-06) | the §11 table wants R3 only in `AUTO`; without the re-kick one lost edge would stop the stream for good | R3 once `AUTO` exists |
| D-60 | **Console `r` (`enc_zero`) skips one EKF step** | the count jump would otherwise enter the prediction as motion | none |
| D-61 | **`ekf_odo_t.still` = drive layer HOLD/DISABLED only.** "No count change for `ekf_still_s`" is derived inside `ekf_predict`, and the ZUPT is applied inside `ekf_predict` (as the MATLAB reference, D-30); `ekf_update_zupt` stays public | one place decides standstill; the caller cannot forget the ZUPT | caller passes the combined flag and calls `ekf_update_zupt` (§7.17.4) |
| D-62 | **`ekf_back_at()` added** (from the MATLAB reference): back-shift for a time up to 1.0 s back, `ST_RANGE` beyond that or the ring | §7.17.1 names `ekf_back_t` but no function that builds it from the history | compute the shift in each caller |
| D-63 | **EKF health check also after the predict step:** non-finite state or P_xx > 25 m² → degraded → `F_EKF` | a diverged prediction would otherwise reach guidance for one period | check after the update only |
| D-64 | **The EKF step, `att_init` and the IWDG run in every build, also `FEAT_IMU` 0** (encoder-heading mode, `dpsi` = NAN); `FEAT_IMU` defaults to 0, no `FEAT_EKF` switch. Consequence: firmware from this branch is phase-2 firmware; phase-1 calibration runs keep using the firmware at tag `phase0`/main until H6 passes | without IMU the EKF is the encoder fallback of §7.17; a second switch adds a build variant nobody tests | add `FEAT_EKF` |
| D-65 | **`imu_gz_scale` is applied to ω_z before the temperature term** | the scale comes from the 10-turn spin of the raw rate (H7); the temperature term is an additive bias and must not be scaled | scale after the sum |
| D-66 | **Gyro bias on the real LSM6DS3: `ekf_p0_bg` 0.5 → 5 °/s, and `W` subtracts the EKF bias** (2026-11-20). At rest the board reads 5.3 / −4.6 / −2.4 °/s (x/y/z), inside the datasheet zero-rate offset (±10 °/s) but 5σ of the old initial σ: every ZUPT failed the 3σ gate (d² ≈ 22 > 9), the bias stayed 0, the EKF heading drifted 2.4 °/s and `W90` over-corrected by about 6°. With 5 °/s the first ZUPT is accepted and the bias is learnt in about 1 s (`t_ekf_static`, 2.6 °/s case). The `W` correction (D-57) summed the raw gyro; it now subtracts `x[3]`. `t_ekf_sf_q` pins the old σ so that it still isolates the scale-factor term | the initial σ must cover the sensor's offset spread | none; an IMU with a small offset works with either value |
| D-67 | **IMU settle time and ZUPT bias reopen** (2026-11-20). On the vehicle the first ZUPT after every boot (cold and warm reset) learnt −5.6 / −6.8 °/s while the raw z rate was −2.75 / −2.33 °/s; with σ_bg then at 0.006 °/s every later ZUPT failed the gate. Probable cause: the gyro turn-on transient after configure (LSM6DS3 about 70 ms) inside the first 1 s window. (1) `imu.c` drops all samples of the first 0.5 s after `imu_init` (no attitude, no yaw integral; the EKF runs in encoder mode meanwhile). (2) `ekf.c`: after `EKF_ZUPT_REOPEN` = 5 rejected ZUPTs in a row the bias row/column of P is cleared and σ_bg reset to `ekf_p0_bg`; counter `n_bg_reopen`. Test `t_ekf_static` (wrong first window, true −2.4 °/s: reopened once, relearnt) | a wrongly learnt bias must not lock the EKF out; the reopen also covers a bias step from temperature | none |
| D-68 | **`W` correction turns: tolerance 1.0° and a 0.3 s ramp** (2026-11-20, team decision). With 0.5° almost every `W90` ran both corrections and still ended 0.6° off: the drive ends a move once each wheel is within `drv_pos_tol` (2 mm), which is 1.05° of turn at half the wheelbase (109.6 mm), so a correction below about 1° ends without real motion. Each correction also used the full `drv_t_acc` profile (about 2 s per correction, seen as a late second jerk). `TURN_TOL_RAD` 1.0°, `TURN_FIX_T_ACC_S` 0.3 s for the corrections; the main turn keeps `drv_t_acc`. Corrections between 1.0° and 1.05° are still at the limit of the drive | the angle tolerance must not be finer than what the drive can execute | 0.5° and `drv_t_acc` |
| D-69 | **Gyro x/y bias in the attitude filter; `ekf_zupt_floor` 2·10⁻⁴ rad/s** (2026-11-20). (1) `att.c` integrated the raw gyro: at rest the x/y bias (5.3 / −4.7 °/s) times `att_tau` gave roll 6.7° / pitch −5.1° on a level floor. Through the yaw projection `(w_y sin φ + w_z cos φ)/cos θ` that wrong roll added −0.55 °/s to the yaw rate (learnt into `b_g`: −3.0 °/s against a raw −2.4) and scaled ω_z by cos 6.7° = 0.993 (0.6° on 90°). The 0.5 s start-up window now also averages gyro x and y; that bias is subtracted afterwards and the yaw projection uses the corrected y rate (`t_att`, bias case). The z bias stays with the EKF. (2) With `ekf_zupt_floor` 3.5·10⁻⁵ about 40 % of the ZUPTs at rest were rejected (σ_bg 0.002 °/s against real window scatter); with 2·10⁻⁴ set live: one reopen (D-67), then 44 accepted and 0 rejected. Provisional until the Allan variance of H7 | the vehicle stands at boot (D-37); the floor must cover the real scatter of a 1 s window | none |
| D-70 | **Reduced ToF sensor set (team, 2026-11-21): F1, F2 (front), S2 (right, tilted down by `lat_tilt`), optionally L1 (on top of the vehicle, horizontal, yaw ≈ 45° from +x towards the path) for landmarks. G1–G4 and S1 are not fitted.** All fitted sensors on I2C2. L1 takes the slot of S1 (ID 6, XSHUT PB0, EXTI PA15, 0x36). I2C1 and `XSHUT_G1..4` stay in the `.ioc` unused, so no CubeMX regeneration. `gnd` classifies S2 only (§7.14 note): right side state, edge events from S2; no sensor interlock (OQ-12). H9 applies to S2 | the vehicle carries five VL53L1X, two of them spare; the team mounts F1, F2 and S2, L1 is optional | fit G1–G4 on I2C1 as in versions ≤ 1.11 |
| D-71 | **HC-12 on the vehicle fed from 5 V; both modules P8 (+20 dBm) on CH001** (2026-11-21). Raising the transmit power to P8 on the 3.3 V AMS1117 rail is the case of the technical reference's O-4 (AMS1117 overheated with the HC-12, D-5 recommends the 5 V branch). The module regulates its logic internally, so TXD, RXD and SET stay 3.3 V (PB6/PB7 are 5 V tolerant). A trial on CH003 gave no link although `AT+RX` matched on both modules; a loopback test (FT232RL module, vehicle module with TXD bridged to RXD) passed, CH001 works on the vehicle; CH003 was not pursued. Note: other teams on the default CH001 at 19200 Bd would reach the console | the 5 V branch has the reserve for the transmit peaks; CH001 is the last proven channel | 3.3 V rail and P4 |
| D-72 | **Wheel ratio from straight `D5000` drift, not from UMBmark; H6 still open** (2026-11-21, lecture-room tiles). UMBmark repeated with `FEAT_IMU` 0 (10 runs): single runs 190–494 mm, type B +3.6° per leg (left), type A +0.5° per corner; H6 failed. A straight `D2000` from an aligned start drifted only 22 mm left (1.3°): the legs after a turn add caster error that UMBmark books as type B. 5 × `D5000` (aligned start, casters aligned): lateral offset of the middle 124, 128, 122, 97 mm left (one outlier 14 mm) → the right wheel rolls 0.21 % more per modelled metre; scales 1.00189 / 0.99811 → 1.00084 / 0.99916 (mean kept). Check with the new values, 3 × `D5000`: 21 and 17 mm left, one run 95 mm right (outlier of the same size as the first series, about 100 mm to the right of the rest: a caster event). `odo_wheelbase` unchanged (rotation test, D-55). `odo_m_per_cnt` unchanged: x to the vehicle middle gave +18 mm on 5 m at one length only (offset or scale not separable); all measurements so far are on the smooth lecture-room tiles, the task runs outside on stone tiles: re-check P200 there with the section-4 method | straight drives isolate the wheel ratio from the casters; UMBmark on this chassis measures caster swing | UMBmark values of D-55 |
| D-73 | **VL53L1X run time (2026-11-24): all sensors polled, also S2 and L1; bus faults with R1 override; ULD v3.5.5 for init.** EXTI15_10 is enabled in the `.ioc` and `EXTI15_10_IRQHandler` exists (corrected 2026-11-26: the first version of this entry said it was missing), but `HAL_GPIO_EXTI_Callback` is not implemented, so the data-ready lines PA12/PA15 are wired and unused; S2 is polled like F1/F2 (REQ-VL-02/03: timestamp uncertainty ±`vl_poll_ms`/2 = ±2.5 ms, ≈ 0.8 mm at 0.3 m/s). Three bus recoveries within 1 s raise `F_VL_BUS2` with R1 until `msn` exists (same reason as D-59). ST ULD STSW-IMG009 v3.5.5 in `Core/Src` (`VL53L1X_api.c`, `VL53L1X_calibration.c`, platform layer filled with blocking HAL I2C, 5 ms timeout, init only); its `SetInterMeasurementInMs` computes in `double` once at init (vendor code, exception to §6.1). `vl_imp_ms` = `vl_tb_ms` = 20 ms kept `[VERIFY]` (ULD: inter-measurement ≥ timing budget). ROI: F1/F2 16×16, S2 4×4, L1 4×4 `[DECIDE]` OQ-12. Console `VL` prints one snapshot (as `IMU`/`EKF`) | the EXTI needs a CubeMX regeneration and is only needed for the lateral landmark timing (D-5), not for the ground class | enable EXTI15_10 in CubeMX, read data-ready in `HAL_GPIO_EXTI_Callback` |
| D-74 | **IMU stream `IMUS` and `tools/allan.py` for H7 instead of capture sets 0/1** (2026-11-25). `IMUS` (USB only, about 2 kB/s) prints per `S_CTRL` period the mean body rate of the IMU samples in that window, the time of the last sample (TIM2) and the total sample count; `imu_take_mean()` keeps the window sum in the main loop. `allan.py` (Python 3 standard library) computes the DRDY rate from count and time, the overlapping Allan deviation per axis and from z: `ekf_gyro_nd` = N (σ = N/√τ, 0.1–1 s), `ekf_zupt_floor` = √(σ_z(T)² − N²/T) at `ekf_zupt_T`, `ekf_q_bg` = K² when a +½ slope is visible; refuses below 600 s, with > 1 % missing windows or when the vehicle moved. τ₀ = 20 ms (the 833 Hz white noise above 25 Hz is averaged away; irrelevant for N, B, K) | capture sets 0/1 need `tlm` and `proto` (phase 4, OQ-11); H7 and the noise parameters are needed now | capture set 0 at 833 Hz when `tlm` exists |
| D-75 | **Phase-3 host modules `map`, `nav`, `msn`, `drv` VEL (2026-11-25): implementation choices.** (1) §7.18.4 vs §7.18.5/D-15: the reference-side width of rect10 (0.20 m) is exempt from `w ≥ 0.25`; the other side must hold it. (2) A TURN's "preceded by STOP_AT_END" is met by the WAYPOINT before it. (3) ARC `s` is stateless, correct only for sweeps < π (`shortcut:` in `map.c`). (4) `course_rect10` is a hand-written const table (`course_gen.py` not written). (5) `prof_plan_v0`/`drv_move_from`: final stop from the current speed; if the stop does not fit, brake at `drv_a_stop` and overshoot rather than reverse. (6) Interlock → RECOVER only in DRIVE, FINAL, TURN; reflex only in DRIVE, FINAL; the 0.5 s reflex clear is fwd's own debounce. (7) msn raises no `F_GND_STALE` (no inner ground sensor under D-70); `interlock` input stays `gnd_interlock()` = false (OQ-12). (8) Spec literals without an ID are `#define`s (2.0 m bias length, 2.0 s FINISHED→IDLE, 10 s OBST_WAIT event, 0.15 m/s MANUAL limit with stale fwd, 3 recoveries per segment); no timeout if drv never reports DONE in RECOVER/FINAL. (9) `t_nav_turn` asserts 0.35° instead of 0.2°: in the host rig turns end by the 2 s give-up at 0.27–0.30° (stiction hunting of `whl` at standstill, as D-68). Nothing is wired into `app.c`; `drv_state_name` in `app_cmd.c` has no VEL entry yet | the spec leaves these open or contradicts itself; smallest consistent choice, all covered by host tests | per item; (9): a zero-command hold in `drv` VEL or a relaxed REQ-NAV-03 after the vehicle check |
| D-76 | **Phase-4 packages 1–3 (2026-11-25): `proto`, pure part of `tlm` (`tlm.h`, `tlm_pure.c`), `tools/gs_log.py`; implementation choices.** (1) `proto_encode` takes the vid from `com_vid` (§7.24 signature), `proto_encode_vid` with an explicit vid for tests; the receiver's vid is set by `proto_rx_init`/`proto_rx_set_vid` and the app must call the latter after a `PARAM_SET` of `com_vid`. (2) `#TEXT` is accepted with CR or LF (console terminators). (3) Size limits: decoded frame > 101 B or encoded > 103 B is dropped (the real COBS maximum is 102 B before the delimiter). (4) Extra drop counters `runt` (< 5 B) and `overrun` (frame while one is pending) besides REQ-PRO-03; which of them `rx_err` in `TELEM_SLOW` sums is decided in package 4. (5) `ev_drop` is the sum over all port queues (one event dropped on two full queues counts 2); `tlm_ev_push` takes a mask of the ports in `BINARY` mode, so a text port never queues or drops. (6) `TELEM_SLOW` in the period with `period_no % 10 == 9`; a period that carries `HELLO` sends no telemetry (§8.3), so that slow frame is skipped. (7) The 5 ms guard (`[VERIFY]`, §8.3) and the 30 ms uplink limit are fields of `tlm_cfg_t` filled with the spec values, not parameters (no §10 row); a parameter for the guard is proposed before H11. (8) `gs_log.py`: a vehicle period starts after ≥ 30 ms of silence; a forward `seq` jump > 128 counts as a reset/reorder, not as loss, HELLO resyncs; exit status 3 at ≥ 1 % loss excluding resets (H11) | the spec leaves these open; smallest consistent choice, each covered by `t_cobs`, `t_proto_msgs`, `t_tlm` or the `gs_log.py` selftest; reviewed by a second agent (34 of 38 mutants killed, the two real gaps fixed) | per item |
| D-77 | **IMU glitch filter** (2026-11-25). The H7 standstill log showed 31 y and 16 z samples in 1524 s (0 on x) with about +17 000 LSB (+300 °/s) on one axis, one sample each: corrupted reads, not motion (only axes with a negative rest value are hit). A gyro sample whose raw value differs from the last accepted one by more than `imu_jump_max` (P405, 100 °/s) on any axis is dropped before `att` and the yaw integral and counted (`IMU` shows `glitch`); after 3 rejections in a row the sample is accepted as the new reference, so a real change cannot lock the filter. Pure helper `imu_glitch_reject` in `imu_yaw.c`, test in `t_imu_yaw`. The SPI clock stays at /16 (team decision: short direct wires); the cause is still open | each z event added about +0.35° to the yaw integral and spoiled one ZUPT window; the vehicle cannot change its rate by 100 °/s within 1.2 ms | `imu_jump_max` = 10 (filter effectively off) |
| D-78 | **The measured DRDY rate of 820.85 Hz (−1.46 % against the nominal 833 Hz) is accepted** (H7 standstill log 2026-11-25, rate from the board's sample counter and TIM2 over 2226 s). The H7 rate criterion becomes: rate stable over the log, no gaps in the sample stream, deviation from the nominal ODR documented; instead of ± 0.1 % | the rate is a property of the LSM6DS3 internal oscillator; all integration uses TIM2 timestamps of the DRDY edges (REQ-IMU-01), so the deviation has no effect; the yaw ring (32 samples = 39 ms at 821 Hz) and `imu_timeout` (20 ms) still fit | ± 0.1 % with an external clock for the IMU |
| D-79 | **S2 is mounted at a fixed 15° (team, 2026-11-26); `LATCAL` for S2; console stream `VLS` and `tools/vls_eval.py` for H9b/H9.** `lat_tilt` default 0.262 rad. H9b runs at this one angle instead of 13/15/19° (the bracket is fixed); crosstalk is checked with F1/F2 ranging instead of G1/G4 (not fitted, D-70). `LATCAL` (REQ-VL-10) takes the median of the valid S2 ranges over 1 s from the command (up to 64) and prints `asin(lat_h / r_med)` next to `lat_tilt` and the roll; it does not change the parameter. `VLS [label]` (USB only) prints every S2 result with `h = r·sin(lat_tilt + roll)` and the `gnd` class; `vls_eval.py` gives per run the flat-path deviation (±5 %), z = lat_h − h, status and class shares, and checks `--expect LABEL=CLASS` against 95 % (H9b) or 99 % (H9). At 15° and `lat_h` 7 cm: beam axis meets the path at 26.1 cm, footprint 16.9–53.2 cm, flat slant range 270 mm (§7.13.4 table) | the 1000-sample runs of H9b need a recording; capture set 3 (§7.25) comes with phase 4 | three brackets 13/15/19° and H9b as written; capture set 3 instead of `VLS` |
| D-80 | **Phase-4 vehicle part ahead of the phase-3 hardware gates; bench gate H11b; implementation choices** (team, 2026-11-26). Packages 4–6 of `PHASE4_TELEMETRY.md` are written on `phase4-telemetry`, which holds phase 2 but not phase 3. (1) Gate: phase 4 gets H11b (protocol on the bench, no course needed) before H11; H9, H9b, H10 do not block it because the telemetry needs no ToF or guidance layer. (2) Phase-3 content follows when the branches meet and repeats H11b for it: `TELEM_FAST` `mode`/`state` from `msn` (until then `mode` is IDLE 0, BENCH 1, FAULT 4 in `msn_mode_t` numbering, `state` 0), `seg`, `wp`, `e_y`, `gnd` (both sides `GND_UNKNOWN`), `fwd` (255), flags reflex, interlock, evade, VL ok, manual timeout (0); `TELEM_SLOW` `vl_alive` 0 and `sens` bit 2 (course) 0; `HELLO` `course` empty and feature bit 1 (VL) 0; capture sets 2 (`NAV`) and 3 (`VL`) answer `ST_NODEV`; `MODE` MANUAL/AUTO `ST_STATE`, `DRIVE` ignored without a reply (phase 6). (3) Capture set 1 `bg` in 1e-5 rad/s instead of 1e-6: the H7 bias of −2.4 °/s (−0.042 rad/s) saturates i16 at 1e-6 (±0.033 rad/s); now ±0.33 rad/s. (4) USART1 RX: circular DMA read up to NDTR in every `com_uart_poll` (1 kHz), no IDLE-line interrupt (REQ-COM-04): the poll already sees every byte within 1 ms and 256 B last 133 ms at 19200 Bd. A UART error aborts the DMA reception; the error callback re-arms it at index 0 (REQ-COM-05). (5) `rx_err` = radio frames dropped for COBS, CRC, size, runt or overrun, plus UART errors of USART1; frames with another vid are not errors (D-76 item 4). (6) Text output (`con_printf`) to a port in `BINARY` mode is dropped, not wrapped in `TEXT` frames; events are not printed on text ports either (§7.25): the 64-entry `EV` log and the existing console replies remain. `BIN` writes one 0x00 after its confirmation line, so the receiver drops the text as one bad frame and decodes the `HELLO` that follows. (7) Radio reply slot: one per period; a second command in the same period is executed, its reply replaces the first one's. A duplicate (REQ-PRO-05) repeats the reply of the original only if it had one (`DRIVE` has none). (8) `MODE_TEXT` on the radio switches after its `ACK` has gone out in the next window; on USB at once. (9) CAP_DATA stream on USB: one frame per `S_FAST` pass and only while the TX buffer keeps room for that frame plus a `TELEM_SLOW`, so telemetry is not dropped during a download. (10) `stack_free`: RAM between the heap reserve and the stack is painted at boot, S_SLOW counts the untouched words from the bottom (≈ 0.3 ms per second). (11) Console `CAP <set> <decim> <s>` exists; `CAPDUMP` (§9) is not written, the download is `CAP_GET` with `gs_log.py --cmd CAPGET=0,65535` (CSV `cap_wheel.csv`, `cap_est.csv`). (12) The 5 ms guard stays a constant: the PC applies it (`gs_log.py`), the vehicle only uses it for the window check. | the user asked to finish the telemetry now; items (2)–(12) are the smallest consistent choices where §7.22, §7.25 and §8 are silent or cannot be met on this branch; covered by `t_tlm`, `t_tlm_cap`, `t_link`, `t_con` and the `gs_log.py` selftest | (1) back to H11 alone; (3) back to 1e-6 if the bias is calibrated out before the EKF; (4) IDLE interrupt if the poll rate drops; (6) `TEXT` frames on USB |
| D-81 | **Temperature guard before the temperature model (REQ-IMU-03), and the coefficient fit in `allan.py`** (2026-11-27). The H7 log of 2026-11-26 showed corrupted temperature readings (−33 °C, 1279 °C), the same byte corruption as D-77. With `imu_tc1/tc2` ≠ 0 every such reading would put a step into ω_z. A reading outside −40…85 °C is always replaced by the last good one; a step > 1 K against it is replaced up to 3 times in a row, then accepted (`imu_temp_reject` in `imu_yaw.c`, `t_imu_yaw`; counted in `glitch`). `allan.py` drops corrupted readings with the same rule and fits ω_z = c0 + c1·ΔT + c2·ΔT² (ΔT = T − 25 °C; linear below 5 K span, nothing below 2 K) with standard errors, and prints `P400`/`P401` as an increment to the values active during the log. `imu_tc1/tc2` stay 0 until a warm-up log from cold gives a span ≥ 2 K | the die temperature changes by far less than 1 K per 1.2 ms; the model is useless while corrupted readings reach it | no guard, keep `imu_tc1/tc2` = 0 |
| D-82 | **Live SPI1 prescaler for the corruption A/B test** (2026-11-27). Byte corruption on the IMU read persists (D-77, D-81: 0.2 % of the samples, temperature and gyro y/z high bytes). `imu_spi_div` (P406, default 16 = 5.6 MHz, as before) sets the SPI1 prescaler at run time without a CubeMX regeneration: `imu_drain` compares `imu_spi_br_bits(P406)` (pure helper, `t_imu_yaw`) with the applied code and, with interrupts masked and no DMA transfer in flight (`s_busy` false), clears SPE and writes the BR bits; `HAL_SPI_TransmitReceive_DMA` sets SPE again on the next read. Anything but a power of two 2…256 is ignored. The counters are split: `IMU` line 2 shows `glitch G/T spi D` (G gyro rejections D-77, T temperature rejections D-81, D applied divider). Procedure in `PHASE2_IMU_EKF.md`. If T drops to about 0 at /64, /64 is kept (burst 86 µs instead of 21 µs, far inside the 1.2 ms period) and the default changes | the cause is open; the SPI clock is the cheapest variable and a reflash per setting would blur the comparison | recompile with another `BaudRatePrescaler` in CubeMX (regeneration, one setting per flash) |
| D-83 | **Forward reflex in `BENCH` for H10, before `msn` is wired** (2026-11-28). (1) `app.c` feeds every new F1/F2 result to `fwd_on_meas` in `S_FAST` and calls `fwd_step` in `S_CTRL` after `gnd_step` with the mean measured wheel speed. (2) New parameter 637 `fwd_reflex_bench` (default 0, like 620 `gnd_interlock_bench`): with 1, `fwd_reflex()` during a forward `BENCH` move (`D<mm>` or open loop, mean speed > 10 mm/s; turns and reversing are not affected) calls `drv_brake()`, logs `EV_REFLEX` (arg: filtered forward range in mm) and prints `REFLEX v= r= d_stop=`; at rest it prints `REFLEX STOP r0= r=` (range at the brake and at rest, the H10 stopping distance) and `BENCH` ends. (3) `F_FWD_STALE` and the speed governor stay unused until `msn` runs (`AUTO`/`MANUAL` only). (4) When `msn` is wired, its `BENCH` case takes over this rule and the code in `app.c` goes — **done, D-87**. | H10 needs the reflex on the vehicle at 0.1–0.45 m/s, but `msn` (where REQ-FWD-01 acts) is not wired and `MANUAL` is capped at 0.40 m/s; default 0 keeps `BENCH` as specified, so calibration runs near walls or with a low sensor seeing the floor are not stopped | H10; until `msn` is wired |
| D-84 | **Ground interlock replacement for the reduced sensor set (team, 2026-11-28; OQ-12 (1)). Amended by D-101** (expected raised edges on surveyed boundaries; right-side cross-track bound at `w_right` + `gnd_ey_max` there). Right side from S2: `gnd_side(GND_RIGHT)` is `GND_FAR` on `PATH`, `GND_NOMINAL` on `GRASS`, `GND_TOO_CLOSE` on `EDGE_UP` or `DROP`; `gnd_interlock()` is true when a side is `TOO_CLOSE`. The left side has no sensor: `msn` adds an EKF cross-track limit, new parameter 621 `gnd_ey_max` (default 0.15 m, `[MEASURE]` placeholder; the vehicle half-width is 0.175 m and the reference boundary of D-15 lies 0.20 m from the path line): \|e_y\| of the estimate against the current LINE/ARC above it, while in `AUTO_DRIVE`, `AUTO_FINAL` or `AUTO_RECOVER`, sets the interlock input and marks the tripped side (e_y > 0 left, e_y < 0 right) so that `AUTO_RECOVER` moves away from it. Reaction is the interlock reaction of §7.21.3 (`AUTO_RECOVER`, 3 per segment, then `F_GND_INTERLOCK`). The limit acts on the estimate, whose σ_perp can reach 9 cm early on a course (D-44), and not in `MANUAL`/`BENCH` (no segment). Known limit: on a reference boundary of kerb or edging type the nominal state puts `EDGE_UP` in the footprint, so such a boundary needs `BND_GRASS`-like placement or a later refinement | one footprint cannot tell `NOMINAL` from `TOO_CLOSE` by position; a height step or a drop inside the footprint is the unambiguous case, the estimate covers the rest | interlock input false (D-75 item 7) |
| D-85 | **Observation point and σ of S2 edge events (team, 2026-11-28; OQ-12 (2)).** `msn_aid_edges()` (pure, `msn.c`) applies every `gnd` edge event in `AUTO` after `ekf_predict`: `ekf_back_at(t_event)`, `ekf_update_edge` against the right boundary of the current LINE (`map_boundary`, side −1) with the footprint at the body point `(lat_x, −(lat_y + D_obs))`; skipped within `ekf_edge_skip` of the segment start (this includes the first 0.25 m after a TURN, which is a segment start) and end, outside `AUTO`, without a right boundary, or older than the 1.0 s history. `D_obs` = parameter 622 `gnd_edge_d`, default 0 meaning the beam axis on the path, `lat_h / tan(lat_tilt)` (0.261 m at 15° and 7 cm); sensor position parameters 650 `lat_x` (0.0) and 651 `lat_y` (0.175 m), rows that existed in §10.4. σ is the existing 513 `ekf_sig_edge` (0.02 m) as placeholder; no second sigma parameter because `ekf_update_edge` takes none. Both are `[MEASURE]`, final values from H9b. **Contradiction found:** D-15 puts the path line 0.20 m from the reference edge (midpoint of the G footprints), but S2 at `lat_y` = 0.175 m with a footprint centre 0.261 m out sees the boundary only when the path line is `lat_y + D_obs` = 0.436 m from it; at 0.20 m the boundary lies inside the sensor's blind zone and S2 never sees `PATH` beside it. `course_rect10.c` is not changed (the physical course placement is the team's decision); the SIL (D-86) uses the S2 placement | edge events are the only lateral aiding before phase 5; the footprint centre is the only point the beam geometry defines, the real transition point comes from H9b | observation point from H9b (set 622) |
| D-86 | **SIL gate criterion for phase 3 and its world model (team, 2026-11-28).** `test/sim_vehicle.c` (REQ-TST-02) runs `course_rect10` through `msn` in AUTO in the `S_CTRL` order of §5.3 and passes when the course is finished, no interlock trip (`AUTO_RECOVER`) and no fault occurs at nominal tracking, and every **true** waypoint error is < 20 cm. It prints the estimate error and the true error per waypoint; the 5 cm / 15 cm limits of §14.2 stay `[VERIFY]` (D-44). Seed fixed (12345; another one as argument), one run without and one with a box on leg 1 (reflex stop without contact, box removed after 15 s, course completed). World (all values SIL assumptions, none measured): true metres per count +0.3 %, wheelbase +0.5 %, start heading +0.5°, gyro bias 0.3 °/s, gyro scale +0.1 %, noise density `ekf_gyro_nd`; boundary placed 1 cm off the map; S2 path range noise 4 mm, grass range noise 40 mm (σ_h ≈ 10 mm, `gnd_sd_grass` is 8 mm), footprint centre at the true boundary with 5 mm hysteresis; forward sensors with 5 mm noise. The reference boundary of the course copy sits at the S2 placement `lat_y + D_obs` (D-85), not at the D-15 0.20 m of `course_rect10.c`. Wheel backlash and roll are not modelled. Results with these values: estimate and true waypoint errors 10–17 cm (estimate and truth agree within 1 cm: the error is the unobserved start heading and the along-track scale, both outside the reach of edge aiding; landmarks come with phase 5). **Finding:** the interlock of D-84 reacts to the raw `DROP`/`EDGE_UP` classes; with grass range noise of 70 mm (σ_h 18 mm) the course trips it twice, and with 40 mm one of eight seeds trips it once (`EDGE_UP` from a quiet window with a low sample), so the grass scatter measured in H9 decides whether the interlock needs a persistence time | the phase-3 gate needs a number the team can accept now; the world values stand in for H9/H9b until measured | 15/5 cm limits of §14.2 once the priors allow them |
| D-87 | **`msn` wired into the vehicle app; console `MODE MANUAL`, `MODE AUTO`, `RUN`, `M` (team, 2026-11-28; vehicle track, not run on the vehicle yet).** (1) `msn` owns the mode: `app_mode_t` and `g_app.mode` are gone, `S_CTRL` runs `ekf_step` → `msn_aid_edges` → `gnd_step` → `fwd_step` → `msn_step` (`msn_run` in `app.c`: reset pose, fault raise, `msn_apply`, events) → `drv_step`, as in §5.3; `msn_in_t` is filled once per tick (EKF output, `sig_perp`, `s_enc` from the counts, gnd side states and interlock, fwd reflex/stale/`v_limit`, the `drv` event of the previous tick, battery, fault reaction and mask, `FEAT_IMU`/`imu_alive`, `FEAT_VL`/F1, F2, S2 fresh within `vl_timeout`). `F_FWD_STALE` and the speed governor are live in `AUTO`; `F_IMU_TIMEOUT` is R3 in `AUTO` (msn, §11). (2) BENCH commands keep their behaviour: the `drv` call of `D`/`W`/open loop runs at once, `msn` goes to `BENCH` at the next tick (`bench_motion`: its entry HOLD does not cancel the move); after the move `stopping` → EN low at once and request `IDLE`; motion commands are refused in `MANUAL`/`AUTO`. (3) D-83 item 4: the `BENCH` reflex rule (parameter 637) moved into the `BENCH` case of `msn` with the same behaviour and text (`REFLEX v= r= d_stop=`, `REFLEX STOP r0= r=`, `EV_REFLEX`, BENCH ends at rest); `reflex_bench()` in `app.c` removed. (4) Console: `MODE MANUAL`, `MODE AUTO` (start refusal printed with its reason, a second `MODE AUTO` after `STOP` resumes), `RUN` = `MODE AUTO`, `M <mm/s> <mrad/s>` (§9 unit form; enters `MANUAL` from `IDLE`); `CMD_UNAVAILABLE` removed. §9 said "console dead-man 2 s" for `M`, REQ-MSN-03 says `msn_man_timeout` 0.5 s: 0.5 s is implemented, `M` must be repeated at 2 Hz or faster. No binary protocol (`DRIVE`, B1) on this branch; it lives on `phase4-telemetry`. (5) New event codes `EV_STATE`, `EV_WP_ARRIVED`, `EV_WP_DONE`, `EV_FINISHED`, `EV_MAN_TIMEOUT`, `EV_OBSTACLE`, `EV_START_REFUSED` (REQ-MSN-06); `EV_MODE` carries the `msn_mode_t` value (FAULT is 4, was 2); `drv_state_name` has a `VEL` entry. **Open:** `F_GND_STALE` for S2 (REQ-GND-04, D-75 item 7: the interlock of D-84 is blind with a stale S2) and R3 for `F_VL_BUS1/2` in `AUTO` (`vl.c` still raises R1) are not implemented | the vehicle track needs `AUTO`/`MANUAL` for H12/H13; one mode machine instead of two; the stale-S2 stop could trip on invalid grass statuses, so it waits for H9 data | separate app mode machine (phase-0 form) |
| D-88 | **Phase-3 fields in `TELEM_FAST`/`TELEM_SLOW` and names in `gs_log.py`** (2026-11-29; D-80 item 2, part 1). (1) `mode`/`state` are `msn_mode_t`/`msn_state_t`; `seg` is the current segment (saturated at 255); `wp` is the ID of the next `WAYPOINT` from the current segment on, 255 = none. (2) `e_y` is nav's last follow value in `AUTO`, 0 otherwise. `gnd` carries `gnd_side()` left/right (left stays `UNKNOWN` under D-70). `fwd` is the smaller filtered F1/F2 range, 255 when both are free or unknown. (3) Flags: reflex = `fwd_reflex()`, interlock = `gnd_interlock()`, VL ok = F1, F2 and S2 present and fresh (`vl_timeout`), manual timeout in `MANUAL`; evade stays 0 until `evd` (phase 6). (4) `TELEM_SLOW`: `vl_alive` bit i = sensor i present and fresh; `sens` bit 2 = course valid. (5) `gs_log.py` names modes, states, flags, ground side states, start refusals, events and faults; `EV_MODE`, `EV_STATE` and `EV_START_REFUSED` are decoded; a `TELEM_FAST` with a new mode or state prints one line; the selftest compares the tables with `msn.h`, `gnd.h`, `sys_fault.h` and `tlm.h`. (6) `DRIVE` in `MANUAL` calls `msn_manual(v·10⁻³, w·10⁻³, t_rx)`; in other modes it is ignored (§3 mode table), no reply. Still open from D-80 item 2: capture sets 2 and 3 | the spec leaves `wp` without a "none" value and `e_y` outside AUTO undefined; the other fields follow §8.4 directly | H11b |
| D-89 | **Capture sets 2 `NAV` and 3 `VL`** (2026-11-29; D-80 item 2, part 2, closes it). (1) Set 2 is recorded in `S_CTRL` after `drv_step` from nav's last values (`s`, `e_y`, `e_psi`, `v_ref`, `w_ref`) and msn's `y_off`, `seg`, `state`; outside `AUTO` the nav values are the last ones of the previous run, `state` tells which. (2) `gnd`: nibble 0 holds the S2 class, nibbles 1–3 stay 0 under D-70 (the 4 × 4-bit layout was made for G1–G4). (3) Set 3 is recorded once per new result of every fitted sensor (F1, F2, S2, L1), in `S_FAST` where the result is consumed. `signal` and `ambient` both in 1/8 kcps (§7.25 gave `kcps/8` for `signal` and no unit for `ambient`); `range` saturates at 65535 mm; `h` = r·sin(`lat_tilt` + roll) for S2, 0 for the horizontal sensors; `class` = S2 ground class, 0 for the others. (4) `CAPTURE` of set 3 is `ST_NODEV` with `FEAT_VL` = 0. `gs_log.py` writes `cap_nav.csv` and `cap_vl.csv` | the spec left the unit of `ambient`, the meaning of the 4 class nibbles under D-70 and `h` for non-tilted sensors open | H11b |
| D-90 | **Landmarks are the waste bins only; L1 horizontal and perpendicular to the right (team, 2026-11-29; closes OQ-12 (3), (4) partly).** (1) The only landmarks on the course are the waste bins on the right side of the path, faces about 2 m long, less than 0.5 m from the path line; they are `LM_FACE` with `side = −1`. `LM_POST` stays in the code (REQ-LAT-02) and has no entry on the course. (2) Landmark sensor is **L1**, mounted on top, **horizontal, looking perpendicular to the right** (body −y). `lm_yaw` (683) is retired (never reused); position `lm_x`, `lm_y` (680, 681, body frame, signed, `[MEASURE]`), height `lm_h` (682) below the bin top. §7.15 applies with the view vector `u_s = (0, −1)` from (`lm_x`, `lm_y`); `lat` reads L1 only, S2 is not a landmark sensor any more. REQ-LAT-04 reduces to `r_lat = r·cos φ` (tilt 0), REQ-LAT-05 to `lat_r_max` (no `D_far`), REQ-LAT-06 is unchanged; REQ-LAT-07 stays with S2 in `gnd`. (3) Each bin gives `LAT_HEADING` and `LAT_FACE_RANGE` (cross-track and heading, REQ-LAT-01); otherwise the vehicle runs on dead reckoning plus the S2 edge updates of D-85, which stay on. (4) **S2 masking:** within `lat_gnd_mask` (674, 0.5 m `[MEASURE]`) of a usable landmark window, S2 samples are not given to `gnd` (no class, no interlock, no edge event), because a bin face beside the vehicle reads `EDGE_UP` and would trip the interlock of D-84. (5) L1 distance mode and ROI stay `[DECIDE]` (OQ-12 (4)); the bins must lie within `lat_r_max` and be taller than `lm_h` plus the spot radius | the bins are long, near and solid, so one horizontal fit gives cross-track and heading, the two errors the SIL shows (D-86); a horizontal L1 needs no new geometry; the tilted S2 sees a face only within about 0.26 m and then as a ground step | L1 at 45° with a new face-fit geometry (OQ-12 (3)) |
| D-91 | **First vehicle readings of the phase-3 sensors (bench 2026-11-29, on `6f69484`): per-unit range offset, measured `lat_h`, sunlight on S2.** (1) F1 and F2 are mounted identically; against a box at 20/30/40/50 cm F1 read −2/−1/+2/−13 mm, F2 −19/−18/−16/−24 mm, a constant F2 deficit of about 17 mm (the common −1 to −2 cm at 50 cm is taken as a reference error). A per-unit offset is added in `vl.c` to every reported range: 607 `vl_off_f1`, 608 `vl_off_f2` (0.017 m), 609 `vl_off_s2`; live parameters, the ULD offset register is not used (a software add needs no re-init). No L1 offset before phase 5 uses L1. (2) `lat_h` of S2 measured 86–87 mm: default 0.0865 m. At 15° the beam axis meets the path at 0.323 m (was 0.261 m), footprint 20.9–65.7 cm (was 16.9–53.2 cm), flat slant range 334 mm (was 270 mm); the §7.13.4 table stays as the 7 cm design case. The S2 placement of D-85 becomes `lat_y + D_obs` = 0.175 + 0.323 ≈ 0.50 m from the path line (was 0.436 m); still the team's decision before H12. (3) Indoors with sunlight S2 reports status 2 (signal fail, `sig` 176–848 kcps against ≈ 15 000 for F1/F2) almost continuously; shading the sensor from above with a hand gives valid ranges. F1/F2 sit inside the body and see no direct light. The cure is mechanical: hoods over S2 and L1 that clear ±15.5° around the beam axis, i.e. the emitter cone (≈ ±13.5°, independent of the ROI) plus 2°, stricter than θ ± β of REQ-VL-09, which covers only the 4×4 receiver field; a longer timing budget (600 `vl_tb_ms`) is the fallback. H9 outdoors at noon decides | F2 alone fails the ±2 cm bench check, the offset is a constant; the old `lat_h` classified flat floor as `DROP` | ULD `VL53L1X_SetOffset` at init (needs a re-init per change); offsets 0 |
| D-92 | **EKF pose in the auto-print for the course drive (team, 2026-11-30).** `a` prints, after the status line, `POSE t <ms> x <mm> y <mm> th <deg>` (`con_print_pose`, from the same EKF snapshot as `EKF`) every 250 ms on every port that has auto-print on. With it a drive with `D`/`W` along the course, laptop on USB, gives a pose trace (encoders + gyro, no aiding in `BENCH`); `tools/track_plot.py` turns the log into a plot (matplotlib), a leg list and YAML `legs:` lines. Operator notes in the log are console lines starting with `#` (unknown command, never parsed as one). Procedure and field items in `docs/COURSE_SURVEY.md`; `tools/course_jardin.yaml` is the skeleton for the survey values | the phase-4 telemetry carries the pose, but is not commissioned and the radio loses characters outdoors; one console line over USB needs no new transport | a separate stream command; telemetry `TELEM_FAST` with `gs_log.py` once H11 has passed |
| D-93 | **Phase switches as parameters on `phase7-integration` (team, 2026-11-30; deviation from the `CLAUDE.md` rule "behind its `FEAT_*` switch").** One flash image carries phases 3–6; the phases are switched on per parameter after their hardware gate instead of per build. All three are `S` parameters (stationary only) and 0 by default, so after boot the vehicle behaves as phase 3. (1) 759 `evd_en`: with 0 `AUTO_OBST_WAIT` neither plans nor enters `AUTO_EVADE` (waits, resumes when the reflex clears, as phase 3); a plan left from `evd_en` 1 is dropped, an evasion already under way only returns to the path. (2) 675 `lat_en`: `FEAT_LAT` is removed, `lat` is always compiled and fed; with 0 `msn_aid_landmarks` makes no update and `lat_near_window` is false (no S2 masking). `test/replay` sets it to 1. (3) 901 `com1_mode` default 0 (radio `TEXT`) until H11b has passed (§8.1 said `BINARY` from phase 4). Build switches stay `FEAT_IMU`, `FEAT_VL`, `FEAT_CAPTURE`, `FEAT_FWD_ZONES` (0). Tests: `t_msn` (`evade_off`), `t_lm_aid`, `t_lat_tilt`, `t_link`; the SIL runs rect10 and the box wait with all off (phase-3 numbers) and the evasion and landmark runs with their switch on | one tested image instead of one build per phase; switching a phase off on the field is a parameter, not a reflash; the binary radio is not commissioned (H11b) | `FEAT_LAT`/`FEAT_EVD` build switches, one image per phase |
| D-94 | **Jardín course from the tape survey (team, 2026-12-01).** Legs taped along the paving joints (legs 2–5 in a joint, 1 and 6 diagonal); the sheet's leg 4 (32.025 m) was a misread, Google Maps gives ~37 m. With nominal corners the circuit missed the start by 4.97 m, with 37.025 m by 0.23 m. Leg 4 and the corner 3→4 are fitted so the circuit closes (REQ-MAP-03): 36.784 m and 89.48° `[VERIFY]` (added paving at the end of section 3). `map_course()` returns `course_jardin` on the vehicle (`MAP_COURSE`), `course_rect10` stays the host-test course. No waypoints, boundaries or landmarks yet | one closed course is needed before AUTO can run on site; the fit puts the residual where the team saw a likely angle error | tape or Maps check of leg 4 and corner 3→4; drive log (COURSE_SURVEY.md §3) gives the corner headings |
| D-95 | **S2 and L1 mounting remeasured (team, 2026-12-01/02).** (1) After remounting, S2 sticks out 40 mm beyond the outer edge of the vehicle, above the right wheel (team correction 2026-12-02; first entered as 40 mm inside): 651 `lat_y` = `veh_w`/2 + 0.040 = 0.215 m (was 0.175; magnitude to the right of the centreline, sensor at `y = −lat_y`, §10.4), `[VERIFY]` because `veh_w` (660, 0.35) is still `[MEASURE]`: if it changes, `lat_y` changes with it. 650 `lat_x`, 671 `lat_h`, 670 `lat_tilt` unchanged. Derived: the S2 placement of D-85 `lat_y` + `D_obs` is 0.215 + 0.323 = 0.538 m from the path line (was 0.50 m, D-91; 0.436 m in D-85); the obstacle margin of §7.21 uses `veh_w`/2 and is not affected. (2) L1: the team's "L1 sits at 17.2 mm" was a typo for the height above the ground, **175 mm** (team, 2026-12-02): 682 `lm_h` = 0.175 m (was 0.20, `[MEASURE]` done). The ray stays above the bin bottom (≈ 150 mm, F-10) and well below the top (≈ 1 m), as D-90 requires. `lm_x`, `lm_y` (680, 681) are still `[MEASURE]` | the sensor position enters the edge observation point (D-85), the SIL world and the Jardín course placement; the L1 height decides which part of a bin face the ray hits (D-90) | keep `lat_y` 0.175 m until `veh_w` is measured; read "17.2 mm" as a lateral offset (asked back instead) |
| D-96 | **S2 tilt and height after the remount over the wheel (team, 2026-12-02).** S2 now sits 88 mm above the ground with a 30° depression angle: 670 `lat_tilt` = 0.5236 rad (was 0.262, 15°, D-79), 671 `lat_h` = 0.088 m (was 0.0865, D-91). Expected flat-path slant range `lat_h / sin θ` = 176 mm; the vehicle read 158–162 mm with the old parameters, which classified the flat path as `EDGE_UP` (h = 158·sin 15° = 41 mm against h0 86.5 mm). Derived: `D_obs` = `lat_h / tan θ` = 0.152 m (was 0.323 m), so the S2 placement of D-85 is `lat_y` + `D_obs` = 0.215 + 0.152 = 0.367 m from the path line (was 0.538 m, D-95). The steeper angle also shortens the slant range, which helps against sunlight (H9b, D-91). Open: `LATCAL` on flat ground to check θ within 1° (REQ-VL-10); the IMU board currently reads roll ≈ 5° from its soft mount, which enters θ_eff of REQ-LAT-07. Tests: `t_gnd` and `t_edge_aid` use the new `D_obs`; the SIL grass model is now a height roughness (1.04 cm, the old 4 cm of range at 15°), so the class does not depend on the tilt | measured mounting; the old values misclassify the flat path | keep 15° and re-bend the bracket |
| D-97 | **Gyro offset while driving (team, 2026-12-02).** On the paving the gyro reads an extra clockwise rate while the vehicle drives that the ZUPT cannot see (it learns the standstill bias only; with the wheels lifted the rate stayed ≤ 0.02 °/s, bench 2026-12-01). Four `D5000` runs on the soft mount, EKF cross-track minus the taped offset: +5, +47, +117, +78 mm, mean 62 mm. With a constant rate error e over a drive of length L and duration T, `y_err = e·L·T/2`, so e = 2·0.062/(5·17.7) = 1.4e-3 rad/s (0.08 °/s). The first AUTO run (Auto-test2.log) shows the effect: `nav` held the EKF heading within 0.5° on every leg, the vehicle drifted left by several metres on the 150 s of leg 3. New parameter 523 `ekf_bg_drive` = −1.4e-3 rad/s, added to `b_g` in the prediction, the slip residual and `w_meas` while `still` is false; the ZUPT keeps the raw standstill rate. The host tests model an ideal gyro and build with `-DEKF_BG_DRIVE=0.0f`; `t_ekf_pred` checks the driving/standstill split. Ceiling: one constant; the spread of ±50 mm per 5 m stays, and the offset may depend on speed and surface. Absolute aiding (S2 edges, L1 faces, D-85/D-90) remains the way to close a lap | the residual heading error after the soft mount is time-integrated and too large for legs of 30 m without aiding | a better mount only (outcome open); weight the encoder heading on straights (encoders saw 33° of false turn on leg 1 from slip) |
| D-98 | **No degraded slow-down on the Jardín course (team, 2026-12-02).** 808 `msn_v_degraded` = 0.30 m/s (was 0.20), equal to the course `v_max`, so REQ-MSN-04 still flags `degraded` after `msn_noref_dist` without a reference but no longer lowers the speed. Reason: without aiding (S2 edges, L1 faces still off, D-93) the heading error grows with time, not distance (D-97); on leg 3 of Auto-test2 the slow-down to 0.20 m/s stretched 34 m to 150 s and the cross-track error with it. `t_msn` sets 0.20 to keep testing the mechanism. Revisit when aiding is on. **Open point found with it:** in the Jardín SIL the ZUPT at a corner after a long leg re-estimates `b_g` and, through the bias/pose covariance, shifts the EKF pose by ≈ 0.2 m; the next LINE then starts with |e_y| above 621 `gnd_ey_max` (0.15 m), which gives `AUTO_RECOVER` and `F_GND_INTERLOCK` (0x11). It trips on 5 of 6 seeds at 0.30 m/s and on 3 of 6 at 0.20 m/s, so it is older than D-98; the SIL Jardín run keeps 0.20 until the corner behaviour is decided (e.g. no bound check in the first metre after a TURN) | slower driving adds drive time and therefore heading error while there is no reference | keep 0.20 and set `P808` after every reset |
| D-99 | **VL readings in the auto-print (team, 2026-12-02).** `a` prints a third line every 250 ms: `VL F1 <mm>/<st> F2 <mm>/<st> L1 <mm>/<st> S2 <mm>/<st> <class>` (`con_print_vl`; absent sensors left out, `-` for a sensor without a result; raw range and VL53L1X range status, S2 with its `gnd` class). Purpose: survey the right side of the Jardín course (grass edge, raised rubber joint, bins) from a drive, next to the EKF pose, to place boundaries and landmarks (D-85, D-90) and to see whether F1/F2 read the ground. About 50 bytes per period, 200 B/s; fits USB and the radio, but radio transmissions disturb the IMU (2026-12-02), so log over USB | the boundary and landmark positions are missing; `VLS` streams S2 only and without the pose | a separate `VL` stream command |
| D-100 | **Start and front-sensor values from the field tests (team, 2026-12-02).** (1) AUTO INIT waited 3 s of standstill and σ_bg < 0.02 °/s, which one ZUPT after a reset satisfies; a run started that way ended 0.88 m right on leg 1 (part1-and-turn.log, one accepted ZUPT), runs with ≥ 20 s ended 0.16–0.28 m and, aligned with the wheels on a straight bar, 3–10 cm (AUTO-8-16m*.log: 8 mm/32 mm and 40 mm/105 mm at 8 m/16 m, i.e. 0.004–0.007 °/s residual drift and ≤ 0.2° alignment). New defaults: 800 `msn_init_min_s` 20 s, 516 `ekf_bg_conv` 6e-5 rad/s (≈ 20 ZUPTs), 801 `msn_init_max_s` 60 s. The standstill clock runs from the last wheel motion, so a vehicle that has stood 20 s starts at `RUN`. (2) F1/F2 see the ground with the lower edge of the 8×16 ROI at ≈ 0.7 m (valid status at dusk), which held the governor at 0.25 m/s on every leg: 635 `fwd_slow_range` 0.6 m until the sensors are tilted up. Tests: `t_msn` sets the old INIT values in its harness, `t_fwd`/`t_fwd_zones` place the governor case inside 0.6 m, the SIL keeps the old INIT (its limits and noise realisations were set with it; it tests the course, not the start) | typed after every reset on 2026-12-02 and decisive for the leg-1 result | keep typing them |
| D-101 | **Expected raised edge on a surveyed boundary instead of an interlock trip (team, 2026-12-03).** On the Jardín course the right drift brought S2 onto the raised rubber joint of leg 3 (from 10.41 m) in every run; `EDGE_UP` tripped the interlock (D-84) and the run ended (AUTO-check-VL.log, fault 0x11). The path line stays where it is (S2 does not see the joint when on it); the joint becomes a fallback reference. (1) In `DRIVE`/`FINAL` on a LINE whose right boundary is `edging`, `kerb_drop`, `step_drop` or `wall`, a right `TOO_CLOSE` does not trip while the EKF heading is not steeper than 815 `msn_edge_psi_max` (20°) **towards** the edge and the contact is shorter than 816 `msn_edge_t_max` (3 s); the edge event corrects the EKF (D-85, REQ-EKF-07a) and `nav` steers back. A steep approach, a longer contact, any other segment or state trips as before. The angle is the EKF's; a heading error it does not know is caught by the time limit and the F1/F2 reflex. (2) While S2 touches such an edge the path is shifted 817 `msn_edge_bias_m` (0.20 m) to the left, so that S2 leaves the edge and the crossing gives an event even when the contact began before the LINE. (3) A `TURN` on the spot next to such a LINE does not move sideways; S2 sweeping over the edge there is expected, without the limits. (4) On a LINE with a right boundary the right-side EKF cross-track bound of D-84 sits at `w_right` + `gnd_ey_max` instead of `gnd_ey_max` (S2 watches up to the boundary; the bound stays as a backstop beyond it); both sides measure against the path shifted by the bias, which now fades over 2 m after its 2 m hold instead of ending in a step (also after `RECOVER`). (5) The first contact can be far from the estimate after a long unaided drive: edge updates on these boundaries use their own NIS gate 524 `ekf_gate_edge` = 100 (10σ) instead of `ekf_gate1` (3σ). In the SIL with the edge 0.5 m beyond the S2 placement and a 3° start error, `ekf_gate1` rejected all 4 contacts and the vehicle bounced off the edge without learning; with the edge gate 2 of 2 are taken. A spurious `EDGE_UP` (a foot) on such a boundary can therefore pull the estimate by up to its innovation; keep people off the right side. The angle rule is one-sided: steering away from the edge, as the bias makes it, is not "steep". Tests: `t_msn` (glancing, restart of the clock, time limit, steep approach towards the edge, no or grass boundary, cross-track bound sides and backstop, bias), `t_ekf_gate` (an 8σ edge: rejected by `ekf_gate1`, taken by `ekf_gate_edge`); SIL runs "rect10 drifting onto a raised edge" (start 3° clockwise, every right boundary a 4 cm raised edge 0.5 m beyond the S2 placement) and "drifting left, raised edge at the corners" (1.5° anticlockwise, edge 0.12 m beyond): both finish without a trip and without a rejected edge update, 7 of 7 seeds. Open: the leg-3 split of `course_jardin` (none 0–4.775 m, grass 4.775–10.41 m, edging from 10.41 m, none at the bins 18.8–20.2 m) waits for the lateral offsets path line → grass edge, → rubber joint, → bin faces | the right drift reaches the joint before anything else can correct it; ending the run there wastes the leg | follow the edge in a new nav mode (new controller, untested) |
| D-102 | **F1/F2: range status 4 and 7 count as free (team, 2026-12-03, classroom).** In short distance mode the VL53L1X reports a target beyond its unambiguous range (room walls at 2–5 m) as status 7 (wrapped target) or 4 (phase out of bounds) with a meaningless short range (F1 129 mm st 7, F2 17 mm st 4 with nothing within 1 m). `fwd` treated them as unknown, so in a room both sensors went stale after `vl_timeout` and `AUTO` faulted with `F_FWD_STALE` (0x10) right after the obstacle stop and back-off; outdoors the same view gives status 2 (signal fail, free). Now `fwd_on_meas` maps 2, 4 and 7 to free (range ∞); 1 (sigma fail) and the rest stay unknown. A target within the short-mode range returns status 0, so the reflex is unchanged. `t_fwd` checks 4/7 as free and 1 as unknown | indoor demo of the evasion (phase 6) faulted every time | long distance mode (slower, more ambient-sensitive outdoors); a longer `vl_timeout` (does not help: no valid sample arrives) |
| D-103 | **Evasion planned while driving, without stop and back-off (team, 2026-12-03, assessment demo).** The team wants the obstacle passed as a lane change at speed. New parameter 760 `evd_fly_range` (default 0 = the stop-and-wait of §7.21.3 and D-93 unchanged): with `evd_en` 1 and `evd_fly_range` > 0, `AUTO_DRIVE` plans with `evd_plan` as soon as an obstacle point lies nearer than `evd_fly_range` along the body x axis, and on `EVD_PLANNED` enters `AUTO_EVADE` at speed (no reflex stop, no `msn_obst_wait_s`, no `evd_back_m`, the nav profile is kept); EVADE then runs as before (v ≤ `fwd_v_slow`, `y_off` profile, return to the path). The reflex and `front_blocked` stay the safety net. Geometry: with two front points the offset is ≈ 0.46 m to the right; at 0.25 m/s, `evd_vy_out` 0.15 m/s and `evd_ay` 0.3 m/s² the vehicle needs ≈ 0.6 m of travel to clear a 0.3 m box, so 1.0 m leaves margin (short-mode F1/F2 see a box at 1.0 m). Outdoors F1/F2 read the ground at ≈ 0.7 m (D-100) and would trigger it; for indoor use until the sensors are tilted up. `t_msn` `evade_flying`: box entering view at 0.9 m passed without OBST_STOP/WAIT, MOVE, BRAKE or STOP, v > 0.1 m/s, back on the path; `evd_fly_range` 0 still stops | stop, wait 3 s and back off 0.8 m before every evasion is not the behaviour to be assessed | start the evasion from the reflex stop without back-off (touches the box: too close for the lateral profile) |
| D-104 | **Time limit for the EVADE hold (team, 2026-12-03, classroom).** In the flying evasion (D-103) the vehicle reached the 0.455 m offset beside the box and then stood with v = 0 and jittering wheels, no fault: F1 and F2 read 0.07–0.15 m, st 0 and st 7 alternating, with ≈ 2300 kcps, the same signal as the real box at 1.1 m before the start (`tools/data/2026-12-3/test-auto-evade*.log`). A real target at 0.1 m would return far more signal: these are short-mode wraparounds of a bright target beyond range (a ceiling lamp straight behind the box), part of them not flagged as st 7. `front_blocked` held v at 0, nav kept steering in place, the 60° exit (`MSN_EVADE_PSI_MAX`) was never reached. New parameter 761 `evd_blk_s`: `front_blocked` true without a break for longer than it → `AUTO_OBST_STOP` (the same exit as the 60° turn). This ends the endless hold, it does not get past a phantom: the existing chain follows, OBST_WAIT, after `msn_obst_wait_s` a new EVADE from rest that turns in place towards the offset path until 60°, OBST_STOP, OBST_WAIT for as long as the phantom stays. `t_msn` `evade_blocked_timeout`: phantom at 0.1 m ahead at the offset: v = 0 in EVADE up to `evd_blk_s`, then OBST_STOP; with the phantom kept 20 s: OBST_WAIT, no STOPPED, RECOVER or MOVE. Open: (1) the phantom itself: D-105; (2) since D-102 a free sample sets the jump filter's previous raw value to infinity, so the first finite sample after it is never jump-checked and one phantom sample is accepted at once | an evasion that never ends without a fault cannot be told from a hang | leave the hold unbounded (seen in class); drive on after the time limit (would drive into a real obstacle the sensors see) |
| D-105 | **Near F1/F2 readings with the signal of a far target count as free (team, 2026-12-03, classroom).** Open point (1) of D-104: the wraparounds that the VL53L1X does not flag come as st 0 at 0.07–0.15 m with ≈ 2300 kcps, the signal the real box gave at 1.1 m; a real target that near returns far more (≈ 1/r²). New parameters 639 `fwd_alias_r` (default 0 = off) and 640 `fwd_alias_sig` (5000 kcps, [MEASURE]): in `fwd_on_meas` a st 0 reading nearer than `fwd_alias_r` with a signal below `fwd_alias_sig` is treated as the wrap of D-102 (free), for the single ROI and the zones. Measure 640: hold the box ≈ 0.1 m in front of F1/F2 and read `sig` with `VL`; set 640 to about half of that and above the phantom's ≈ 2600; then 639 = 0.2. Risk: a dark, matt or oblique real target nearer than 639 whose signal stays below 640 is not seen; it would have been seen further away while approaching, except when it enters from the side. `t_fwd`: off, 0.10 m with 2300 kcps brakes; with 639 0.2 it is free and not stale; with 20000 kcps it brakes; at 0.30 m it is kept | the phantom held the classroom evasion beside the box (D-104) | a minimum range alone (would also drop a bright real target close in); ignore st 0 below `fwd_margin` (same) |
| D-106 | **EVADE hands over to DRIVE only when the vehicle is back on the path (team, 2026-12-03, classroom).** With `evd_vy_back` 0.2 m/s and `evd_ay` 0.5 m/s² the offset profile `y_off` reached 0 while the vehicle still lagged ≈ 0.2 m beside the path (heading 46° at the stop); EVADE ended on `!evd_active`, DRIVE's cross-track bound (`gnd_ey_max` 0.15 m, D-84) tripped → RECOVER, back-off 0.1 m, still outside → `F_GND_INTERLOCK` (`tools/data/2026-12-3/test-auto-evade4-short-path.log`). Now EVADE → DRIVE needs `!evd_active` and \|e_y − bias\| < `gnd_ey_max`/2. Inside EVADE there is no cross-track bound (as before); `front_blocked` and D-104 stay. `t_msn` `evade_fast_return`: 755 0.2 / 756 0.5 without RECOVER or MOVE (failed before the change); the classroom set 754 0.2, 755 0.2, 756 0.5, 760 0.8 (751 0.05, 753 0.2) passes a 0.2 m box ≥ 4 cm clear in the kinematic model and is back on the path < 1.3 m after the face | a faster return than the nav can follow ended the evasion in a fault | a larger `gnd_ey_max` (weakens the left bound of D-84); slower profiles only (the demo wants the short evasion) |
| D-107 | **Phase-7 version and ground-station GUI (team, 2026-12-03).** (1) `phase7-integration` reports `APP_VERSION` "0.7-phase7", `HELLO` fw 0.7 (was 0.4 like `phase4-telemetry`); effective with the next flash. (2) `tools/gs_gui.py` (Tkinter + matplotlib + pyserial, on top of `tools/gs_log.py`): USB and radio at once, build detection from the `HELLO` git hash with the parameter catalogue and state names read from `par_table.h`/`msn.h` at that commit, switches a text port to binary with `BIN` itself, parameter panel, logs to `tools/data/<date>/<label>/`, H11b runner for both builds with the doc update, map tagger (right side; Grass/Kerb/Flat edge/Bins, waypoints, physical legs, generation of the course YAML with validation, G-20 … G-24). parameter log and presets, status banner, STOP on Esc/space, `--demo`, course overlay. Decisions capture tab (set 0..3, USB download with re-fetch), gate evaluation H12/H14/H15 from the AUTO log and tape offsets, G-1 … G-26 in `GS_GUI_PLAN.md` | both builds said 0.4, so a log could not tell them apart without the hash; the gates H11b and the edge survey need a live view and a log in one place | `ground_station/` (older protocol); a GUI was not needed for the gate (§ PHASE4 §3) |
| D-108 | **`ekf_bg_drive` −1.4e-3 → −1.31e-3 rad/s (2026-12-03).** Every AUTO leg 1 with the wheels on the bar ended to the right while the EKF held y ≈ 0. With `nav` closing the heading loop on the gyro, a lateral offset growing as y = ω_d·s²/(2v) is a residual rate error ω_d (a start misalignment adds a linear term). v = 0.30 m/s: `AUTO-8-16m` 8/32 mm at 8/16 m → 7.5e-5 rad/s (pure quadratic); `AUTO-8-16m-2` 40/105 mm → 11.7e-5 (plus 0.20° alignment); `auto-run-1` 30 mm at 16.45 m → 6.7e-5; mean 8.6e-5 rad/s (0.005 °/s), spread ±2.7e-5 (±12 mm at 16 m). The EKF uses `dpsi − ekf_bg_drive·dt` while driving, so a right drift raises the parameter by ω_d. `auto-test-3` (180 mm, 40e-5) is left out: the only run with a pause (75 s at 9.3 m), five times the others, not a rate error of this kind. A wheel-size difference does not drift the AUTO heading (gyro loop), it only changes the steering share | three runs, all to the right, all with −1.4e-3 | include `auto-test-3` (−1.24e-3); leave −1.4e-3 until the leg-1 test at 4/8/12/16 m |
| D-109 | **Crab angle `odo_crab` (2026-12-04).** AUTO leg 1 after D-108 (`new-p-test`, straightedge alignment, no visible cross slope): taped 15/45/70/130 mm right at 2/4/8/16 m, linear in s (0.43/0.64/0.50/0.47°), so a constant direction error, not a rate error (ω_d ≈ 0, D-108 kept). The EKF heading stayed within ±0.3° over the start and the glitch filter cannot drop 0.5° (needs ≈ 140 °/s), so the vehicle runs at an angle to its heading that the gyro cannot see (tyre sideslip from the left/right asymmetry, duty ≈ 478/450 at the same speed, or axle skew to the chassis edge). Least-squares slope through zero: 8.4 mm/m → `odo_crab` = −8.4e-3 rad (right = negative, e_y left positive). New parameter 207 adds it to φ in the EKF position prediction (§7.17.2), so the EKF sees the drift, and to the heading in `nav_follow` before `map_seg_frame`, so `nav` steers the course and holds e_y = 0 (with the EKF part alone a steady offset k_ψ·crab/k_y ≈ 2 mm would stay). Heading-based checks (alignment, turns, `msn`, edge geometry) keep the body heading. Tests: `t_ekf_pred` (position at the crab angle, heading unchanged), `t_nav_line` (rig with a true crab holds the line). Ceiling: one constant with the same sign when reversing; the run-to-run spread (30 mm to 180 mm at 16 m) stays | linear drift of about 0.5° right on every leg 1 with aligned wheels | reverse leg 1 first to separate vehicle from floor (a cross slope would flip the side); speed- or load-dependent crab |

---

## 19. Appendix

### 19.1 Glossary

| Term | Definition |
|---|---|
| ARR | auto-reload register of a timer: counter period minus one |
| BDU | block data update (IMU): high and low bytes of a sample always belong together |
| CCR | capture/compare register of a timer channel; PWM duty, or a captured timestamp |
| COBS | Consistent Overhead Byte Stuffing: framing that removes zero bytes |
| CSS | clock security system: HSE failure → HSI + NMI |
| DRDY | data-ready output of a sensor |
| DWT | data watchpoint and trace unit; contains the CPU cycle counter |
| EKF | extended Kalman filter |
| EXTI | external interrupt controller; lines are shared by pin number |
| FF | feedforward |
| IWDG | independent watchdog (own LSI clock) |
| M/T method | speed estimation from counts and the time between count changes |
| NIS | normalised innovation squared, `νᵀS⁻¹ν`; consistency measure of the EKF |
| NHC | non-holonomic constraint: zero lateral velocity |
| ROI | region of interest: active SPAD sub-array of the VL53L1X |
| SIMC | Skogestad internal-model-control tuning rules |
| SPSC | single-producer single-consumer ring buffer |
| ULD | VL53L1X Ultra Lite Driver (ST) |
| UMBmark | square-path test separating wheel-diameter and wheelbase errors |
| ZUPT | zero-velocity update: standstill used as a measurement of the gyro bias |

### 19.2 Conversion of the current constants

| `main.c` (10 Oct) | Value | Unit | Parameter | SI value |
|---|---|---|---|---|
| `FF_KS_L_PCT` / `FF_KS_R_PCT` | 9.8 / 4.1 | % | `whl_ks_l` / `whl_ks_r` | 0.098 / 0.041 |
| `FF_KV_L` / `FF_KV_R` | 0.1275 / 0.1361 | %/(mm/s) | `whl_kv_l` / `whl_kv_r` | 1.275 / 1.361 1/(m/s) |
| `KV_L` / `KV_R` (bench) | 0.00492 / 0.00507 | duty/rpm | (reference) | 1.294 / 1.334 1/(m/s) via ·60/(π·0.0726) |
| `KS_L` / `KS_R` (bench) | 0.110 / 0.127 | duty | (reference) | 0.110 / 0.127 |
| `KS_BREAK_L/R_PCT` | 14.1 / 16.9 | % | `whl_ksb_l` / `whl_ksb_r` | 0.141 / 0.169 |
| `TAU_PLANT_S` | 0.050 | s | `whl_tau_m` | 0.050 s |
| `KP_SPEED` / `KI_SPEED` (SIMC) | 0.045 / 0.898 | %/(mm/s), %/(mm/s·s) | `whl_kp_v` / `whl_ki_v` | 0.45 1/(m/s) / 8.98 1/m |
| `KP_SPEED` / `KI_SPEED` (older build) | 0.10 / 0.50 | idem | — | 1.0 / 5.0 |
| `INTEG_MAX_PCT` | 30 | % | `whl_i_max` | 0.30 |
| `KP_POS` | 2 | (mm/s)/mm | `whl_kp_x` | 2.0 1/s |
| `V_CORR_MAX_MM_S` | 100 | mm/s | `whl_v_corr_max` | 0.10 m/s |
| `k_sync` (`Y`) | 3.0 | (mm/s)/mm | `drv_k_sync` | 3.0 1/s |
| `SETTLE_V_MM_S` | 20 | mm/s | `drv_v_settle` | 0.020 m/s |
| `POS_TOL_MM` | 2 | mm | `drv_pos_tol` | 0.002 m |
| `SETTLE_TICKS` | 50 | ticks @ 50 Hz | `drv_settle_timeout` | 1.0 s |
| `FAULT_TICKS` | 30 | ticks @ 50 Hz | `whl_fault_time` | 0.6 s |
| `V_MOVING_MM_S` / `V_STOPPED_MM_S` / `V_ZERO_MM_S` | 8 / 3 / 2 | mm/s | `whl_v_moving` / `_stopped` / `_zero` | 0.008 / 0.003 / 0.002 m/s |
| `SPEED_FILTER_ALPHA` | 0.5 | – | `whl_speed_alpha` | 0.5 |
| `WHEEL_DIAMETER_MM`, `COUNTS_PER_WHEEL_REV` | 72.6, 3584 | mm, counts | `odo_m_per_cnt` | 6.3638·10⁻⁵ m |
| `MM_PER_COUNT_L/R` factor | 1.0000 | – | `odo_scale_l/r` | 1.0 |
| `WHEEL_BASE_MM` | 223.25 | mm | `odo_wheelbase` | 0.22325 m |
| `V_NOM_DEFAULT` | 300 | mm/s | `drv_v_nom` | 0.30 m/s |
| `V_NOM_MAX` | 800 → 450 | mm/s | `drv_v_max` | 0.45 m/s (O-5) |
| `ACC_MS_DEFAULT` / `DEC_MS_DEFAULT` | 1000 / 1000 | ms | `drv_t_acc` / `drv_t_dec` | 1.0 / 1.0 s |
| `DEADMAN_MS` | 2000 | ms | `con_deadman_s` | 2.0 s |
| `PWM_FREQ_HZ` | 20000 | Hz | TIM1 ARR 8999 (CubeMX) | — |
| `CTRL_PERIOD_S` | 0.02 | s | `S_CTRL` divider 20 at 1 kHz | — |
| `KICK_DUTY_PCT` / `KICK_TICKS` | 40 / 5 | % / ticks | removed (D-18) | — |
| `ENC_L/R_SIGN`, `MOT_L/R_SIGN` | +1/−1, −1/+1 | – | `enc`/`mot` constants (harness, not parameters) | — |

If the calibration firmware is used (D-31, D-47), its results map as follows; with `PHASE1_CALIBRATION.md` the host tools print the `P` lines for IDs 200–203 and 116–121 directly: `G` → `whl_kv_*`, `whl_ks_*`; `B` → `whl_ksb_*`; `K`/`G` level changes → `whl_tau_m`; `odo` → `odo_scale_l/r`, `odo_wheelbase`; `L` → `odo_backlash_l/r`; `U` with `A`/`G` → `whl_ff_u_ref` and `whl_ff_norm_en = 1`.

### 19.3 References

- `MR2006B_Vehicle_Technical_Reference.tex/.pdf`, Rev. 1.0, 14 Oct 2026 — models, physics, rationale, error budget, open items.
- `PHASE0_COMMISSIONING.md`, `PHASE1_CALIBRATION.md`, `Matlab/ekf_design/` (EKF reference model), `BENCH_README.md` (week 5), `CONCEPT_REV_F_CHANGES.md`, `MR2006B_CubeMX_Konfiguration.xlsx` (9 Oct 2026, in `Challenge_TestHC/`).
- Referred to by earlier text but not in the repository: `MR2006B_Pinout.xlsx` (7 Oct 2026), `TOOLCHAIN.md`, `CONCEPT.md`.
- Challenge brief *Challenge MR2006B*, Tecnológico de Monterrey, 2026.
- STMicroelectronics: RM0390 (STM32F446 reference manual), UM1724 (Nucleo-64), STM32F446 datasheet, VL53L1X datasheet, UM2510 (VL53L1X ULD), LSM6DS3 datasheet (the LSM6DSV datasheet applied to versions 1.0–1.2).
- Infineon: BTS7960 data sheet.
- HC Information Technology: HC-12 user manual (over-the-air rates, FU modes; `[VERIFY]`, D-35).
- J. Borenstein, L. Feng, "Measurement and correction of systematic odometry errors in mobile robots", IEEE Trans. Robotics and Automation 12(6), 1996.
- S. Skogestad, "Simple analytic rules for model reduction and PID controller tuning", J. Process Control 13(4), 2003.
- S. Cheshire, M. Baker, "Consistent Overhead Byte Stuffing", IEEE/ACM Trans. Networking 7(2), 1999.

### 19.4 Revision history

| Version | Date | Author | Changes |
|---|---|---|---|
| 1.0 | 2026-10-14 | Dani / Claude | Initial specification, derived from the technical reference Rev. 1.0 and the project documents |
| 1.1 | 2026-11-10 | Dani / Claude | D-29 two-track order, D-30 EKF at 50 Hz in `S_CTRL` (no `S_EST`), D-31 phase 1 without the calibration firmware, D-32 H2 self-measurement and race-free sleep, D-33 `CAP_DATA` packing, D-34 radio event timing and `TELEM_SLOW` `ev_drop`, D-35 planned 19200 Bd |
| 1.2 | 2026-11-11 | Dani / Claude | D-30 confirmed in simulation (50 Hz against 200 Hz, 0.25 mm RMS). Corrections from the MATLAB EKF study: D-36 `F(3,4)` = 0 while still, D-37 standstill time at start, D-38 per-radian gyro scale-factor noise (parameter 521), D-39 pose history without corrections, D-40 bounded Ψ, D-41 integer standstill timing. D-34: radio events wait for 19200 Bd (H11), `tlm_air_max_ms` stays 55 |
| 1.3 | 2026-11-11 | Dani / Claude | D-42: IMU changed from the LSM6DSV to the LSM6DS3 (availability); ODR 833 Hz instead of 960 Hz, backend `imu_lsm6ds3`, register table of §7.11.1 rewritten, yaw ring 37.2 ms; OQ-1 decided, D-10 updated; variant plain LSM6DS3 (confirmed), breakout board `[VERIFY]` |
| 1.4 | 2026-11-11 | Dani / Claude | Results of the completed MATLAB study at 833 Hz: D-30 confirmed (0.35 mm), D-43 time-based slip detector (parameter 522 `ekf_slip_T`), D-44 the 5 cm SIL waypoint limit is `[VERIFY]`; `ekf_sf_corr` validity stated; IMU variant plain LSM6DS3 confirmed, yaw ring span 37.2 ms |
| 1.5 | 2026-11-11 | Dani / Claude | D-45: slip inflation uses the mean absolute wheel travel `(\|ds_l\| + \|ds_r\|)/2` while `slip` is set (finding F-11 adopted; §7.17.2 Q table and slip detector paragraph) |
| 1.6 | 2026-11-12 | Dani / Claude | §14.1: regression tests for the corrections D-36 to D-41, D-43 and D-45: `t_ekf_static` and `t_ekf_jacobians` extended, new rows `t_ekf_sf_q` (REQ-EKF-03), `t_ekf_backshift` (REQ-EKF-02), `t_ekf_slip` (REQ-EKF-04), `t_imu_yaw` (REQ-IMU-05). No requirement changed |
| 1.7 | 2026-11-12 | Dani / Claude | Merge of the two version-1.1 lines. From `main` (there numbered 1.1, 2026-11-10): lateral sensors S1/S2 tilted down: §7.13.1 view, new §7.13.4, §7.15 (horizontal range, reach, ground class), console `LATCAL`, parameters 670–673, tests `t_lat_tilt` and H9b, OQ-10; its decision is renumbered **D-46** because D-21 was already taken. Documents moved to `docs/` |
| 1.8 | 2026-11-12 | Dani / Claude | Facts corrected after commit `f126577`: complete `.ioc` target state of §4 (CubeMX 6.18.1), PC12 as I2C2_SDA resolved (§4.3), O-10 done, `.ioc` state note in §4; calibration firmware supplied (D-47; §3.3, §3.4, §7.27 TIM6 timing instead of DWT, §17.1, §19.3); D-48 CSS deferred to the GUI, D-49 IWDG init call not generated, D-50 labels kept; D-27 and D-31 wording corrected |
| 1.9 | 2026-11-12 | Dani / Claude | CSS and USART1 19200 Bd were set in the CubeMX GUI before `f126577`: D-48 rewritten (CSS on, callback pending), new D-51 (19200 Bd ahead of H11), §4 note, §4.1, §4.4 |
| 1.10 | 2026-11-17 | Dani / Claude | HC-12 modules at 19200 Bd (team report): §4.4, §8.3, equipment table and D-51 state the current rate, 9600 Bd stays the D-35 fallback. New D-52: `Drivers` folder `-Wno-unused-parameter`; new D-53: H3 `sync_max` excess on reversal/turn accepted for phase 0; Debug/Release optimisation corrected to `-Og`/`-O2` in CubeIDE. |
| 1.11 | 2026-11-18 | Dani / Claude | New D-54: calibration firmware `X` excitation tests for system identification (vehicle firmware unchanged). |
| 1.12 | 2026-11-20 | Dani / Claude | Phase 1 closed for now: odometry defaults 200–203 from straight-line scale, UMBmark and a rotation test (D-55), H6 open on caster slip; phase 2 starts before H6 (D-56). Phase-2 code (IMU, attitude, EKF, IWDG, CSS callback) merged: its decisions renumbered from D-54…D-62 to D-57…D-65 |
| 1.13 | 2026-11-20 | Dani / Claude | Phase-2 commissioning on the vehicle: OQ-1 closed (WHO_AM_I 0x69); D-66 (`ekf_p0_bg` 5 °/s, `W` subtracts the EKF bias), D-67 (IMU settle 0.5 s, ZUPT bias reopen), D-68 (`W` correction tolerance 1.0°, 0.3 s ramp). |
| 1.14 | 2026-11-20 | Dani / Claude | D-69: attitude filter subtracts the gyro x/y bias of the start-up window, yaw projection uses the corrected y rate; `ekf_zupt_floor` 2·10⁻⁴ rad/s. |
| 1.15 | 2026-11-21 | Dani / Claude | D-70 reduced ToF sensor set (F1, F2, S2, optional L1; no G1–G4, no S1): §4.3, §7.13.1, notes in §7.14 and §7.15, H9, §15; OQ-10 superseded, new OQ-12 (`PHASE3_SENSORS.md`) |
| 1.16 | 2026-11-21 | Dani / Claude | D-71: vehicle HC-12 on the 5 V branch, both modules CH001, FU3, P8; USART1 row updated. |
| 1.17 | 2026-11-21 | Dani / Claude | D-72: UMBmark repeat (H6 failed again), wheel ratio from `D5000` drift, `odo_scale_l/r` 1.00084 / 0.99916. |
| 1.18 | 2026-11-24 | Dani / Claude | D-73: VL53L1X run time (all polled, `F_VL_BUS2` R1, ST ULD v3.5.5, console `VL`). Numbered after 1.16/1.17 and D-71/D-72 of branch `phase2-imu-ekf` so the branches merge without collisions |
| 1.19 | 2026-11-25 | Dani / Claude | D-74: console `IMUS` stream and `tools/allan.py` for H7 (DRDY rate, Allan deviation, `ekf_gyro_nd`, `ekf_zupt_floor`, `ekf_q_bg`). Numbered after D-73/1.18 of branch `phase3-sensors` |
| 1.20 | 2026-11-25 | Dani / Claude | D-75: phase-3 host modules `map`, `nav`, `msn`, `drv` VEL and `prof_plan_v0` written (host tests only); `t_nav_turn` criterion note. Numbered after D-74/1.19 of `phase2-imu-ekf` |
| 1.21 | 2026-11-25 | Dani / Claude | D-76: phase-4 packages 1–3 (`proto`, `tlm` pure part, `gs_log.py`). Numbered after D-75/1.20 of `phase3-sensors` |
| 1.22 | 2026-11-25 | Dani / Claude | D-77: IMU glitch filter, parameter 405 `imu_jump_max`. Numbered after D-76/1.21 of `phase4-telemetry` |
| 1.23 | 2026-11-25 | Dani / Claude | D-78: DRDY rate 820.85 Hz accepted, H7 rate criterion changed |
| 1.24 | 2026-11-26 | Dani / Claude | D-79: S2 at 15°, `lat_tilt` 0.262, `LATCAL` for S2, console `VLS` and `tools/vls_eval.py` |
| 1.25 | 2026-11-26 | Dani / Claude | D-80: phase-4 vehicle part (port modes, `BIN`, `#TEXT`, USART1 DMA, radio window, `HELLO`, events, capture sets 0/1, `CAP_GET`, `CAP`), gate H11b, set 1 `bg` unit 1e-5 rad/s. Numbered after D-79/1.24 of `phase3-sensors` |
| 1.26 | 2026-11-27 | Dani / Claude | D-81: temperature guard before REQ-IMU-03, `allan.py` fits `imu_tc1/tc2`. Numbered after D-80/1.25 of `phase4-telemetry` (port modes, USART1 DMA, radio window, H11b) |
| 1.27 | 2026-11-27 | Dani / Claude | D-82: `imu_spi_div` (P406) switches the SPI1 prescaler live, `IMU` shows `glitch G/T spi D` |
| 1.28 | 2026-11-28 | Dani / Claude | D-83: `fwd` fed from F1/F2, reflex in `BENCH` behind parameter 637 `fwd_reflex_bench` for H10, event `EV_REFLEX` |
| 1.29 | 2026-11-28 | Dani / Claude | D-84: ground interlock replacement (S2 `EDGE_UP`/`DROP`, EKF cross-track limit 621 `gnd_ey_max`); D-85: S2 edge-event observation point (622 `gnd_edge_d`, 650/651 `lat_x`/`lat_y` in `par_table.h`), σ placeholder 513, `msn_aid_edges()`; OQ-12 (1), (2) updated; D-86: SIL gate criterion for phase 3 (finished, no interlock trip, true waypoint error < 20 cm), `test/sim_vehicle.c`, `msn_apply()`, `msn_sig_perp()`; D-87: `msn` wired into the app (mode machine, S_CTRL order, `F_FWD_STALE`, speed governor, BENCH reflex moved into `msn`), console `MODE MANUAL|AUTO`, `RUN`, `M` |
| 1.30 | 2026-11-28 | Dani / Claude | Merge of `phase3-sensors` (D-75–D-87) into `phase4-telemetry` (D-76, D-80); no new decision. `MODE` frame and console `MODE` share `app_mode_req` on `msn` (IDLE 0 … AUTO 3) |
| 1.31 | 2026-11-29 | Dani / Claude | D-88: phase-3 fields in `TELEM_FAST`/`TELEM_SLOW` (`wp` 255 = none), names and mode/state lines in `gs_log.py` |
| 1.32 | 2026-11-29 | Dani / Claude | D-89: capture sets 2 `NAV` and 3 `VL` (S2 class in nibble 0, signal/ambient in 1/8 kcps), `cap_nav.csv`/`cap_vl.csv` in `gs_log.py` |
| 1.33 | 2026-11-29 | Dani / Claude | D-90: waste bins as the only landmarks, L1 horizontal perpendicular right, S2 masking near landmark windows; `lm_yaw` retired, `lat_gnd_mask` (674) new (`phase5-course`) |
| 1.34 | 2026-11-30 | Dani / Claude | Merge of `phase3-sensors` (D-91, D-92), `phase5-course` (D-90) and `phase6-obstacles` into `phase7-integration`; no new decision. D-90 … D-92 numbered as on their branches. §10.4 rows 604–606, 638, 758 of phase 6 added (their D entries are still open) |
| 1.35 | 2026-11-30 | Dani / Claude | D-93: phase switches as parameters (`evd_en` 759, `lat_en` 675, `com1_mode` default 0), `FEAT_LAT` removed, `FEAT_FWD_ZONES` in §3.4 |
| 1.36 | 2026-12-01 | Dani / Claude | §7.18.5: `course_gen.py` written (`len`/`by_deg` legs), `course_rect10.c` generated; Jardín tape survey entered, circuit not closed |
| 1.37 | 2026-12-01 | Dani / Claude | D-94: Jardín course generated (leg 4 and corner 3→4 fitted), vehicle course `course_jardin`, SIL run on it |
| 1.38 | 2026-12-01 | Dani / Claude | D-95: S2 remounted, `lat_y` 0.215 m (`[VERIFY]`, S2 40 mm outside the body over the wheel), S2 placement 0.538 m; L1 height `lm_h` 0.175 m |
| 1.39 | 2026-12-02 | Dani / Claude | D-96: S2 remeasured, `lat_tilt` 30° (0.5236 rad), `lat_h` 0.088 m; S2 placement 0.367 m |
| 1.40 | 2026-12-02 | Dani / Claude | D-97: `ekf_bg_drive` (523) −1.4e-3 rad/s, gyro offset while driving `[VERIFY]` |
| 1.41 | 2026-12-02 | Dani / Claude | D-98: `msn_v_degraded` 0.30 m/s, no degraded slow-down on the Jardín course |
| 1.42 | 2026-12-02 | Dani / Claude | D-99: `VL` line in the auto-print |
| 1.43 | 2026-12-02 | Dani / Claude | D-100: AUTO INIT 20 s / σ_bg 6e-5 / 60 s, `fwd_slow_range` 0.6 m |
| 1.44 | 2026-12-03 | Dani / Claude | D-101: expected raised edge on a surveyed right boundary, parameters 524, 815–817 |
| 1.45 | 2026-12-03 | Dani / Claude | D-102: F1/F2 range status 4 and 7 count as free |
| 1.46 | 2026-12-03 | Dani / Claude | D-103: evasion planned while driving (`evd_fly_range` 760) |
| 1.47 | 2026-12-03 | Dani / Claude | D-104: time limit for the EVADE hold (`evd_blk_s` 761) |
| 1.48 | 2026-12-03 | Dani / Claude | D-105: wrap filter for near F1/F2 readings (`fwd_alias_r` 639, `fwd_alias_sig` 640) |
| 1.49 | 2026-12-03 | Dani / Claude | D-106: EVADE ends when the vehicle is back on the path |
| 1.50 | 2026-12-03 | Dani / Claude | D-107: phase-7 build reports fw 0.7, ground-station GUI `tools/gs_gui.py` (G-1 … G-26 in `GS_GUI_PLAN.md`); the earlier entry of this branch called D-100 and then D-102 and D-104 is renumbered because the team's D-100, D-102 and D-104 took the numbers |
| 1.51 | 2026-12-03 | Dani / Claude | D-108: `ekf_bg_drive` (523) −1.31e-3 rad/s from three AUTO leg-1 runs |
| 1.52 | 2026-12-04 | Dani / Claude | D-109: `odo_crab` (207) −8.4e-3 rad, crab angle in the EKF prediction and `nav` |
