# Field tests 2026-12-02 (Jardín course)

USB logs (`screen -L`), Debug builds. Findings: `docs/PHASE7_INTEGRATION.md`, D-96 … D-100.

| Log | Firmware | Content |
|---|---|---|
| imu-velcro-testing.log | 24ce55e | velcro IMU mount, `D5000` ×2, EKF vs tape |
| imu-velcro-testing-with-hc12.log | 24ce55e | HC-12 plugged in, silent: `D5000` |
| imu-velcro-testing-with-hc12-sending.log | 24ce55e | HC-12 transmitting (`a` on radio): IMU disturbed |
| Auto-test1.log, Auto-test2.log | fc2457c | first AUTO runs; Auto-test2 to leg 4, fault 0x11 |
| W90.log | fc2457c | `W90`/`W-90` ×4 turn test |
| D5000-test.log | b3400df | D-97 check: EKF 229/370 mm vs taped 221/364 mm |
| Auto-test3.log | b3400df | AUTO to leg 3, drifted right into the grass |
| part1-and-turn.log | b3400df | leg 1 + first turn ×3 (one with 1 ZUPT: 0.88 m) |
| just-check-VL.log | 8a5515e | `VL` line in the auto-print |
| AUTO-check-VL.log, AUTO-check-VL2.log | 8a5515e | AUTO with `VL`; S2 `EDGE_UP` at the rubber joint (0x11), F1/F2 status 7 (0x10) |
| AUTO-8-16m.log, AUTO-8-16m-2.log | 8a5515e | chalk crosses at 8/16 m: 8/32 mm and 40/105 mm |
