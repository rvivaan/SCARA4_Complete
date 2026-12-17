# `test_motor` analysis and path to encoders + FOC

Source: [`firmware/bringup/test_motor/m4/src/main.c`](../firmware/bringup/test_motor/m4/src/main.c) (1175 lines, "open-loop controller v5.4"), compared with the main firmware in [`firmware/`](../firmware). Nothing in `test_motor` was modified; all numbers below were read from the code. Items marked **TODO** were not measured.

## 1. What it does

- 3 axes (`J1`, `Z`, `J2`), no encoders. Position is an integer step counter (`position[]`) incremented in the step ISR.
- **Step engine:** 40 kHz timer ISR (`TMR0`), one phase accumulator shared by all axes (Bresenham error terms per axis), trapezoid with analytic deceleration `v = sqrt(2·a·remaining)`, start rate `STEP_RATE_MIN` = 100 Hz, cap `STEP_RATE_MAX` = 20 kHz (the max possible: a pulse uses 2 ISR ticks). Speed and accel are scaled by `SPEED` % (default 30 %).
- **Drivers:** bit-banged TMC2209 UART (19200 baud, interrupts disabled during each frame), CRC8, write verified through `IFCNT`, read-back of `CHOPCONF`/`GCONF`/`GSTAT`/`IOIN`. Per-driver EN pins with `IOIN.ENN` verification.
- **Fault checks after each move (`check_all`):** driver flags (reset, short, over-temp, UV) and a **`MSCNT` phase check** (microstep counter delta must equal the commanded steps mod 1024).
- Kinematics `fk_xyz` / `ik_xyz` (L1 228, L2 136.5, base x 42.5, tip Z 40.967), joint limits `QMIN/QMAX`.

## 2. Limits of the open-loop design (what an encoder fixes)

| # | Observation (from the code) | Consequence | Fix with encoders |
|---|---|---|---|
| 1 | Position = commanded steps only. | A stalled or skipped step is invisible. | Compare step count with encoder count every ms. |
| 2 | The `MSCNT` check only proves the **driver counted our STEP pulses** (mod 1024, so also ambiguous with ± sign). | It does not detect a rotor that failed to follow (`F_PHASE` is even reported as "pulse count inconclusive"). | Real slip detection (already in `firmware/src/controller.c`: field-lead vs. electrical period). |
| 3 | `J2_CAL = 0.5` hack: "J2 travelled 2× the commanded angle", so `SCALE[J2] = 16297.466 × 0.5`. | Nominal J2 ratio is 16:1 at 1/32 (`MRES = 3`); the real behaviour is half. Cause not identified (true ratio 8:1? driver really at 1/16?). The main firmware / MATLAB still use 16:1. | Motor-shaft encoder gives steps ↔ rotor angle directly; a joint-side measurement gives the true ratio. **TODO: find the cause.** |
| 4 | `ZERO` is a manual "put the arm straight forward" command; any `LOSES_POSITION` fault or `DISABLE` clears `homed`. | Re-homing by hand after every fault or power-off. | Absolute 14-bit encoder per motor + home switch (as in `firmware/src/app.c`). Note: a motor-shaft encoder is single-turn per **motor** revolution (J1 = 20 motor turns per joint turn), so a homing reference is still needed. |
| 5 | Trapezoid (no jerk limit), `STEP_RATE_MIN` 100 Hz start. | Acceleration steps excite belt/arm resonance. | `firmware/src/trajectory.c` already has quintic moves. |
| 6 | `GCONF = 0x1C0` leaves `en_spreadcycle = 0`, i.e. **StealthChop** unless the `SPREAD` pin is high (code prints a note if it is). | StealthChop has less torque at speed; for encoder-corrected control SpreadCycle is usually preferred. **TODO: compare on the bench.** | — |
| 7 | UART bit-banging disables all interrupts for ~ms per read. | Driver registers cannot be read while moving (code refuses all commands except `WHERE`). A 1 kHz loop cannot tolerate this. | Use a hardware UART, as `firmware/src/hal_max32690.c` does (UART1). |
| 8 | Float math (`sqrtf`, accumulators) inside the 40 kHz ISR; `MFLOAT_ABI ?= softfp` in the generated Makefile. | ISR load not measured. **TODO:** measure; add the 1 kHz loop + SSI reads on top. | — |
| 9 | Header comment says `DIR_INVERT = { true, false, true }` but the code has `{ false, false, true }`. | Stale comment only. | Fix the comment when next editing. |
| 10 | `project.mk` has no `-u _printf_float -u _scanf_float` although the code needs it (see the [README](../firmware/bringup/test_motor/README.md)). | Possible blank float output. | Add the flag. |

Resolution comparison (nominal ratios, from `SCALE[]` and 1.8° motors): J1 joint step = 1 / 10185.9 rad ≈ 0.0056°; a 14-bit motor-shaft encoder count is 1 / (16384 × 20) rev of J1 ≈ 0.0011°. The encoder is finer than the step, so it can verify and correct at sub-step level. It does **not** see belt stretch, backlash or compliance after the motor shaft.

## 3. Differences to the main firmware (`firmware/`)

| Item | `test_motor` (tested on bench) | `firmware/` (`s4_config.h`, `hal_max32690.c`) |
|---|---|---|
| Axes | J1, Z, J2 | J1, Z, J2, J3 |
| TMC2209 address | J1 = **2**, Z = 1, J2 = **0** | `S4_TMC_ADDR = {0,1,2,3}` (J1, Z, J2, J3) |
| STEP/DIR | J1 P2.28/P2.29, Z P2.24/P2.25, J2 P0.7/P0.8 | P0.7/P0.8, P0.9/P0.10, P0.11/P0.12, P0.13/P0.14 (ASSUMED except J1) |
| EN | MCU controlled (P0.10, P0.23, P2.26) | tied to GND |
| TMC UART | software UART, TX P0.9, RX P2.11 | hardware UART1 |
| IRUN | 0.6 A | 1.0 / 1.0 / 1.0 / 0.7 A |
| IHOLD | 0.4 / 0.5 / 0.4 A | 0.5 / 0.6 / 0.5 / 0.35 A |
| J2 microstep | 1/32 (`MRES = 3`) | `S4_USTEP = 16` for all axes |
| J2 scale | 16297.466 × 0.5 | 16:1 nominal |
| Z VMAX / AMAX | 30 mm/s, 400 mm/s² | 0.03 m/s, 0.4 m/s² (same) |
| J1 / J2 VMAX, AMAX | 1.5 / 2.0 rad/s, 8 / 10 rad/s² | same |

**Consequences:** (a) the tested P0.7/P0.8 are J2 in `test_motor` but J1 in `firmware/` — the "tested" label in [`wiring.md`](wiring.md) for J1 refers to the old mapping; (b) `test_motor` shows the physical J1/J2 driver swap (addresses 2/0 and STEP/DIR pairs). The main firmware must adopt this map (and the J2 scale question) before it is flashed. These are **not** changed here; they are listed as TODOs in the README.

## 4. Closed loop and FOC: what is realistic

The TMC2209 is a STEP/DIR driver with its own internal current control. **It cannot run FOC from an external encoder.** There are three levels:

1. **Closed-loop stepping on TMC2209 (recommended next step, already coded).** `firmware/src/controller.c` reads the 4 MT6701 encoders every 1 ms, forms `e = N·q_ref − θ_enc`, runs a PI loop with feed-forward `N·qd_ref`, and sets the STEP rate (field-lead limited to 0.8 full steps, slip counter). It is verified only in the host test (simulated robot) and the MATLAB simulation — **not yet on hardware**. Suggested bench order:
   1. Add the encoders to a `test_motor` copy in **read-only** mode: print `enc_deg` next to `position/SCALE` in `WHERE`; log the difference over long moves. This gives measured slip, backlash and the J2 ratio.
   2. Port the hardware-UART TMC driver and SSI read into the bring-up project (or flash `firmware/` with the corrected pin map).
   3. Enable `LOOP CLOSED` for one axis at low `SPEED`, verify polarity (`S4_ENC_INVERT`, `S4_DIR_INVERT`), then all axes.
   4. Then evaluate SpreadCycle vs StealthChop and a lower IHOLD.
2. **Closed loop + current scaling.** Because the loop knows the lead angle, `IRUN` could be reduced at low load. Needs a hardware UART for runtime `IHOLD_IRUN` writes; gain is mainly heat and noise. Optional.
3. **True FOC (needs different drive hardware).** A stepper is a 2-phase machine (50 pole pairs for a 1.8° motor, so the electrical angle repeats every 16384/50 ≈ 328 encoder counts on a 14-bit encoder — adequate). FOC requires: per-motor 2 half-bridges (or integrated FOC driver), phase-current sensing, current loop at ≥ 20 kHz, electrical-zero alignment at start-up, and the encoder read synchronous with the PWM. Options:
   - Dedicated FOC controller + gate driver per motor (Trinamic TMC4671 + TMC6100/6200 class parts; **TODO: verify datasheets, supply voltage and current rating for 17HS4401 at 1.7 A**).
   - MCU-side FOC on MAX32690: 4 motors × (4 PWM + 2 ADC) — **TODO: check timer/PWM channel and ADC availability**, and CPU budget (SSI + Park/Clarke + PI × 4 at 20 kHz).
   Neither fits the existing TMC2209 boards, so this is a hardware redesign. Decide only after step 1 data show that the closed-loop stepper cannot meet accuracy, speed or heating targets.

**Joint-side vs motor-side encoders.** Calibration (`POE-P-GMM`) targets the joint angle. With motor-shaft encoders only, belt backlash/stretch is part of the unmodelled error. If the plate calibration residuals stay large after closed-loop control, consider an extra joint encoder on J1 and J2, or add the backlash model (listed as TODO in the README).

## 5. Suggested actions (not performed)

| Priority | Action |
|---|---|
| 1 | Add `-u _printf_float -u _scanf_float` to `firmware/bringup/test_motor/m4/project.mk` if float output fails. |
| 2 | Wire the MT6701 SSI (shared CLK/CSN) and add a read-only encoder print to `test_motor`; log slip and J2 ratio. |
| 3 | Resolve `J2_CAL = 0.5`: update `firmware/include/s4_config.h` gear/microstep and `scara4_ctrl_params.m` only after the cause is known. |
| 4 | Update `firmware/src/hal_max32690.c` with the tested STEP/DIR/EN/UART pins and TMC addresses. |
| 5 | Measure the 40 kHz ISR time and the 1 kHz loop time on hardware. |
| 6 | Decide on FOC hardware only after the closed-loop stepper bench data. |
