# `test_motor` — 3-axis open-loop bring-up firmware (MAX32690 EV kit)

Standalone CodeFusion Studio / MSDK project used to prove the real motors and TMC2209 drivers on the bench **before** the encoder-based firmware in [`../../src`](../../src) is flashed. It is **not** part of the `firmware/host_test` build.

| Item | Value (taken from `m4/src/main.c`, "SCARA4 open-loop controller v5.4") |
|---|---|
| Axes | `J1`, `Z`, `J2` (3 axes; **no J3, no syringe pump, no encoders**) |
| Loop | Open loop, 40 kHz step ISR (`TMR0`), software-UART to the TMC2209s (19200 baud, `TMR1` bit timing) |
| Console | 115200 8N1 |
| TMC2209 addresses | `J1` = 2, `Z` = 1, `J2` = 0 |
| STEP / DIR / EN | J1 `P2.28`/`P2.29`/`P0.10`, Z `P2.24`/`P2.25`/`P0.23`, J2 `P0.7`/`P0.8`/`P2.26` |
| TMC UART | TX `P0.9` (via 1 kΩ) / RX `P2.11` on the shared PDN_UART bus |
| Microsteps | J1 1/16, Z 1/16, J2 1/32 |
| Currents | IRUN 0.6 A, IHOLD 0.4 / 0.5 / 0.4 A (J1 / Z / J2) |
| Commands | `ZERO`, `MOVE x y z`, `MOVEJ j1 z j2`, `WHERE`, `SPEED p`, `DRV`, `DIAG`, `EN`, `FAULTS [CLEAR]`, `CLEAR`, `ENABLE`/`DISABLE`, `OFF`/`ON` (no stop command, per project rule) |

## Layout

```
test_motor/
├── test_motor.code-workspace   CodeFusion Studio workspace
├── .cfs/                       CFS config (max32690-tqfn.cfsconfig, gdb_toolbox scripts)
└── m4/                         MSDK project (Makefile, project.mk, config.mk, memory.ld, soc_init.*)
    └── src/main.c              the whole controller (single file)
```

`m4/build/` and `m4/flash.log` are generated and git-ignored.

## Build

Open `test_motor.code-workspace` in CodeFusion Studio and build/flash the `m4` project.

> [!WARNING]
> The `main.c` header says `project.mk` needs `PROJ_LDFLAGS += -u _printf_float -u _scanf_float` (the code prints `%.3f` and parses floats with `sscanf("%f")`). A search of `project.mk`, `config.mk`, `Makefile` and the `.cfsconfig` in this copy finds **no** such flag, so float `printf`/`scanf` may not work with this checkout. Add the line to `m4/project.mk` if `WHERE` prints blanks or `MOVEJ` rejects numbers (not changed here — TODO: confirm on hardware).

## Why it matters

It contains the only **tested** pin map and TMC2209 address order. Differences to the main firmware are listed in [`docs/test_motor_analysis.md`](../../../docs/test_motor_analysis.md) together with the closed-loop / FOC plan.
