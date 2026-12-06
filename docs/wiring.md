# MAX32690 Wiring & Pin Map

Derived directly from [`firmware/src/hal_max32690.c`](../firmware/src/hal_max32690.c). Unless marked **tested**, pin assignments are **ASSUMED** — verify against your physical wiring and Analog Devices MSDK board definitions before flashing.

## 1. Stepper Drivers (`TMC2209` SilentStepStick)

- **Arm axes (`J1`, `Z`, `J2`, `J3`):** 4x TMC2209 sharing one single-wire UART bus (`TMC_UART = MXC_UART1`, `115200` baud).
  - Wiring: `UART1 TX -> 1 kohm -> PDN_UART` of all four drivers; `UART1 RX -> PDN_UART`.
  - `MS1`/`MS2` address straps: `J1 = 0`, `Z = 1`, `J2 = 2`, `J3 = 3`.
  - `EN` tied to `GND` (always enabled; required because the T8 8 mm leadscrew is **NOT self-locking**).
  - `Rsense = 0.11 ohm`.
- **Syringe pump (axis 5):** `STEP`/`DIR` only (no UART connection to the shared bus).

| Signal | J1 (addr 0) | Z (addr 1) | J2 (addr 2) | J3 (addr 3) | Status |
|---|---|---|---|---|---|
| `STEP` | `P0.7` (**tested**) | `P0.9` | `P0.11` | `P0.13` | J1 tested; Z/J2/J3 **ASSUMED** |
| `DIR` | `P0.8` (**tested**) | `P0.10` | `P0.12` | `P0.14` | J1 tested; Z/J2/J3 **ASSUMED** |

## 2. Encoders (`MT6701` 14-bit SSI, 3.3 V)

All four MT6701 encoders are read in one bit-banged ~1 MHz SSI burst (`hal_ssi_*`):

| Signal | Pin | Notes | Status |
|---|---|---|---|
| `SSI_CSN` | `P1.0` | Shared chip-select (output) | **ASSUMED** |
| `SSI_CLK` | `P1.1` | Shared clock (output) | **ASSUMED** |
| `SSI_DO[0]` (`J1`) | `P1.2` | Input, internal pull-up | **ASSUMED** |
| `SSI_DO[1]` (`Z`) | `P1.3` | Input, internal pull-up | **ASSUMED** |
| `SSI_DO[2]` (`J2`) | `P1.4` | Input, internal pull-up | **ASSUMED** |
| `SSI_DO[3]` (`J3`) | `P1.5` | Input, internal pull-up | **ASSUMED** |

## 3. Home Limit Switches (`HOME_ACTIVE_LOW = 1`, pull-up)

| Axis | Pin | Notes | Status |
|---|---|---|---|
| `J1` | `P2.0` | Active-low microswitch | **ASSUMED** |
| `Z` | `P2.1` | Active-low microswitch (homed first, upward) | **ASSUMED** |
| `J2` | `P2.2` | Active-low microswitch | **ASSUMED** |
| `J3` | `P2.3` | Declared in HAL, unused in firmware (`S4_HOME_DIR[3] = 0`; J3 zero = power-up pose) | **ASSUMED** |

## 4. Peripherals & CodeFusion Studio Note

- **Host console UART:** `MXC_UART_GET_UART(CONSOLE_UART)` (`115200` baud).
- **Timers:** `MXC_TMR0` (`TMR0_IRQn`, priority `0`) = `40 kHz` step generator ISR; `MXC_TMR1` (`TMR1_IRQn`, priority `1`) = `1 kHz` control loop.
- **GPIO setup in CodeFusion Studio:** every output pin must have its output driver enabled (`outen = 1`) and `VDDIOH` (`MXC_GPIO_VSSEL_VDDIOH`) configured cleanly (this was the fix required during the first J1 motor test).
