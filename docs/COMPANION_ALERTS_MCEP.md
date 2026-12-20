# Companion sound & light alerts (MCEP v4 + CLI)

This opt-in accessory feature changes no LoRa packet or standard companion
opcode. All **10 companion boards** across **ARM (`nRF52840`)**, **Xtensa
(`ESP32-S3`)**, and **RISC-V (`ESP32-C6`)** advertise exact hardware
capabilities as versioned `(feature_id, version)` pairs in **MCEP v4 `SUB_INFO` (`0x70 0x00`)**.
All alert configuration, preview, and silence actions use standard Companion CLI (`CMD_RUN_CLI_COMMAND`), matching all other settings.

Illustrated wiring guides for every board are located in
[`docs/alerts/README.md`](alerts/README.md).

## Board pinout & MCEP v4 feature matrix

| Board | ISA / MCU | Piezo A (`SINGLE`/`BRIDGE`) | Piezo B (`BRIDGE`) | External LED (+3.3 kΩ) | Onboard LED | `outputs` mask | MCEP v4 alert features |
|---|---|---|---|---|---|---:|---|
| `t096` | ARM / nRF52840 | `P3-3 / D31` (`P0.31`) | `P3-4 / D29` (`P0.29`) | `P3-7 / D45` (`P1.13`)\* | `P0.28` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `t114` | ARM / nRF52840 | `P2-10 / D31` (`P0.31`) | `P2-11 / D29` (`P0.29`) | `P2-12 / D30` (`P0.30`) | `P1.03` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `promicro` | ARM / nRF52840 | `Pin 12 / 106` (`P1.06`) | `Pin 8 / 024` (`P0.24`) | `Pad 107` (`P1.07`) | `P0.15` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `t-echo` | ARM / nRF52840 | `CN1-9` (`P0.06`) | `CN1-7` (`P1.07`) | `CN1-6` (`P1.06`) | `P0.15` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `mesh-pocket` | ARM / nRF52840 | `P1-5` (`P0.07`) | `P1-6` (`P0.06`) | *(none)* | `P0.13` | `0x07` | `alerts:1, alert_piezo:1, alert_focus:1, alert_reminder:1` |
| `heltec-v3` | Xtensa / ESP32-S3 | `J3-15` (`GPIO4`) | `J3-17` (`GPIO6`) | `J3-18` (`GPIO7`) | `GPIO35` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `heltec-v4` | Xtensa / ESP32-S3 | `J3-15` (`GPIO4`) | `J3-17` (`GPIO6`) | `J2-13` (`GPIO47`) | `GPIO35` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `t3s3` | Xtensa / ESP32-S3 | `JP2-12` (`GPIO15`) | `JP2-13` (`GPIO16`) | `JP2-7` (`GPIO47`) | `GPIO37` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `xiao-c6` | RV32 / ESP32-C6 | `D6` (`GPIO16`) | `D7` (`GPIO17`) | `D4` (`GPIO22`)\*\* | `GPIO15` | `0x0F` | `alerts:1, alert_piezo:1, alert_ext_led:1, alert_focus:1, alert_reminder:1` |
| `heltec-paper` | Xtensa / ESP32-S3 | *(none)* | *(none)* | *(none)* | `GPIO18` | `0x01` | `alerts:1` |

\* On `t096`, use `D45 (P1.13)` only when optional U8 SPI flash is not fitted.  
\*\* On `xiao-c6`, omit the external LED on `D4 (GPIO22)` if external I2C sensors are wired to `D4/D5`.

## Hardware PWM & electrical details

* **Passive piezo only**: use a passive ceramic/brass piezo transducer suitable
  for direct GPIO drive (never an active buzzer or low-impedance speaker).
  For single-ended operation connect Piezo A and GND; for differential bridge
  operation connect the transducer across Piezo A and Piezo B without grounding
  either pin.
* **External LED**: active-high output with a series resistor (3.3 kΩ starting
  value), placed in high-impedance (input disconnected) state when idle.
* **Tiny rhythm**: ~3,000 Hz (55 ms) → 45 ms gap → ~3,367 Hz (75 ms).
  External LED emits two 500 ms pulses separated by a 500 ms gap.
* **Hardware drivers (`src/hal/alert_pwm.c`)**:
  * **nRF52840 (ARM)**: `PWM1` (2 kHz & Tiny EasyDMA) + `PWM2` (2×500 ms ext LED EasyDMA) run independently of RF TX.
  * **ESP32-S3 (Xtensa)** & **ESP32-C6 (RV32)**: bare-metal `LEDC` hardware PWM clocked from 40 MHz `XTAL_CLK` (`DUTY_RES=8`, `OUT_INV_SEL` hardware inversion on Piezo B for zero-skew differential bridge) + non-blocking millisecond state machine for Tiny and external LED double-flash.

## MCEP v4 Discovery & BLE Focus

`MCEP_SUB_INFO` (`0x70 0x00`) returns `MCEP_VERSION = 4` with a versioned feature list (no legacy 32-bit `caps` bitmask):

```text
[0]          0x70  MCEP_OPCODE
[1]          0x00  MCEP_SUB_INFO
[2]          4     MCEP_VERSION
[3]          u8    board_id (1..10)
[4]          u8    role (1=repeater, 2=companion)
[5..8]       u32   fw_counter (LE32)
[9]          u8    ver_len (L)
[10..10+L-1] char  fw_ver
[10+L]       u8    feat_count (N)
[11+L..]     N × { u8 feat_id, u8 feat_ver }
```

Alert feature IDs (all `v1`):
* `0x12` (`alerts`) — Companion alerts CLI (`alert`, `set alert.*`, `alert test`, `alert stop`, `alert off`)
* `0x13` (`alert_piezo`) — Passive piezo (`single`/`bridge`, `tiny`/`two`/`three`, quiet hours)
* `0x14` (`alert_ext_led`) — External LED output (`ext`)
* `0x15` (`alert_focus`) — BLE open-chat sound focus suppression (`0x70 0x07`)
* `0x16` (`alert_reminder`) — Offline repeat reminder (`set alert.reminder`)

* **BLE Focus (`0x70 0x07`, BLE only)**:
  `70 07` clears private chat focus; `70 07 <32-byte peer key>` sets or refreshes a 12-second focus lease. Reply `70 07`.
  Focus suppresses only sound for that private chat, not LED or other senders. Disconnect clears focus.

Native preference pairs use additive tagged rows and confirmed readback across
all 3 ISAs; an occupied unrecognized or invalid sector prevents alert writes and
reports `saved:0`.

## CLI commands (Companion console / USB Serial / BLE)

All alert settings and actions are controllable via Companion CLI
(`CMD_RUN_CLI_COMMAND`, including `XX|` prefixed commands):

| Command | Description |
|---|---|
| `alert` / `get alert` | Show compact status (`led`, `tone`, `pat`, `quiet`, `rem`, `out`, `saved`) |
| `alert help` / `alert ?` | One-line command summary |
| `set alert <led> <tone> <pat> <quiet> [rem]` | Atomically apply full profile (and optional reminder) in one command |
| `alert test [<led> <tone> <pat>]` | Play local preview of active or draft profile (ignores quiet hours; alias `alert preview`) |
| `alert stop` | Immediately silence an active alert |
| `alert off` | Disable LED and buzzer outputs (preserves quiet hours) |
| `get alert.led` / `set alert.led <off\|stock\|ext\|0\|1\|2>` | Select LED output (`onboard`/`external` aliases accepted; `ext` validated per board) |
| `get alert.tone` / `set alert.tone <off\|single\|bridge\|0\|1\|2>` | Select piezo output (`alert.buzzer` alias accepted; validated per board) |
| `get alert.pattern` / `set alert.pattern <tiny\|two\|three\|0\|1\|2>` | Select alert rhythm (`tiny` 3000→3367 Hz, `two`, `three` pulses) |
| `get alert.quiet` / `set alert.quiet <off\|HH:MM-HH:MM>` | Set or disable quiet hours (also accepts `HH:MM HH:MM`, `none`, `0`) |
| `get alert.reminder` / `set alert.reminder <off\|0..1440>` | Set offline repeat interval in minutes (`0`/`off` disables; piezo boards only) |
| `mcep` / `mcep features` | Show MCEP v4 info and versioned feature list (`mcrs` kept as alias) |
