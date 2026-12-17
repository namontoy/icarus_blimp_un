# Wiring v4: one ESP32-S3-WROOM CAM, and a PMW3901 for optical flow

> **Status:** plan, 2026-12-17 (the logic battery on GPIO3 added the same day). Nothing in it
> has been wired or measured yet.
>
> **Lineage.** Rev 2 (`docs/inter-board-link-plan.md`, drawn in the artifact «Cableado del
> blimp, revisión 2») is the wiring that flew: an ESP32-S3-Zero flight controller with a forward
> ESP32-CAM on UART1 and a downward camera on UART2. Rev 3 (`docs/s3-wroom-cam-wiring-plan.md`,
> 2026-10-19) proposed one ESP32-S3-WROOM CAM in place of the S3-Zero and the forward camera; it
> was never built. **v4 starts from rev 3** and makes three changes:
>
> 1. **The downward camera is removed**, with its UART, its 5 V feed and its passives.
> 2. **The PING))) ultrasonic backup altimeter is removed**, with its divider.
> 3. **A PMW3901 optical-flow sensor module, on SPI, takes their place** and faces the floor.
>
> **Decisions taken with the team on 2026-12-17:**
>
> - The flight controller is **our own ESP32-S3-WROOM CAM (N16R8, OV3660)**, the board that has
>   been the downward optflow camera since 2026-11-03. It becomes flight controller plus forward
>   camera, as rev 3 proposed. Rev 3 assumed an OV2640; v4 assumes the OV3660.
> - **VL53L1X XSHUT is no longer wired**, and its pin goes to the PMW3901. **The PMW3901's MOT and
>   RESET pins are not wired either.** The flow is polled, and the chip is reset over SPI.
> - The PMW3901 module is fed from **3.3 V**.
> - **The logic battery gets its own ADC pin, GPIO3** (ADC1_CH2). To free it, the PMW3901's NCS
>   moves to **GPIO0** and its MISO to **GPIO38** (see "The pin budget"). The microSD slot stays
>   unused, as in rev 3, but that frees nothing new: its lines are GPIO38–40, already the
>   PMW3901's.
>
> Everything rev 3 decided that these changes don't touch is kept: the camera pins, the
> shared I²C bus, the motor pins, motors on MCPWM, power and mechanics, and the build phases A–D.
> This document repeats what a wiring session needs and refers to rev 3 for the reasoning behind
> it.

## Context

Rev 3 still had two MCUs and one wired link: the flight controller, and the downward camera on
UART1 (GPIO39/40). v4 removes that camera, so the blimp has **one MCU and no inter-board link at
all**:

```mermaid
flowchart LR
  FC["ESP32-S3-WROOM CAM N16R8<br/>flight controller + forward camera (OV3660)<br/>balloon detector runs here"]
  SENS["MPU-6050 · QMC5883L · BME280 · VL53L1X<br/>I²C on GPIO4/5, shared with the camera's SCCB"]
  FLOW["PMW3901 module, faces the floor<br/>SPI on GPIO0/38/39/40"]
  DRV["2 × DRV8833 → 4 thrusters"]
  BAT["Motor and logic battery dividers<br/>ADC1 on GPIO1 and GPIO3"]
  FC --- SENS
  FC -- "SPI2 · mode 3 · ≤ 2 MHz" --- FLOW
  FC --- DRV
  FC --- BAT
```

What this buys:

- **One board to flash** for the whole vehicle. Nothing crosses a UART any more, so the binary
  protocol of `docs/inter-board-link-plan.md` (`STATE`, `FLOW`, `BOOT`, …) is not needed for
  flight. That plan's ESP32-CAM flashing rules, role strap and boot-reset handling stop applying.
- **Flow from a dedicated chip.** The PMW3901 is the standard choice for this job (Crazyflie Flow
  deck v2, esp-drone's extension board, `docs/sensor-fusion-plan.md` §1.2's recommendation). It is
  the pairing that deck uses: PMW3901 for flow, VL53L1X for the height that scales it.
- **Less load on the 5 V step-up.** Rev 2 estimated the downward camera at 100–180 mA typical and
  300–500 mA peaks, and the PING))) draws about 30–35 mA. The PMW3901 module adds only a small
  3.3 V load. These are estimates; nothing has been measured.

What it costs:

- **No raw image from below.** The PMW3901 reports motion counts and a quality figure, not
  frames. The `optflow_cam` work (matcher, sub-pixel fits, rail calibrations) stays in the repo
  as a bench project and as a reference for calibration, but it no longer flies.
- **No backup altimeter.** The PING))) was parked and never tested in that role (CLAUDE.md,
  "Altitude sensing"). Without it, the VL53L1X is the only height source, and the
  open question of its range at 2.25 m under room light matters more: the flow's scale depends
  on that height too. The barometer stays on the bus but is not handed to `core/` (a read glitch,
  docs/10).
- **No hard reset for the ToF.** Without XSHUT, a wedged VL53L1X can only be recovered by
  `i2c_master_bus_reset()` or a power cycle. The firmware never drives XSHUT in flight today: it
  is used only by the bench option `tof -x`, and the breakout pulls XSHUT up by itself.

---

## The pin budget

Rev 3's map used every free GPIO. v4's removals free three pins:

| GPIO | Rev 3 | v4 |
|---|---|---|
| 3 | PING))) SIG | free |
| 39 | UART1 TX → CAM-DOWN | free |
| 40 | UART1 RX ← CAM-DOWN | free |

The PMW3901 needs four SPI lines: SCLK, MOSI, MISO and NCS (chip select). MOT (its motion
interrupt, active low) and NRESET are optional:

- **MOT is not needed.** The chip adds up motion between reads, and one burst read of the motion
  registers returns it and clears it. The control task can read the chip at its own 50 Hz tick
  without the interrupt.
- **NRESET is not needed.** A write of `0x5A` to the power-up reset register `0x3A` resets the
  chip over SPI, which is what the common drivers do at init. The module keeps NRESET high itself
  (to be checked, item 4 below).

The fourth line comes from **XSHUT on GPIO38**. A fifth signal is wanted too: **the logic
battery's voltage**, which rev 2 planned as an optional ADC on the S3-Zero's GPIO3 and never
wired. It must be an ADC1 pin:

- **ADC1 is GPIO1–10, ADC2 is GPIO11–20.** On this board GPIO4–10 are the I²C bus and the
  camera, so ADC1 leaves only GPIO1 (the motor battery), GPIO2 (RR IN3) and GPIO3.
- **ADC2 is out.** Wi-Fi uses ADC2 on the S3, and the blimp's access point is always on, so an
  ADC2 read can fail while the radio holds it.
- **Leaving the microSD slot unused frees nothing new.** The slot runs in 1-bit mode on GPIO38,
  39 and 40 only, which rev 3 already took and v4 gives to the PMW3901.

So GPIO3 goes to the logic battery, and the SPI line it would have carried moves to the only pin
left on the board, **GPIO0**, the BOOT strap. Only a line that wants to be high at reset can live
there, and that is NCS. The split is **NCS on 0, MISO on 38, SCLK on 39, MOSI on 40, and the
logic battery on 3**.

Nothing is spare afterwards. If MOT, RESET, XSHUT or a sensor interrupt is ever needed, the only
pins left are 43/44 (losing the CH343 bench link that `tcview` uses) or 19/20 (losing the native
USB console). Neither is recommended. A battery monitor on the I²C bus (an INA219 at `0x40` or an
ADS1115 at `0x48`) was the alternative that costs no pin; on 2026-12-17 the team chose the
divider, which needs no new part.

### If a pin is ever needed

The PMW3901's MOT pin stays unconnected on purpose (polling is enough, above). If one more pin is
ever needed, these are the last resorts, each with a cost:

| Option | What you get | What it costs |
|---|---|---|
| **GPIO48** (on-board RGB LED) | One general-purpose pin; no ADC | The status LED. Unless the LED is removed or its trace cut, it receives whatever the pin carries and lights up at random |
| **GPIO43 / 44** (CH343 USB-serial link) | Two pins in theory, one in practice | The `tcview` link used to calibrate the forward camera. The CH343 drives 44 whenever it has power, so only 43 is really usable, and 43 toggles at every boot with the chip's boot messages |
| **GPIO19 / 20** (native USB) | Two pins | The USB console and flashing over USB. Not recommended |
| **I/O expander on the I²C bus** (PCF8574 or MCP23017 at `0x20`) | 8 or 16 extra pins, no GPIO used | About 1–2 g and a part to buy. Slow, so it suits signals like XSHUT or an LED, not fast interrupts or PWM |

Try them in that order: the expander first if the signal is slow, GPIO48 if it must be a real
GPIO. Anything new should hang on the I²C or SPI buses already there, not on new pins.

### For the future: a battery monitor on the I²C bus

The team liked this idea on 2026-12-17 and keeps it for later; v4 uses the dividers because they
need no new part.

- **INA219 or INA226** (`0x40`–`0x4F`, set by its address pads) measures a rail's voltage and its
  current through a small shunt. One per battery gives both cells' voltage and current: the
  logic-rail and motor currents that rev 2, rev 3 and this plan keep asking to measure. The motor
  rail peaks near 6 A, so its shunt must be sized for that, much smaller than the common 0.1 Ω.
- **ADS1115** (`0x48`–`0x4B`) is a 16-bit, 4-channel ADC that reads both dividers: voltage only,
  more precisely than the S3's ADC.
- Either chip **gives GPIO1 and GPIO3 back**, the only ADC1 pins outside the camera.
- The bus holds `0x0D`, `0x29`, `0x3C`, `0x68` and `0x76`, so nothing collides in `0x40`–`0x4F`.
- Cost: about 1–2 g per board, a part to buy and a driver. The part figures here are from the
  datasheets as remembered, not re-read: check them before buying.

### Which line goes on which pin

The rule from rev 3 still holds for the motors: a DRV8833 input that reads high at reset runs its
motor until `motors_init()` claims the pin. The SPI lines are less sensitive to reset levels, but
one of them matters: **NCS must be high whenever the S3 is not talking to the chip**, or the chip
reads whatever SCLK and MOSI do during boot as commands. The init sequence resets the chip
anyway, but it is better if it never sees garbage.

- **GPIO0 → NCS, with a 10 kΩ pull-up to 3V3.** GPIO0 must read high at reset, or the chip
  starts in download mode; NCS must be high at reset, so that the sensor ignores the bus. One
  pull-up serves both. Only the S3 and the pull-ups ever touch the line, so nothing can pull it
  low during boot. Pressing BOOT only selects the sensor, which does no harm, and flashing goes
  over native USB without the button. The firmware drives NCS as a plain GPIO, not through the
  SPI peripheral (see "Firmware consequences": the PMW3901 needs delays with NCS held low). A
  motor line could not go here, because the pin is high at reset, and neither could MISO: a
  sensor that drove MISO low before its init would stop the boot.
- **GPIO38 → MISO.** MISO is the only line the S3 never drives. GPIO38 is the microSD slot's CMD
  line and may have a pull-up, which is harmless on an input.
- **GPIO39 → SCLK.** The PMW3901 uses SPI mode 3, where the clock rests high, so a pull-up on
  the SD line does no harm.
- **GPIO40 → MOSI.** Same reasoning: a pull-up is harmless on a line that only matters while NCS
  is low.
- **GPIO3 → the logic battery, ADC1_CH2.** A 100 k + 100 k divider after S2 with 100 nF to GND,
  the same as the motor battery's on GPIO1, so a full cell (4.2 V) reads 2.1 V, inside the ADC's
  range at 12 dB attenuation. GPIO3 is a strap pin (JTAG source), and the strap is read only if
  the `STRAP_JTAG_SEL` eFuse has been burned, which factory chips have not. Even then the
  divider's mid-level would only change the JTAG routing, not stop the boot (checked by item 5
  below).

GPIO39 and 40 are also the pad-JTAG pins MTCK and MTDO. With factory eFuses, JTAG goes over USB
and these pins are plain GPIOs. Their reset-time pulls are to be measured (item 3).

The S3's SPI2 (FSPI) peripheral reaches any pin through the GPIO matrix. The matrix limits the
clock to well above the PMW3901's 2 MHz maximum, so no IO-MUX pins are needed. SPI0/1 belong to
the flash and the octal PSRAM, and the camera uses the LCD_CAM peripheral, not SPI, so SPI2 is
free.

---

## Pin map, v4

| GPIO | Function | vs rev 3 |
|---|---|---|
| 1 | ADC: motor battery, after S1, 100 k + 100 k divider, 100 nF to GND | same |
| 2 | DRV8833 #2 IN3 (RR) | same |
| 3 | **ADC: logic battery**, after S2, 100 k + 100 k divider, 100 nF to GND | was PING))) SIG |
| 4 / 5 | I²C SDA / SCL: MPU-6050, QMC5883L, BME280, VL53L1X **and the camera's SCCB** | same pins; sensor set updated (below) |
| 6–13, 15–18 | camera (on board) | same |
| 14 | DRV8833 #2 IN4 (RR) | same |
| 21 | DRV8833 #1 IN4 (RL) | same |
| 38 | **PMW3901 MISO** | was VL53L1X XSHUT |
| 39 | **PMW3901 SCLK** | was UART1 TX → CAM-DOWN |
| 40 | **PMW3901 MOSI** | was UART1 RX ← CAM-DOWN |
| 41 / 42 | DRV8833 #1 IN1 / IN2 (FL) | same |
| 47 | DRV8833 #1 IN3 (RL) | same |
| 45 / 46 | DRV8833 #2 IN1 / IN2 (FR) | same |
| 48 | WS2812 status LED (on board) | same |
| 19 / 20 | native USB: console and flashing | same |
| 43 / 44 | UART0 ↔ CH343: bench link for `tcview` | same |
| 35–37 | octal PSRAM | n/a |
| 0 | **PMW3901 NCS**, 10 kΩ pull-up to 3V3; still the BOOT strap and button | was the BOOT button only |
| — | VL53L1X XSHUT and INT, MPU-6050 INT, QMC5883L DRDY, **PMW3901 MOT and NRESET** | **unconnected** |

The motor map is rev 3's, so the MCPWM table there (`docs/s3-wroom-cam-wiring-plan.md`, "Motors
move from LEDC to MCPWM") applies unchanged. As in rev 3, DRV8833 #1 carries FL and RL and #2
carries FR and RR, so a driver fault costs one side. The driver names follow `motor_id_t` and
the link packets. Their mirroring against `core/`'s frame stays in the motor map (`motormap`,
AGENTS.md), never in the wiring.

### The S3-Zero takes the same wiring but for one pin

GPIO3, 38, 39 and 40 are all free on the S3-Zero as well (checked in the firmware 2026-12-17:
nothing in `i2c_tools` uses them; GP3 is an edge pad, 38–40 are back pads), and the downward
camera's wire to GPIO18 is no longer needed there either. GPIO0 is only the S3-Zero's BOOT
button, not a pad, so there **NCS goes to the spare back pad GPIO41**, which the firmware does not
use either. Everything else lands on the same pin numbers, so **the PMW3901 and the logic-battery
divider can be wired to the v2 board**, and the driver, the console command, the flow data and
the second battery reading can be proven on the vehicle that flies today, before the board
change (Phase 0 below). NCS is a Kconfig default per board; the other defaults hold for both.

---

## The SPI bus

| Setting | Value | Why |
|---|---|---|
| Host | SPI2 (FSPI) | SPI0/1 are the flash and PSRAM |
| Mode | 3 (CPOL = 1, CPHA = 1) | the PMW3901's mode |
| Clock | 2 MHz at most; start at 1 MHz | the chip's limit; a short harness carries it easily |
| NCS | GPIO, driven by the driver | the chip needs delays between the address and the data, with NCS held low |
| Devices | the PMW3901 only | no other device shares the bus |

The harness runs from the flight controller (whose position is fixed by the forward camera's
FPC) to the PMW3901 at the bottom of the gondola. Keep it short, run a ground wire in the same
bundle, and twist SCLK with that ground. At 2 MHz, a 10–20 cm harness should need nothing more.
If the scope shows ringing on SCLK, a 33–100 Ω series resistor at the S3 end is the usual fix.
That is reasoned, not measured; Verification E checks it.

## The I²C bus

Rev 3's shared bus (`docs/s3-wroom-cam-wiring-plan.md`, "The shared I²C bus") still holds, with
the sensor set as it is now (CLAUDE.md, "Hardware facts that shape code"):

| Device | Address |
|---|---|
| OV3660 SCCB | `0x3C` |
| MPU-6050 | `0x68` |
| QMC5883L | `0x0D` |
| BME280 | `0x76` |
| VL53L1X | `0x29` |
| If a GY-88 returns: HMC5883L / BMP180 | `0x1E` / `0x77` |

No addresses collide. Rev 3's rules carry over: the camera attaches to the existing
`tool_bus_handle`, `i2cconfig` refuses to rebuild the bus while the camera owns a device on it,
and the pull-ups, now from the camera board and the breakouts in parallel, are to be measured.

---

## Power and mechanics

Rev 3's section applies, with these changes:

- **PMW3901 on 3V3.** The module is fed from the flight controller's 3V3 pin, with the I²C
  breakouts. That pin is the board's LDO, which also feeds the S3, the camera's regulators and
  probably the CH343. Rev 3 already asked to read the LDO's part number before trusting its
  headroom. The PMW3901 adds a small load to it (datasheet figure to be read off; the chip has no
  illuminator).
- **Its I/O levels.** The PMW3901's core runs at about 1.9 V, and its I/O at VDDIO (1.8–3.6 V).
  A module fed at 3.3 V normally ties VDDIO to 3.3 V, so its pins match the S3's. If the module
  ties VDDIO to its 1.9 V regulator instead, the S3's 3.3 V outputs would need level shifting.
  Item 4 below checks it.
- **The logic-battery divider** sits after S2, like the motor battery's after S1, so it draws
  nothing with the switch open and about 21 µA (4.2 V over 200 kΩ) with it closed.
- **Removed loads on the 5 V step-up:** the downward camera and the PING))). The step-up and F2
  keep their rev 2 sizes; nothing needs re-sizing for v4. The peak current is lower than rev 3's,
  by reasoning; measure it before trusting that.
- **Placement of the PMW3901.**
  - It faces straight down, at the bottom of the gondola, next to the VL53L1X, so that both look
    at the same patch of floor.
  - Its view (about 42°) and the ToF's cone (rev 2 asks for a clear cone of about 40° under the
    ToF) must both stay clear of the gondola, of each other's board, and of wires.
  - Its own minimum distance (about 80 mm) is no constraint at flight height. While the blimp sits
    on the floor, it reads nothing useful.
  - Its axes go into a mounting map, as the IMU's do (`CONFIG_CTL_IMU_AXES`), so the board can be
    mounted in any of the four orientations. Mark its X arrow on the gondola.
- **Light and floor.** The PMW3901 has no light of its own. It needs a lit, textured floor;
  `docs/artifacts/Height and Ground-Speed Sensors (Emma).md` cites about 60 lux at least. Neither
  the light nor the floor of the race venue at UMNG is known. This is the main field risk of
  v4, and Verification E measures it on the floor that is available.
- **Magnetometer.** Keep the QMC5883L away from the SPI harness and the flight controller.
  Rev 3's warning still applies: this board brings the camera, the S3 and the USB-UART together.
- **Mass: weigh it.** The PMW3901 module is about 1–3 g (Emma's sensor survey). It replaces the
  downward camera (rev 2 estimated 7–10 g with its harness) and the PING))) with its divider.
  Rev 2's rate is about 1.3 L of helium per gram in Bogotá.

## Removed from rev 3

- The downward camera, whichever board filled the role (the AI-Thinker ESP32-CAM in the plans, or
  our S3-WROOM CAM since 2026-11-03, which becomes the flight controller), with its C2 (470 µF +
  100 nF), its twisted 5 V pair and its dedicated ground return.
- UART1 to that camera on GPIO39/40, its two 470 Ω series resistors and the 10 k pull-up on
  GPIO40. With them goes rev 2's rule about not starting that UART while the camera is unpowered.
- The PING))) 28015, its 1.0 k / 1.8 k divider on SIG and its 5 V feed.
- The VL53L1X XSHUT wire to GPIO38.

## Unchanged from rev 3

The flight-controller board and its camera pins, the four thrusters, both DRV8833s and their pin
map, MCPWM for the motors, C1, F1/S1, both 1S cells, F2/S2, D1, the step-up, the motor-battery
divider on GPIO1, the shared I²C bus on GPIO4/5, the WS2812 on GPIO48, C2 at the flight
controller's 5V pin for the camera's power-up step, the CH343 bench link for `tcview`, and the
rule against connecting either USB port with S2 closed.

---

## Firmware consequences

Rev 3's table (`docs/s3-wroom-cam-wiring-plan.md`, "Firmware consequences") still applies for the
board change, with the `cmd_ping.c` and `cmd_tof.c` rows replaced by the rows below. Two of its
rows need care with this board:

- **`sdkconfig.defaults.esp32s3`** today describes the S3-Zero (quad PSRAM, 4 MB flash). The
  S3-WROOM CAM needs octal PSRAM, 16 MB and QIO flash (CLAUDE.md, "Optical flow architecture").
  Both boards should keep building while the S3-Zero still flies, so put the board difference in
  a board choice (Kconfig) plus a separate defaults file per board (`SDKCONFIG_DEFAULTS` takes a
  list), not in an edit of the one file.
- **`target_cam` on the OV3660.** Rev 3 already warned that the fixed white-balance code writes
  OV2640 registers. v4 now knows the sensor is an OV3660, so porting the detector's camera setup
  is part of Phase D, not a contingency. `optflow_cam`'s `ov3660_frame_period()` is this repo's
  measured reference for the OV3660's timing.

New for v4:

| Where | Change |
|---|---|
| `main/pmw3901.c`, `.h` (new) | The driver: SPI2 at ≤ 2 MHz, mode 3, NCS as a GPIO. At every attach: reset (`0x3A` ← `0x5A`), check the product ID (`0x00` = `0x49`, inverse `0x5F` = `0xB6`), write the init register table, read it back where it can be read. Read with the motion burst (register `0x16`), which returns the motion flag, ΔX, ΔY, SQUAL (surface quality) and the shutter value at once |
| a portable part (new, e.g. `flow_burst.c`) | Unpacks the burst and applies the validity rules, with no ESP-IDF dependency, so `tools/fw_host_test.py` can test it on the host, as it does `param_table.c`. Keep `optflow_cam`'s honesty rule: low SQUAL or a long shutter time means **no measurement**, never zero motion |
| `cmd_flow.c` (new), the `flow` command | Prints the burst (`flow -n 20`), the product ID and the register readback. Like `imu`, `mag`, `baro` and `tof`, it calls `sensor_stream_pause()` / `sensor_stream_resume()` around its own use of the chip. Touch the usual four places in `app_main` (SRCS, include, `register_flow()`, banner) |
| `sensor_stream.c` | Owns the PMW3901 like the I²C chips and burst-reads it on every 50 Hz sample. The chip accumulates between reads, so reading at the loop's rate loses nothing |
| `ctl_types.h`, `capture.c`, `software/blimp_log.py` | The raw record carries ΔX, ΔY, SQUAL and shutter in the slot the downward camera's rows use today. The capture format changes, so `blimp_log.py` must decode both formats |
| `link_protocol.h`, `mock_blimp.py`, ground station | Optional, later: flow fields in `LINK_PKT_SENSORS` for the Flight page |
| `Kconfig.projbuild` | `FLOW_SPI_SCLK` 39, `MOSI` 40, `MISO` 38, `NCS` 0 (41 on the S3-Zero), clock 1 MHz; `CTL_FLOW_AXES`, a mounting map like `CTL_IMU_AXES` |
| `cmd_battery.c`, "Battery monitor" menu | A second channel on the same ADC1 unit: the logic battery on GPIO3 (ADC1_CH2), with its own divider ratio, sampled in the same control tick and logged in the capture next to the motor battery (another record field, so `blimp_log.py` again). The `battery` command prints both. Nothing acts on it until the low-battery latch, as for the motor battery |
| `cmd_tof.c` | No XSHUT pin on the flight board; `-x` stays as a bench option |
| `cmd_ping.c` | Stays out of SRCS; its header comment says v4 dropped it |
| `cam_link.c`, `flow_row.c`, `CONFIG_CAM_DOWN_UART_*` | The downward camera's UART2 reader retires from the flight build. (The forward camera's UART1 reader retires with the board change, as in rev 3, because that camera is on the board) |
| `docs/reuse_log.md` | The PMW3901's init table is an undocumented register sequence that every driver copies from PixArt's reference. Record where ours comes from and under which licence. PX4 (BSD-3-Clause) and Pimoroni's driver (MIT) are permissive; Bitcraze's crazyflie-firmware is GPL-3.0. Check each licence when copying |
| `core/` (separate, via the `core-change` skill) | `core/` has no flow input today (`core/include/blimp/types.h`). Feeding flow to the estimator is a `core/` change: a new sensor field (with its ctypes mirror and `_EXPECTED_LAYOUT`), gyro de-rotation and height scaling **in `core/`**, the horizontal filter that `docs/sensor-fusion-plan.md` leaves as a stub, and a synthetic PMW3901 in `sim/`. The firmware passes counts and quality through; it does not turn them into a velocity |
| CLAUDE.md, AGENTS.md, docs/10 | The vehicle description (no downward camera, no PING))), a PMW3901), once v4 is on the bench |

---

## Phases

**0. The PMW3901 on the S3-Zero (v2), before the board change.** Wire it to the board that flies
today: NCS on GPIO41 with its 10 k pull-up, MISO on 38, SCLK on 39, MOSI on 40. Wire the
logic-battery divider to GPIO3. Disconnect the downward camera's wire
from GPIO18. Bring up `pmw3901.c`, `flow` and the capture slot. Then measure what v4 depends on:
SQUAL over the floors available, at 0.5 m and at 2.0–2.3 m, in the room's light. Also measure
the counts against a known displacement on the rail used for `optflow_cam`
(`docs/esp32-cam-optical-flow-report.md`). This phase proves the sensor without waiting for the
board change, and it gives `core/` real data before anyone writes the estimator.

**A–D. The board change, as in rev 3.** A, the board alone (the OV3660, PSRAM, `tcview` over the
CH343). B, motors on MCPWM, with the reset-level and strap checks before VM. C, the sensors on
the shared bus, with and without the camera running. D, the detector merged into the flight
firmware and recalibrated, ported to the OV3660.

**E. The PMW3901 moves to the new board.** Same pins and the same driver; only the board choice
changes. Repeat the Phase 0 checks with the camera streaming.

**F. Flow into `core/`.** A separate `core/` change, once Phase 0's data exists.

## Verification

| Stage | Check |
|---|---|
| 0, wiring | With the S3 in reset and through a power-up, NCS stays high; the product ID reads `0x49` and the inverse `0xB6` on every boot, 20 boots in a row |
| 0, battery | `battery` reads both cells; each matches a multimeter at the cell, and the error is recorded |
| 0, data | `flow -n 200` over a textured floor: SQUAL well above the driver's floor; ΔX/ΔY change sign with the direction of motion; with the sensor covered or over a plain surface, rows read "no measurement", never zero motion |
| 0, height | SQUAL and count noise at 0.5, 1.0, 2.0 and 2.3 m over the same floor, in the room's light, written down with the lux figure if a meter is available |
| 0, scale | Counts per metre on the rail at a measured height, against the formula from the datasheet's FOV; both recorded |
| 0, capture | A capture with the blimp moved by hand decodes in `blimp_log.py` with flow and ToF in the same records |
| A–D | Rev 3's verification table, with the OV3660's sensor PID in place of the OV2640's |
| E, boot | With the PMW3901 attached, the board boots normally 20 times in a row from power-up, from the RST button and from `esp_restart` (GPIO0 is a strap: a low there means download mode), and still enters download mode when BOOT is held |
| E | Phase 0's checks on the new board while the camera streams; the scope on SCLK at the PMW3901 end shows clean edges; 1 h of 50 Hz flow + IMU + ToF reads with zero SPI or I²C errors; loop period and execution time (`ctl`) with and without the flow reads |
| Power | 3V3 current with the PMW3901 attached; logic-cell current with the camera streaming, compared with rev 3's estimate |
| Mass | Weigh the PMW3901 module and its harness, and the whole gondola, before and after |

## Before cutting any wire

1. **Rev 3's items 1–4** for the board: module marking and `esptool.py flash_id` /
   `espefuse.py summary` (an N16R8, 3.3 V flash), the camera's sensor PID at boot (now an OV3660),
   the reset levels of the eight motor pins before VM is connected, and whether GPIO2 has an LED.
2. **The VL53L1X breakout's own XSHUT pull-up.** With the breakout powered and XSHUT unconnected,
   XSHUT must read high (about 2.8–3.3 V), as the Cableado asks. If not, fit 10 kΩ from XSHUT to
   3V3 on the breakout. v4 has no pin to drive it.
3. **Meter GPIO38/39/40 to 3V3 and to GND** on the unpowered board, to find any microSD pull-ups,
   and keep the slot empty. Measure the reset-time level of GPIO0/38/39/40 once powered.
4. **Read the PMW3901 module.** Write down its pin names from the silkscreen. Check that VCC
   takes 3.3 V and that VDDIO, the level of its SPI pins, is that 3.3 V and not its 1.9 V core
   rail. Check whether it has its own pull-ups on NCS or NRESET. Read the product ID on the
   bench (Phase 0) before mounting it.
5. **GPIO3's strap eFuse** (`STRAP_JTAG_SEL` not burned), on both the S3-Zero and the S3-WROOM
   CAM, before the battery divider goes on it.
6. **Find GPIO0 on the header.** The plan assumes the board breaks GPIO0 out (Freenove's pinout
   does). Read the silkscreen, and look at what else sits on GPIO0 besides the BOOT button and
   its pull-up, such as a capacitor; the S3 drives NCS push-pull, so a small one does no harm.
7. **Count the pins, once more.** v4 leaves no spare GPIO. MOT, RESET, XSHUT and every sensor
   interrupt stay unconnected. If any of them is ever needed in flight, decide it before
   soldering: the only pins left are 43/44 (no `tcview` over the CH343) or 19/20 (no USB
   console).

### Claims I could not verify

- The PMW3901 figures used here: SPI mode 3, the 2 MHz limit, the product-ID values, the reset
  register, the motion burst at `0x16` and its contents, the 42° view, the 80 mm minimum, about
  60 lux, and that MISO goes high-impedance while NCS is high. They come from the common
  drivers, the Crazyflie Flow deck's documentation and Emma's sensor survey, not from a datasheet
  read for this plan. Check them against PixArt's datasheet before writing the driver.
- The module's VDDIO, its pull-ups and its current (item 4).
- How the PMW3901 performs at 2.0–2.3 m, in the venue's light and over the venue's floor. It is
  the main open risk of v4, and Phase 0 measures what can be measured before the race.
- The reset-time levels of GPIO0/38/39/40 and any microSD pull-ups on this board (item 3).
- That this board breaks GPIO0 out, and what else loads it (item 6).
- That Wi-Fi makes ADC2 reads unreliable on the S3: from Espressif's ADC documentation as
  remembered, not re-read for this plan. It only decides that the second battery goes on ADC1.
- That a 10–20 cm SPI harness at 1–2 MHz needs no series resistor (Verification E).
- The licences of the driver sources named above, at the time of copying.
- The VL53L1X's range at 2.25 m under room light, already an open question (CLAUDE.md,
  "Altitude sensing"). v4 removes the backup altimeter, so it matters more.
- Everything rev 3 lists under its own "Claims I could not verify" for the board, minus the
  camera's identity, which is now known (OV3660, measured 2026-11-03).
