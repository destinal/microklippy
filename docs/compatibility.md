# Compatibility: will microklippy run my printer?

This page says which printers, boards and configurations microklippy
handles today, and where it behaves differently from the Klipper you would
otherwise run. It was checked against the code on 2026-12-12.

> **Everything here was tested in emulation, never on real hardware.** Every
> check ran on printers emulated or simulated by
> [scribbler](testing-with-scribbler.md), side by side with Klipper (or the
> vendor's own Klipper) on the same emulated printer. A real printer has real
> heaters and motors: stay with it, and keep a way back to Klipper. Both
> getting-started guides include one.

## At a glance

**Tested** (in scribbler):

| printer or setup | profile | what was checked |
|---|---|---|
| Creality **K1C**, Creality firmware 1.3.3.46, Creality's own board firmware | `creality-k1` | Five gates against Creality's Klipper: start-up with the screen, homing, probing and the bed mesh (Creality's prtouch), prints from the screen and through Moonraker (pause, resume, cancel, power-loss resume), and a new printer's first-start self-check followed by its first print. |
| **K1C with Kalico** on its boards, crearmbian's configuration | `mainline` | Ready without errors, homing (Z set by hand, as that configuration does it), `ACCELEROMETER_QUERY`, `SHAPER_CALIBRATE`, and a print whose first layer lies at the height the G-code asks for. |
| Creality **Ender-3 V3 KE**, Creality firmware 1.1.0.12 | `creality-nebula` | The same five gates against Creality's Klipper, with the CR-Touch, the nozzle strain gauge and the automatic Z offset. |
| **Raspberry Pi 3 Model B** (MainsailOS 3.0.2, 64-bit) + BigTreeTech **Octopus v1.1** on Klipper v0.14 firmware | `mainline` | The [Pi guide](getting-started-pi.md) followed word for word: Mainsail, homing, a print. Separately, a BLTouch: G28 by probing, `PROBE` and a 5 x 5 `BED_MESH_CALIBRATE` give the same results and the same SAVE_CONFIG block as Klipper v0.14, and the first layer lies where Klipper's does. With `[safe_z_home]` (Z hop, `move_to_previous`): `G28`, `G28 X`, `G28 Z` and an unhomed `G28 Z` make the same moves, end at the same true head positions and give the same replies and status as Klipper v0.14, and a print after a mesh lays its first layer where Klipper's does. |
| A desktop computer + a simulated **Octopus v1.1** on Klipper v0.12 firmware | (before profiles) | Motion only (phase 2): the first layers of a Benchy, cartesian and CoreXY, with the same steps as Klipper v0.12 (README, "Phase 2 results"). |

**Expected to work, not tested yet:**

| printer or setup | why we expect it to work |
|---|---|
| K1C on other 1.3.x firmware | The same profile is chosen for every 1.3.x version. Nothing else was run. |
| K1, K1 SE on 1.3.x | The same configuration sections and the same probe (prtouch version 1) as the K1C. |
| CR-10 SE, the Nebula Pad kit for the Ender-3 V3 SE (firmware 1.1.0.x) | The same firmware line and the same Creality modules as the KE. Less certain than the rows above: their `printer.cfg` files have never been loaded. |
| Raspberry Pi 4 or 5, Pi Zero 2 W, BigTreeTech CB1, other 64-bit Linux boards | The same 64-bit ARM build as the tested Pi 3B. The Zero 2 W has the Pi 3's processor family but only 512 MB. |
| Pi Zero 2 W + BigTreeTech SKR Pico | scribbler emulates this pair and Klipper printed on it; microklippy has only been checked on the SKR Pico for `temperature_mcu` (the same figures and reading as Klipper v0.14). |
| Other printers on mainline Klipper, with a board on Klipper v0.12 to v0.14 firmware | Only if the printer is cartesian or CoreXY, has one stepper per axis and one extruder, and uses only the sections listed under "Config sections" below. microklippy refuses to start on anything else and names the section, so you'll know at once. |

**Not supported yet:**

| printer | why |
|---|---|
| K1 Max, K1 Max SE | Their probe (prtouch version 2) isn't ported. microklippy refuses to start. |
| K1C and K1 Max on the CFS-C firmware (1.1.x); any K1 on SimpleAF or another firmware that replaces Creality's Klipper | Not supported (see the [K1 guide](getting-started-k1.md)). The CFS-C firmware ships its modules compiled only. |
| Creality Hi, Ender-3 V4, SPARKX i7 and i8 | prtouch version 3 and other Creality modules aren't ported. Their processor (Allwinner T113, 32-bit ARM) has no build yet. |
| Creality K2, K2 Pro, K2 Plus | The motion planner itself is a closed, compiled module; so are the RS-485 stack and the CFS. |
| Creality K3 | Many closed modules. |
| FlashForge Creator 5, Creator 5 Pro (stock) | FlashForge changed Klipper's timing, so it needs its own profile. The build for its processor (Ingenic X2600) hasn't been tried. |
| Creator 5 on OpenCreator from Scratch (Kalico) | Not tried yet. |
| Snapmaker U1 | Snapmaker changed the board command formats; it needs a profile first. |
| Sovol SV08 | Several Z motors and gantry levelling: neither is ported. |
| QIDI printers | Not surveyed or tried. |
| Delta and other kinematics, IDEX, several extruders, CAN-bus boards | Not ported (see below). |

## Chip firmware

microklippy talks to the boards with Klipper's own protocol and builds every
command from the board's data dictionary, so it doesn't need its own
firmware on them. Where Klipper changed a command over the years, it uses
whichever form the board has:

- analog inputs: the batched `query_analog_in` of Klipper v0.14, or the
  older form;
- the ADXL345: Klipper v0.14's bulk sensor protocol, or the older
  `adxl345_data` messages;
- software SPI: `spi_set_sw_bus` (Klipper and Kalico since 2024), or the
  older `spi_set_software_bus` (Creality's builds).

| board firmware | status | tested on |
|---|---|---|
| Klipper v0.14 | tested | an emulated Octopus v1.1 (STM32F446), with the Pi 3B |
| Klipper v0.12 (v0.12.0-125) | tested | a simulated Octopus v1.1, phase 2 |
| Klipper v0.13 | expected; not tested | |
| Kalico (6b78587) | tested | the K1C's main and nozzle boards (emulated) |
| Creality's K1 builds, firmware 1.3.3.46 | tested | the K1C's main, nozzle and bed boards (simulated) and its Linux host MCU |
| Creality's Nebula builds, firmware 1.1.0.12 | tested | the KE's main board (simulated) and the pad's Linux host MCU |
| Klipper older than v0.12 (other than Creality's) | not tested | |
| Klipper's Linux host MCU (`[mcu rpi]`, `/tmp/klipper_host_mcu`) | tested | the K1C and the KE |

Known gaps:

- **No CAN bus.** Boards with `canbus_uuid` don't work; USB and UART serial
  lines do.
- **No hardware PWM.** A pin with `hardware_pwm: True` is refused.
- **TMC drivers:** TMC2209 and TMC2208 over UART only, without
  `select_pins`. No SPI drivers (TMC2130, TMC2240, TMC2660, TMC5160).
- **`temperature_mcu`** follows Klipper v0.14: the figures for the RP2040,
  SAM3, SAM4, SAME70, SAMD21 and SAMD51 and the STM32 chips (F0, F1, F2, F4,
  G0, G4, L4, H7, H723), and `sensor_temperature1`/`sensor_adc1` (and the
  second point) to calibrate your own. A chip Klipper has no figures for
  (LPC176x, AVR, the Linux host MCU, ...) stops the start with Klipper's
  error, "MCU temperature not supported on" and the chip. Besides, the GD32 chips
  that Kalico's builds name as such get Kalico's figures. On the Creality
  profiles the figures stay Creality's.
- **At most 8 boards** per printer.

## Config sections and G-code commands

A section microklippy doesn't know stops the start, and `klippy.log` says
which one: `Section [bltouch] needs the module bltouch, which microklippy
does not have yet`. With `--allow-unported` (a development switch) such
sections are skipped with a log line instead; their commands then don't
exist, so a macro that calls one fails with "Unknown command".

Options that nothing reads are only logged (`options not read: ...`), where
Klipper refuses to start. A misspelt option is therefore not an error.

### Sections

| area | supported | partly (what's missing) | not ported yet |
|---|---|---|---|
| printer and boards | `[printer]` (cartesian, corexy), `[mcu]`, `[mcu NAME]`, `[board_pins]`, `[duplicate_pin_override]`, `[include]` (wildcards, paths from the including file's folder, as Klipper) | | other kinematics (delta, corexz, hybrid, polar, ...), `[dual_carriage]`, CAN boards |
| steppers and drivers | `[stepper_x]`, `[stepper_y]`, `[stepper_z]`, `[extruder]` (one), `[tmc2209]`, `[tmc2208]` | TMC: no `select_pins` | `[stepper_z1]` and other extra steppers, `[extruder1]`, `[extruder_stepper]`, `[manual_stepper]`, SPI TMC drivers |
| homing | `[safe_z_home]` (mainline v0.14, all its options), `[homing_override]`, `[force_move]`, sensorless homing (`tmc2209_stepper_x:virtual_endstop`) | | `[endstop_phase]` |
| probing and levelling | `[probe]`, `[bltouch]` (CR-Touch too), `[bed_mesh]` with stored profiles, adaptive meshes and the zero reference (mainline v0.14) | | `[z_tilt]`, `[quad_gantry_level]`, `[screws_tilt_adjust]`, `[bed_screws]`, `[axis_twist_compensation]`, `[skew_correction]`, eddy-current probes, `[smart_effector]` |
| heaters and sensors | `[heater_bed]`, the extruder's heater, PID and bang-bang (`watermark`) control, `[verify_heater]`, `[temperature_sensor]` with Klipper's common thermistors, `temperature_mcu` and `temperature_host` | | `[heater_generic]`, `[thermistor]` with your own coefficients, `[adc_temperature]`, PT100/PT1000, MAX31865 and thermocouple boards, other sensor chips, Kalico's MPC control |
| fans and pins | `[fan]`, `[heater_fan]`, `[fan_generic]`, `[output_pin]`, `[multi_pin]`, `[static_digital_output]`, `[temperature_fan]` | no `hardware_pwm`; `tachometer_pin` is accepted but no speed is reported; `[output_pin]`: no `static_value`; `[temperature_fan]`: `watermark` control only | `[controller_fan]`, `[servo]`, `[led]`, `[neopixel]`, `[dotstar]`, `[display]`, `[display_template]` |
| motion and input shaping | `[input_shaper]` (zv, mzv, zvd, ei, 2hump_ei, 3hump_ei; per axis, with damping; on the mainline profile v0.14's definitions and its `name(args)` form, such as `mzv(n=4, t=0.9)`), pressure advance, `[gcode_arcs]`, `[adxl345]` (hardware or software SPI), `[resonance_tester]` | `[input_shaper]`: no Z shaper (v0.14's `shaper_type_z`, `shaper_freq_z`, `damping_ratio_z`) | `[firmware_retraction]`, accelerometers other than the ADXL345 |
| printing | `[virtual_sdcard]`, `[pause_resume]`, `[display_status]`, `[exclude_object]`, `[idle_timeout]`, `[filament_switch_sensor]` | | `[filament_motion_sensor]`, `[sdcard_loop]` |
| macros | `[gcode_macro]` (variables, `rename_existing`, `params`, `rawparams`, `printer`, the `action_*` calls), `[delayed_gcode]`, `[respond]`, `[save_variables]` | Jinja: the block form `{% set x %}...{% endset %}` isn't supported | `[gcode_button]`; add-ons written in Python (Shake&Tune, KAMP's Python parts, anything copied into `klippy/extras`): microklippy can't load Python |
| Creality modules (Creality profiles only) | `[custom_macro]`, `[fan_feedback]`, `[bl24c16f]`, `[prtouch_v2]` (the K1 line's version 1 and the KE's build), `[z_compensate]` (KE) | | prtouch versions 2 (K1 Max) and 3 |

Macro-only add-ons may work but haven't been tried, except Mainsail's own
`mainsail.cfg`, which loads as it is.

### G-code commands

All of these are Klipper's, with Klipper's parameters and error texts,
unless the table says otherwise.

| area | commands |
|---|---|
| moves and G-code state | G0, G1, G2 and G3 (with `[gcode_arcs]`), G4, G17-G19, G20 (refused, as in Klipper), G21, G90, G91, G92, M82, M83, M114, M220, M221, M400, M204, M18, M84, `SET_VELOCITY_LIMIT`, `SET_GCODE_OFFSET`, `SAVE_GCODE_STATE`, `RESTORE_GCODE_STATE`, `GET_POSITION`, `SET_PRESSURE_ADVANCE` |
| homing | G28, `FORCE_MOVE`, `SET_KINEMATIC_POSITION` (with `SET_HOMED` and `CLEAR_HOMED`, as in v0.14), `QUERY_ENDSTOPS`, M119 |
| probing and mesh | `PROBE`, `PROBE_ACCURACY`, `PROBE_CALIBRATE`, `QUERY_PROBE`, `Z_OFFSET_APPLY_PROBE`, `Z_ENDSTOP_CALIBRATE`, `Z_OFFSET_APPLY_ENDSTOP`, `MANUAL_PROBE`, `ACCEPT`, `ABORT`, `TESTZ`, `NEXT`, `BLTOUCH_DEBUG`, `BLTOUCH_STORE`, `BED_MESH_CALIBRATE`, `BED_MESH_CLEAR`, `BED_MESH_MAP`, `BED_MESH_OFFSET`, `BED_MESH_OUTPUT`, `BED_MESH_PROFILE` |
| heaters and fans | M104, M109, M140, M190, M105, M106, M107, `SET_HEATER_TEMPERATURE`, `TEMPERATURE_WAIT`, `TURN_OFF_HEATERS`, `PID_CALIBRATE`, `SET_FAN_SPEED`, `SET_TEMPERATURE_FAN_TARGET`, `SET_PIN` |
| TMC drivers | `DUMP_TMC`, `SET_TMC_CURRENT`, `SET_TMC_FIELD`, `INIT_TMC` |
| input shaping | `SET_INPUT_SHAPER`, `ACCELEROMETER_QUERY`, `ACCELEROMETER_MEASURE`, `ACCELEROMETER_DEBUG_READ`, `ACCELEROMETER_DEBUG_WRITE`, `TEST_RESONANCES`, `SHAPER_CALIBRATE`, `MEASURE_AXES_NOISE` |
| printing | `SDCARD_PRINT_FILE`, `SDCARD_RESET_FILE`, M20, M21, M23-M27 (M28-M30 refused, as in Klipper), `PAUSE`, `RESUME`, `CLEAR_PAUSE`, `CANCEL_PRINT`, `SET_PRINT_STATS_INFO`, `EXCLUDE_OBJECT`, `EXCLUDE_OBJECT_DEFINE`, `EXCLUDE_OBJECT_START`, `EXCLUDE_OBJECT_END`, `EXCLUDE_OBJECT_RESET`, M117, M73, `SET_DISPLAY_TEXT`, `QUERY_FILAMENT_SENSOR`, `SET_FILAMENT_SENSOR`, `SET_IDLE_TIMEOUT` |
| macros and the rest | `SET_GCODE_VARIABLE`, `UPDATE_DELAYED_GCODE`, `RESPOND`, M118, `SAVE_VARIABLE`, `TUNING_TOWER`, `SAVE_CONFIG`, `HELP`, `STATUS`, `ECHO`, `RESTART`, `FIRMWARE_RESTART`, M112, M115, M110 |
| Creality profiles only | `CXSAVE_CONFIG`, `UPDATE_INPUT_SHAPER`, `SET_POSITION`, `BED_MESH_SAVE`, `BED_MESH_RESTORE`, `BED_MESH_SET_ENABLE`, `BED_MESH_SET_DISABLE`, the `CX_*` macros of `[custom_macro]`, `QUERY_FAN_CHECK`, prtouch's commands (`SAFE_MOVE_Z`, `NOZZLE_CLEAR`, `CHECK_BED_MESH`, ...), and on the KE `Z_OFFSET_AUTO` and `Z_OFFSET_CALIBRATION` |

Partly supported:

- `SET_FAN_SPEED`: `SPEED=` only. `TEMPLATE=` is refused, because display
  templates aren't ported.
- `SET_VELOCITY_LIMIT`: v0.14's `MINIMUM_CRUISE_RATIO` on the mainline
  profile; v0.11's `ACCEL_TO_DECEL` on the Creality profiles.

Not ported yet, among Klipper's commands: `SET_STEPPER_ENABLE`, `QUERY_ADC`, `SET_EXTRUDER_ROTATION_DISTANCE`,
`SYNC_EXTRUDER_MOTION`, `ACTIVATE_EXTRUDER`, `MANUAL_STEPPER`,
`Z_TILT_ADJUST`, `QUAD_GANTRY_LEVEL`, `SCREWS_TILT_CALCULATE`,
`BED_SCREWS_ADJUST`, `SET_RETRACTION`, G10 and G11, `SET_LED`, `SET_SERVO`,
and the commands of every section in the "not ported yet" column above.

## Differences from Creality's stock firmware

On a Creality printer microklippy behaves like Creality's own Klipper: the
same `printer.cfg`, the same error codes, the same files and the same
socket. So Creality's screen and Moonraker keep working, and were checked
(see "Moonraker and front-ends"). Where Creality's Klipper has a bug that
crashes the printer or puts it at risk, microklippy fixes it. The full
tables, with what stock does in each case, are in modules.md:
[3.4 for the K1 line](architecture/modules.md#34-differences-from-stock-creality-k1-the-k1c-pilot)
and [3.5 for the KE](architecture/modules.md#35-differences-from-stock-creality-nebula-the-ender-3-v3-ke-pilot).

**K1, K1C, K1 SE (`creality-k1`):**

- A probe that never triggers now stops after the configured number of
  tries with an error. Stock retries for ever, driving Z 306 mm down each
  time.
- `SAFE_DOWN_Z` does its job instead of crashing Klipper.
- A bed mesh after earlier probes without a G28 no longer crashes at its
  25th point.
- `PROBE` returns when the printer shuts down (a lost bed board) instead of
  hanging.
- A print started with `PRINT_PREPARED` before any `CX_ROUGH_G28` uses the
  default temperatures instead of shutting down.
- A power-loss resume counts the bed mesh once. Stock counts it twice, so
  the rest of the print goes on too high or too low by the mesh's height
  there (+0.061 mm on the tested K1C).
- Debug commands that move Z behind Klipper's back (`START_STEP_PRTOUCH`)
  now mark Z as not homed.
- Not bugs, but different: the G-code file's metadata and the input-shaper
  analysis run without blocking the printer; the JSON files Creality's
  programs read have their keys sorted; a leftover shared-memory file after
  a shaper calibration is removed.

**Ender-3 V3 KE (`creality-nebula`):** the K1 rows that aren't about prtouch
apply too, including the power-loss fix (checked on the K1C only). Besides:

- A nozzle gauge that never triggers stops at `[stepper_z] position_min`.
  Stock drives 25 mm down whatever the height, into the bed on a real
  printer.
- Before an error, the safety lift really lifts, and Klipper knows the new
  height.
- A failed nozzle clean or Z-offset calibration puts the bed mesh (and the
  speed limits) back.
- The automatic Z offset uses all four of its points; stock uses two.
- `CHECK_BED_MESH` works; stock always fails it and shuts down.
- `TEST_PRTH` and `SAFE_MOVE_Z STA=1` no longer shut the printer down.
- An error text says "Shutdown due to" once. Stock adds it again for every
  earlier error of the same kind.
- The BLTouch / CR-Touch code is mainline v0.14's, with Creality's four
  changes as profile switches.

## Differences from mainline Klipper

On a printer without a vendor profile (`mainline`), microklippy aims to
behave like Klipper v0.14. So far:

- **Following v0.14:** `probe`, `manual_probe`, `bed_mesh` and `bltouch`
  ([modules.md 3.6](architecture/modules.md#36-core-modules-on-mainline-v014)),
  `SET_KINEMATIC_POSITION`, and the v0.14 board protocol (above).
- **Resonance tests and input shaper calibration** follow v0.14:
  `TEST_RESONANCES`, `SHAPER_CALIBRATE` and `MEASURE_AXES_NOISE` with its
  test (vibrations with a slow sweep on top, its options and parameters, Z
  and any direction), its fit (the low frequencies tapered, the square
  corner velocity in the smoothing, each probe point and chip as its own
  data set) and its CSV files; the result is put to use at once, as v0.14
  does. The Creality profiles keep v0.11's test and fit with Creality's
  changes, and Creality's PSD helper (`/usr/bin/calc_psd`) where the system
  has one.
- **The input shapers** follow v0.14: its ei, 2hump_ei and 3hump_ei, its
  mzv with any number of pulses (`mzv(n=4, t=0.9)`), the largest damping
  ratio each takes, and its `SET_INPUT_SHAPER` replies and refusals. The
  Creality profiles keep v0.11's definitions (zv, mzv and zvd are the same
  in both). v0.14's Z shaper isn't there yet.
- **The board's configuration** is v0.14's: the object ids in its order
  and the heaters' 3-second PWM limit, so the board gets the same
  configuration as from Klipper v0.14 (the same CRC, on the Pi 3B +
  Octopus).
- **TMC drivers** follow v0.14: the registers written and their order,
  `stealthchop_threshold: 0` meaning stealthChop as in v0.14 (spreadCycle
  when the option is left out), `coolstep_threshold`, the register changes
  around a sensorless homing move, and stepping on both edges with newer
  firmware. The Creality profiles keep v0.11's.
- **The toolhead** follows v0.14: its look-ahead, `minimum_cruise_ratio`
  in `[printer]`, in its status and in `SET_VELOCITY_LIMIT`, and
  `extra_axes` in its status. The Creality profiles keep v0.11's look-ahead
  and `max_accel_to_decel`.
- **Other modules** (`virtual_sdcard`, `print_stats`, the ADXL345 code,
  `PID_CALIBRATE`) were ported from Creality's 1.3.3.46
  files, which are Klipper v0.11 with Creality's changes; the Creality parts
  are off on the mainline profile. They haven't been rebased onto v0.14.
- **Steps:** the motion core keeps time in whole nanoseconds and geometry in
  single precision. On the phase 2 prints its step times lay within about
  26 us of the steps Klipper v0.12 sent, with the same counts and directions;
  Klipper places steps up to 25 us from their true time itself.
- **Configuration:** unread options are logged, not refused; Python modules
  can't be loaded.

## Moonraker and front-ends

microklippy answers on Klippy's API socket, so Moonraker and everything
behind it talk to it as they talk to Klipper.

| front-end | used with | result |
|---|---|---|
| Moonraker + Mainsail | the Pi 3B (MainsailOS 3.0.2) | Dashboard, Home All, a print uploaded and started as Mainsail's Upload & Print does it, to completion; the Machine page shows `microklippy-0.1.0 (mainline)`; Moonraker's update manager works after a Moonraker restart |
| Moonraker (Arksine's), through its HTTP API as Fluidd calls it | the K1C and the KE | Prints started, paused, resumed and cancelled; a finished print shows as completed in Moonraker's history |
| Creality's screen | the K1C and the KE | Everything the five gates use: first-start pages, self-check, input shaping, file list, printing, pause, resume, cancel, power-loss resume |
| Creality's network service (the one Creality Print talks to) | the K1C | Reports the print's state, layer and progress. After a Klipper service restart it once didn't reconnect; not investigated |
| Fluidd's and Mainsail's pages on a K1 or KE, Fluidd anywhere, KlipperScreen, Creality Print starting a print, Creality's cloud | | Not tried yet. The emulated printers were kept off the internet |

`objects/query` and `objects/subscribe` give the requested objects in name
order, where Klipper keeps the request's order; the contents are the same.

The `query_endstops/status` endpoint answers as Klipper's does (checked
against Klipper v0.14 on the Pi 3B + Octopus, with `QUERY_ENDSTOPS`, M119
and the `query_endstops` status). What's missing on the API side, on the
mainline profile: the `motion_report/dump_*`, `adxl345/dump_adxl345` and
`pause_resume/*` endpoints (Moonraker sends `PAUSE`, `RESUME` and
`CANCEL_PRINT` as G-code, which works). The Creality profiles add
Creality's own endpoints (`pause_resume/*`, `breakheater`, `get_mesh`,
`getAdxl345Status`, ...).

### Add-ons

- **Phase correction** (a port of the klipper-phase-correction plugin,
  v0.16.0) is an optional module: on for a printer whose `printer.cfg` has
  a `[phase_correction]` section, as with the plugin installed in Klipper,
  and left out of a build without the cargo feature `phase-correction` (on
  by default). On an emulated CB1 with an Octopus on Klipper v0.14, it
  corrected the motors as well as the plugin does under Klipper with the
  same profile, and the plugin's Mainsail panel and standalone panel
  worked. Missing there: the
  plugin's handling of weak low-speed points, settings saved from the panel,
  Shake&Tune, motor groups, IDEX and several other parts of the plugin.
- **Python add-ons** (Shake&Tune, KAMP's Python parts and the like) can't
  run: microklippy has no Python.

## Keeping this page current

Every deliberate difference from stock or from mainline Klipper goes into
this page and into
[modules.md, section 3](architecture/modules.md#3-vendor-profiles) in the
same commit as the code. So does a section or command that becomes
supported, or a printer that gets tested. Unintended differences are bugs:
file them, don't list them here.
