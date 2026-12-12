# Getting started: microklippy on a Raspberry Pi 3 or Zero 2 W

> **Warning: this has never run on a real printer.** Everything in this guide
> was tested only in the scribbler emulator: an emulated Raspberry Pi 3
> Model B with MainsailOS 3.0.2 (64-bit), driving an emulated BigTreeTech
> Octopus v1.1. A real printer has real heaters and motors, and microklippy is
> new software. Stay with the printer while it runs, and back up your
> configuration (step 3) before you start.

microklippy is a Klipper host written in Rust. It takes the place of Klipper's
Python host (Klippy) on your Pi: it reads your `printer.cfg`, talks to your
printer's board with the Klipper firmware already on it, and answers Moonraker
on Klippy's socket, so Mainsail keeps working (Fluidd and KlipperScreen talk
to Moonraker the same way, but haven't been tried). Klipper stays installed
and untouched, and you can switch back with one command.

## What you need

- **A Raspberry Pi 3 (Model B or B+) or a Zero 2 W.** Both have the same
  64-bit processor family (BCM2837 / RP3A0, four Cortex-A53 cores). The Pi 4
  and 5 run the same build, but this guide hasn't been tested on them.
- **A 64-bit system with Klipper, Moonraker and Mainsail (or Fluidd) already
  working** with your printer: [MainsailOS](https://docs-os.mainsail.xyz/)
  64-bit, or Raspberry Pi OS Lite 64-bit with Klipper, Moonraker and Mainsail
  installed (for example with [KIAUH](https://github.com/dw-0/kiauh)). Your
  board already runs Klipper's firmware, and the printer homes and prints
  under Klipper. Check that the system is 64-bit on the Pi:

      uname -m

  It must print `aarch64`. On a 32-bit system (`armv7l`) this build doesn't
  run.
- **A printer that microklippy can drive** (see the next section).
- A computer with `ssh` and `scp` (Linux, macOS, or PowerShell on Windows 10
  and 11), and for building microklippy yourself, a Linux computer or WSL on
  Windows. The build has been tested on Linux only.

About the **Zero 2 W**: by Raspberry Pi's specification it has 512 MB of
memory, Wi-Fi only (no Ethernet), and one micro USB port for data, so a
second USB device needs a hub [vendor specification, not tested here]. The
emulated Pi 3B in our tests stands in for the processor family only, not for
the Zero 2 W's smaller memory or its Wi-Fi. For scale, on the emulated Pi 3B:
microklippy's resident memory was under 6 MB after homing and a print, and
Klippy's 35 MB at rest [measured in the emulator].

## What microklippy can drive

microklippy ports Klipper's modules one by one. It refuses to start on a
`printer.cfg` with a section it doesn't know, and `klippy.log` names the
section, so trying is safe. Klipper itself is still there to switch back to.
[compatibility.md](compatibility.md) has the full lists, and the G-code
commands.

**Supported** (from the code as of 2026-12-12):

- **Kinematics:** cartesian and CoreXY. One extruder.
- **Steppers:** `[stepper_x]`, `[stepper_y]`, `[stepper_z]`, `[extruder]`;
  TMC2209 and TMC2208 drivers over UART (`[tmc2209 ...]`, `[tmc2208 ...]`),
  and sensorless homing on the TMC2209 with
  `tmc2209_stepper_x:virtual_endstop`.
- **Boards:** one or more `[mcu]` sections on USB or UART serial (not CAN),
  and Klipper's Linux host MCU (`[mcu rpi]`). Klipper firmware v0.12 to v0.14
  on the boards.
- **Homing:** end switches, sensorless homing, Z homing with the probe
  (`probe:z_virtual_endstop`), `[safe_z_home]`, `[homing_override]`,
  `[force_move]`.
- **Probes and meshes:** `[probe]`, `[bltouch]` (Creality's CR-Touch too) and
  `[bed_mesh]` (stored profiles, adaptive meshes), following Klipper v0.14:
  `PROBE`, `PROBE_ACCURACY`, `PROBE_CALIBRATE`, `BED_MESH_CALIBRATE` and the
  other `BED_MESH_` commands.
- **Heaters and sensors:** `[extruder]` and `[heater_bed]` with PID or
  watermark control, `[verify_heater]`, `PID_CALIBRATE`;
  `[temperature_sensor]` with Klipper's common thermistors (EPCOS 100K, ATC
  Semitec 104GT-2 and 104NT-4, Generic 3950, SliceEngineering 450, TDK
  NTCG104LH104JT1, NTC 100K MGB18), `temperature_mcu` and `temperature_host`;
  `[temperature_fan]`.
- **Fans and pins:** `[fan]`, `[heater_fan]`, `[fan_generic]`,
  `[output_pin]`, `[static_digital_output]`, `[multi_pin]`,
  `[duplicate_pin_override]`.
- **Motion:** Klipper's look-ahead and step generation, pressure advance,
  `[input_shaper]` (all shaper types), `[gcode_arcs]`; the accelerometer
  (`[adxl345]`) with `[resonance_tester]` and `SHAPER_CALIBRATE`.
- **Printing:** `[virtual_sdcard]`, `[pause_resume]`, `[display_status]`,
  `[exclude_object]`, `[idle_timeout]`, `[filament_switch_sensor]`,
  `[respond]`, `[save_variables]`, `[gcode_macro]` and `[delayed_gcode]`
  (Jinja templates), `SAVE_CONFIG`. Mainsail's own macros (`mainsail.cfg`) load as they are.

**Not supported yet:**

- other probes (`[smart_effector]`, eddy-current probes);
  levelling with several Z motors or screws: `[z_tilt]`,
  `[quad_gantry_level]`, `[screws_tilt_adjust]`, `[bed_screws]`;
- more steppers: `[stepper_z1]`, `[extruder1]`, `[extruder_stepper]`,
  `[dual_carriage]`; delta and other kinematics;
- TMC drivers on SPI (TMC2130, TMC2240, TMC5160 ...), and TMC `select_pins`;
- boards on CAN bus (`canbus_uuid`);
- `[heater_generic]`, PT100/PT1000 and thermocouple sensors, `[thermistor]`
  with your own coefficients;
- displays and LEDs: `[display]`, `[neopixel]`, `[led]`; `[servo]`,
  `[controller_fan]`;
- `[firmware_retraction]`, `[skew_correction]`;
- `temperature_mcu` on chips other than STM32 and GD32F303 (the RP2040, SAMD,
  LPC176x, AVR ...): it starts, but the temperature it reads is wrong;
- add-ons written in Python that you copied into Klipper's `klippy/extras`
  folder (KAMP's Python parts, Shake&Tune, and the like): microklippy can't
  load Python modules. Add-ons made only of macros may work.

**If you have a probe.** A `printer.cfg` that homes Z with the probe usually
has a `[safe_z_home]` section, which moves the probe over the bed before Z
homes. microklippy runs it as Klipper v0.14 does, with all its options
(`home_xy_position`, `speed`, `z_hop`, `z_hop_speed`, `move_to_previous`).
The one used in the probe test, for a 300 x 300 mm bed with the probe 25 mm
left of the nozzle:

    [safe_z_home]
    home_xy_position: 175, 150
    speed: 120
    z_hop: 10
    z_hop_speed: 5
    move_to_previous: True

A `[homing_override]` that does the same works too, if your configuration
already has one (a printer can't have both sections, in Klipper or here):

    [homing_override]
    axes: z
    gcode:
      G28 X Y
      G90
      G1 X175 Y150 F6000
      G28 Z
      G1 Z10 F600

**What the test covered.** On the emulated Pi 3B: a CoreXY printer on one
Octopus (Klipper v0.14 firmware), TMC2209 drivers with sensorless X and Y
homing, Z on an end switch, input shaping, `[include mainsail.cfg]`, and the
Octopus's and the Pi's own temperature sensors. Following this guide word for
word: the install, Mainsail showing the printer ready, Home All from
Mainsail, a short print uploaded and started as Mainsail's Upload & Print
does it, to "complete", Moonraker's update manager after a Moonraker restart,
and switching back to Klipper. Heating ran faster than real (an emulator
setting); long prints and the accelerometer were not part of it.

A second printer, not following this guide, checked the probe: the same Pi
and Octopus with a BLTouch homing Z through the `[homing_override]` above and
a 5 x 5 `[bed_mesh]`. G28, `PROBE` and `BED_MESH_CALIBRATE` gave the same
results, the same probe status and the same SAVE_CONFIG block as Klipper
v0.14 on the same printer, and a print's first layer lay where Klipper's
did. The same printer with the `[safe_z_home]` above in place of the
`[homing_override]`: `G28`, `G28 X` and `G28 Z` made the same moves and gave
the same results as Klipper v0.14, and so did a mesh and a short print.

## 1. Get the build

The Pi needs microklippy built for 64-bit ARM Linux.

**From a release.** No release has been published yet. When the project's
[Releases page](https://github.com/destinal/microklippy/releases) offers an
aarch64 build, download it, name it `microklippy`, and go on to step 2.

**Build it yourself.** You need:

- Rust's `rustup` ([rustup.rs](https://rustup.rs)), then the nightly compiler
  the build is pinned to, with its source:

      rustup toolchain install nightly-2026-11-26 --component rust-src

- [zig](https://ziglang.org/download/) 0.17 on your `PATH` (it supplies the C
  library and the linker);
- `python3` and `git`.

Then:

    git clone https://github.com/destinal/microklippy
    cd microklippy
    MKL_TOOLCHAIN=nightly-2026-11-26 sh tools/build-aarch64.sh

The program is `target/aarch64-unknown-linux-musl/release/microklippy`. It's
statically linked, so it doesn't depend on the Pi's system libraries.

## 2. Copy microklippy to the Pi

Below, `pi` is your user name on the Pi (MainsailOS's default) and `PI_IP` its
address. From the folder you built in:

    ssh pi@PI_IP mkdir -p microklippy
    scp target/aarch64-unknown-linux-musl/release/microklippy tools/pi/mkl-install.sh pi@PI_IP:microklippy/

With a release build, copy your downloaded `microklippy` and the project's
[`tools/pi/mkl-install.sh`](../tools/pi/mkl-install.sh) instead.

## 3. Back up your configuration

Log in to the Pi:

    ssh pi@PI_IP

and copy your configuration folder:

    cp -a ~/printer_data/config ~/config-backup

microklippy doesn't change your configuration, apart from what `SAVE_CONFIG`
writes, as Klipper does.

## 4. Switch to microklippy

Still logged in to the Pi:

    cd ~/microklippy
    chmod +x microklippy mkl-install.sh
    sudo ./mkl-install.sh on

It prints `microklippy runs in Klippy's place`. What it did:

- added a systemd drop-in, `/etc/systemd/system/klipper.service.d/microklippy.conf`,
  which starts microklippy in Klippy's place with the Klipper service's own
  arguments (your `printer.cfg`, the log and Moonraker's socket);
- restarted the Klipper service.

On its first start, microklippy finds that the board still holds Klipper's
configuration, restarts the board (as Klipper does after a configuration
change), and is ready a few seconds later.

Klipper's files, its service file and its `klipper.env` are not changed.
If your Klipper service has another name (KIAUH names a second printer's
service `klipper-1`), give it: `sudo MKL_SERVICE=klipper-1 ./mkl-install.sh on`.

## 5. Check that it's running

- **On the Pi:**

      ./mkl-install.sh status

  prints `microklippy`. The log is Klipper's usual one:

      grep 'Starting microklippy' ~/printer_data/logs/klippy.log | tail -n 1
      tail -n 20 ~/printer_data/logs/klippy.log

  After a good start, the end of the log says `Printer is ready`.
- **In Mainsail,** open `http://PI_IP/`. The dashboard shows the printer
  ready, with its temperatures. On the **Machine** page, the System Loads
  panel's Host line reads `Version: microklippy-0.1.0 (mainline)`.
- **Try it:** home all axes, heat the nozzle and the bed, and print something
  small you have printed before. Stay with the printer.

If microklippy can't load your configuration, it stays in an error state and
says why, in Mainsail and in `klippy.log`; for a section it doesn't know:
`Section [z_tilt] needs the module z_tilt, which microklippy does not have
yet`. Switch back (below), or remove that section if you don't need it.

## Switching back to Klipper

Log in to the Pi, then:

    cd ~/microklippy
    sudo ./mkl-install.sh off

It prints `Klipper runs`, removes the drop-in and restarts the Klipper
service. Klipper restarts the board once (its configuration differs from
microklippy's) and Mainsail shows it ready again. To use microklippy again
later, run `sudo ./mkl-install.sh on`.

To remove microklippy completely, switch back first, then delete the folder:

    rm -r ~/microklippy

## If the printer won't start

microklippy only changes how the Klipper service starts. Linux, the network,
SSH, Moonraker and Mainsail start as before, so you can always log in.

- **Mainsail says Klipper isn't ready, or shows an error.** Read the end of
  the log in Mainsail (Machine page, `klippy.log`) or on the Pi:

      tail -n 50 ~/printer_data/logs/klippy.log

  Then switch back with `sudo ~/microklippy/mkl-install.sh off`.
- **The script is gone or won't run.** Remove the drop-in by hand:

      sudo rm /etc/systemd/system/klipper.service.d/microklippy.conf
      sudo systemctl daemon-reload
      sudo systemctl restart klipper

- **Your configuration is damaged.** Put your backup back
  (`cp -a ~/config-backup/. ~/printer_data/config/`) and restart Klipper.
