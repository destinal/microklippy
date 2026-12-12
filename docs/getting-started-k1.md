# Getting started: microklippy on a Creality K1C, K1 or K1 SE

> **Warning: this has never run on a real printer.** Everything in this guide
> was tested only in the scribbler emulator, on a K1C with Creality's firmware
> 1.3.3.46. A real printer has real heaters and motors, and microklippy is new
> software. Stay with the printer while it runs, and keep a backup of your
> configuration (step 3) before you start.

microklippy takes the place of Creality's Klipper (Klippy) on the printer.
The screen and Creality's other programs keep talking to Klipper as before:
microklippy reads the same `printer.cfg` and answers on the same socket.
Creality's own Klipper stays on the printer, untouched, and you can switch
back with one command.

## Supported printers and firmware

| printer | firmware | status |
|---|---|---|
| K1C | 1.3.3.46 | **tested**, in the emulator only |
| K1C | other 1.3.x versions | expected to work, not tested |
| K1, K1 SE | 1.3.x | expected to work, not tested: the same configuration sections and the same probe version as the K1C |
| K1 Max, K1 Max SE | 1.3.x | **not supported yet**: their probe (prtouch version 2) isn't ported, and microklippy refuses to start on them |
| K1C, K1 Max | the CFS-C firmware line (1.1.x) | not supported |
| any K1 | Simple AF, or another firmware that replaces Creality's Klipper | not supported |

Tools that add Moonraker and Fluidd or Mainsail to Creality's firmware (such as
the Helper Script) keep their own Moonraker. It talks to microklippy over the
same socket as before.

## What you need

- A K1C, K1 or K1 SE on Creality's 1.3.x firmware, on your network.
- A computer with `ssh` and `scp`. Linux and macOS have them; on Windows 10 and
  11 they come with Windows (use PowerShell).
- To build microklippy yourself (step 1): a Linux computer, or WSL on Windows.
  The build has been tested on Linux only.

## 1. Get the build

The printer needs microklippy built for its processor (32-bit MIPS, Ingenic
X2000E).

**From a release.** No release has been published yet. When the project's
[Releases page](https://github.com/destinal/microklippy/releases) offers a K1
build, download it, name it `microklippy`, and go on to step 2.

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
    MKL_TOOLCHAIN=nightly-2026-11-26 sh tools/build-mips.sh

The program is `target/mipsel-nan2008-linux-musl/release/microklippy`, about
23 MB (most of it debugging information, which stays on the printer's storage
and isn't loaded into memory).

## 2. Turn on root access and find the printer's address

On the printer's screen:

1. Open **Settings** (the gear), tab **System**, and tap **Root account
   information**.
2. Read the warning, tick **I have read and understood the risks of root
   login**, and wait for the 30-second countdown. Tap **OK**.
3. The screen shows the account (`root`) and its password. Note the password.

You need the printer's IP address. Your router shows it, or the **Network**
tab in the printer's settings. Below it's written as `PRINTER_IP`.

Check that you can log in:

    ssh root@PRINTER_IP

Type the password from the screen. You get a `root@...` prompt. Type `exit` to
leave.

## 3. Back up your configuration

Your `printer.cfg` holds your printer's calibration: the Z offset, the bed
mesh and the input shaper settings. microklippy doesn't change it, but keep a
copy anyway. On your computer:

    scp -O -r root@PRINTER_IP:/usr/data/printer_data/config k1-config-backup
    scp -O root@PRINTER_IP:/etc/init.d/S55klipper_service k1-config-backup/

The second file is the start script that the installer changes (it keeps its
own copy too).

About `-O`: the printer's SSH server (dropbear) only speaks the old `scp`
protocol. Recent OpenSSH versions need `-O` to use it. If your `scp` says
`unknown option -- O`, it's an older version: leave `-O` out.

## 4. Copy microklippy to the printer

From the folder you built in (or where you saved the release build):

    ssh root@PRINTER_IP mkdir -p /usr/data/microklippy
    scp -O target/mipsel-nan2008-linux-musl/release/microklippy tools/k1/mkl-install.sh root@PRINTER_IP:/usr/data/microklippy/

With a release build, copy your downloaded `microklippy` and the project's
[`tools/k1/mkl-install.sh`](../tools/k1/mkl-install.sh) instead.

microklippy must live in `/usr/data/microklippy`: the installer expects it
there.

## 5. Switch to microklippy

Log in and run the installer:

    ssh root@PRINTER_IP
    cd /usr/data/microklippy
    chmod +x microklippy mkl-install.sh
    ./mkl-install.sh on

Creality's start script prints a few lines of its own (`no need to update
custom config files` and its config versions), then the installer prints
`microklippy runs in Klippy's place`. What it did:

- added one line to Creality's start script `/etc/init.d/S55klipper_service`,
  which starts microklippy instead of Creality's Klippy while the file
  `/usr/data/microklippy/enabled` exists (the original script is kept as
  `/usr/data/microklippy/S55klipper_service.orig`);
- created that file, and restarted the Klipper service.

Creality's Klipper files in `/usr/share/klipper` are not touched.

microklippy is ready a few seconds later. If the controller boards still hold
Klippy's configuration, it restarts them once first, as Klipper does after a
configuration change; then the screen is ready again after about half a
minute.

## 6. Check that it's running

- **On the printer:**

      ./mkl-install.sh status

  prints `microklippy`. The log is Klipper's usual one; its newest start
  should be microklippy's:

      grep 'Starting microklippy' /usr/data/printer_data/logs/klippy.log | tail -n 1
      tail -n 20 /usr/data/printer_data/logs/klippy.log

  The second command shows what microklippy did last. After a good start,
  you see `Printer is ready` near the end.
- **On the screen:** the home page shows the temperatures. Home the printer
  from the controls page, and heat the nozzle and the bed. Then print
  something small you have printed before, and stay with the printer.
- **In Fluidd or Mainsail,** if you installed Moonraker: they connect as
  before, and the Klipper version reads `microklippy-0.1.0
  (creality-k1/1.3.3)`. (Moonraker with microklippy was tested on the
  emulator, but not in the proof run of this guide.)

If anything looks wrong, switch back (below) and keep `klippy.log`: it's the
first thing to look at in a bug report.

## What works, and what doesn't

microklippy ran the K1C through these stages on the emulator, each compared
with Creality's Klippy on the same emulated printer:

1. **Starts and idles:** all four controllers (the main board, the nozzle
   board, the bed board and the Linux host controller), the screen, the
   heaters, the fans and their speed readings.
2. **Homes:** sensorless X and Y homing on the TMC2209 drivers.
3. **Probes:** Creality's strain-gauge probe (prtouch), rewritten in Rust:
   Z homing, probing, the nozzle wipe, the bed mesh and the Z offset.
4. **Prints:** from the screen and through Moonraker; pause, resume and
   cancel; layer counts and print history; resuming after a power cut.
   Creality's network service (the one Creality Print talks to) reports the
   print's state, layer and progress. Starting a print from Creality Print
   hasn't been tried.
5. **The first-start self-check:** heating, fans, input shaping (with
   Creality's own resonance helper) and auto levelling, all completed.

Where it deliberately differs from Creality's Klippy (the full list is in
[modules.md, section 3.4](architecture/modules.md#34-differences-from-stock-creality-k1-the-k1c-pilot)):

- **Some stock bugs are fixed.** A probe that never triggers stops after the
  configured number of tries with an error, instead of retrying for ever and
  driving Z down each time. `SAFE_DOWN_Z` works instead of crashing Klipper. A
  mesh after earlier probes without a `G28` no longer crashes at its 25th
  point. `PROBE` returns after a shutdown instead of hanging. A print started
  with `PRINT_PREPARED` before any `CX_ROUGH_G28` uses the default print
  temperatures instead of shutting down.
- **It's faster at some things.** Probes stop sooner after the bed board
  reports a touch. Input shaper calibration and the G-code file's metadata run
  without blocking the printer. On the emulator, microklippy used 1.7 to 4.8
  times less CPU than Creality's Klippy.
- **Small details:** the JSON files Creality's programs read have their keys
  sorted; a leftover shared-memory file after a shaper calibration is
  removed.

What isn't covered:

- **A real printer.** Nothing here has run on real hardware.
- **Sections microklippy doesn't know.** If you added a section to
  `printer.cfg` that microklippy hasn't ported (for example
  `[firmware_retraction]` or `[gcode_button]`), it refuses to start and
  names the section in `klippy.log`. Remove the section or switch back.
- **Creality firmware updates.** Switch back with `./mkl-install.sh remove`
  before you update the firmware (below), and install again afterwards.
- **The K1 Max** (see the table above).

## Switching back to Creality's Klipper

Log in, then:

    cd /usr/data/microklippy
    ./mkl-install.sh off

It prints `Creality's Klippy runs` (after the start script's own lines)
and restarts the Klipper service. The
changed start script stays, but does nothing while `enabled` is missing;
`./mkl-install.sh on` switches to microklippy again.

To undo the install completely:

    ./mkl-install.sh remove

It prints `start script restored; Creality's Klippy runs` (after the start
script's own lines). This puts the original start script back and starts
Creality's Klippy. After `remove` you can delete the folder:

    cd /
    rm -r /usr/data/microklippy

The screen is ready again after a few seconds, as after any Klipper
restart.

## If the printer won't start

microklippy only changes how Klipper starts. Linux, the network and SSH start
before it, so you can still log in when Klipper doesn't come up.

- **The screen says Klipper isn't ready, or shows an error.** Log in and look
  at the end of the log:

      tail -n 50 /usr/data/printer_data/logs/klippy.log

  Then switch back with `/usr/data/microklippy/mkl-install.sh off`.
- **The installer is gone or won't run.** Removing one file is enough to
  switch back by hand:

      rm /usr/data/microklippy/enabled
      /etc/init.d/S55klipper_service restart

- **To put the original start script back by hand:**

      cp -p /usr/data/microklippy/S55klipper_service.orig /etc/init.d/S55klipper_service
      /etc/init.d/S55klipper_service restart

  If that copy is gone too, use the one from your backup (step 3).
- **The printer doesn't respond to SSH at all.** Turn it off and on again.
  Root access stays on across restarts.
