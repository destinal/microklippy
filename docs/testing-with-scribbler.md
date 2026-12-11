# Testing against Klipper with scribbler

microklippy is checked against Klipper itself on emulated hardware: the same
board, the same firmware and the same printer.cfg, once driven by Klipper and
once by microklippy, with every message on the board's line recorded.

## Klipper's side

Klipper runs inside a scribbler printer, never on the computer itself: a
generic Klipper printer on an emulated BigTreeTech CB1 (BTT's CB1 image with
Klipper v0.12), its Octopus v1.1 simulated with Klipper's own firmware build
for it, and Klipper's `config/generic-bigtreetech-octopus-v1.1.cfg` (serial
set to the simulated board's `/dev/serial/by-id` name):

    scribbler create NAME generic-cb1 CB1.img cfg=printer.cfg fw.mcu=klipper.bin \
        run=simulated --unproven
    scribbler set NAME outside=off
    scribbler start NAME
    scribbler capture NAME start --signals line,endstops,steps,motion
    scribbler gcode NAME FIRMWARE_RESTART      # so the capture sees the connection
    scribbler gcode NAME G28
    scribbler capture NAME stop                # captures/TIME/messages.txt

## microklippy's side

The same board, alone, with its line on a Unix socket: `scribbler board`
runs one chip of the printer above by itself (the printer switched off) and
serves its serial line:

    scribbler board NAME
    # Its serial line: unix:.../machines/NAME/run-board/serial.sock
    microklippy printer.cfg --serial mcu=unix:.../serial.sock --log mkl.log -c G28
    scribbler board NAME stop
    tools/compare_wirelogs.py messages.txt mkl.log

`--port N` serves the line on 127.0.0.1:N instead (`--serial mcu=tcp:127.0.0.1:N`).
The chip runs as the printer has it: simulated, or emulated with Klipper's own
firmware build (scribbler then enumerates the chip's USB device and passes on
its serial data). The simulated axes start where the printer's do, so both
runs home from the same place; each `scribbler board` starts them afresh.

## Comparing a print

For phase 2 both hosts print the same G-code file. Klipper's printer has the
file uploaded while it is off (`scribbler upload NAME FILE`); then:

    scribbler capture NAME start --signals line,steps,endstops
    scribbler gcode NAME FIRMWARE_RESTART
    scribbler wait NAME ready --timeout 180
    scribbler gcode NAME "SDCARD_PRINT_FILE FILENAME=print.gcode"
    scribbler wait NAME printing --timeout 120
    scribbler wait NAME print-done --timeout 1800
    scribbler gcode NAME M400               # the moves still queued run before the capture stops
    scribbler capture NAME stop

microklippy prints it on the chip alone, recording its steps before
compression and its queues:

    scribbler board NAME
    MKL_RAW_STEPS=mkl.raw MKL_TRAPQ_LOG=mkl.trapq \
        microklippy printer.cfg --serial mcu=unix:.../serial.sock --log mkl.log --file print.gcode
    scribbler board NAME stop

Then:

    tools/compare_steps.py messages.txt mkl.log --after-homing
    tools/compare_steps.py messages.txt mkl.log --raw mkl.raw --after-homing --limit-us 27
    tools/klipper-check --replay mkl.trapq --pa 0.04 --sx mzv:50 --sy mzv:45   # [--corexy]

The first compares the steps the board ran for each host (each host's
compressor places a step up to 25 us before its true time, so the two may
differ by up to 50 us); the second microklippy's true step times with
Klipper's sent steps; the third microklippy's step solver with Klipper's own
C on the print's queues. Use a freshly started printer for Klipper's side, so
that both hosts home from the same place: from where a previous print ended,
the homing can end a step apart. Fast heating (`scribbler set NAME
fast_heat=on`) saves time and changes no step.
