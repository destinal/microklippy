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
