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

    scribbler create NAME generic-cb1 CB1.img cfg=printer.cfg fw.mcu=klipper.bin
    scribbler hw NAME run mcu simulated --unproven
    scribbler start NAME
    scribbler capture NAME start --signals line,endstops,steps,motion
    scribbler gcode NAME FIRMWARE_RESTART      # so the capture sees the connection
    scribbler gcode NAME G28
    scribbler capture NAME stop                # captures/TIME/messages.txt

## microklippy's side

The same simulated board, alone, with its line on a Unix socket: scribbler's
emulator runs one chip from the printer's description (`printer.json` of the
printer above) with the chip's serial line changed from USB to a UART, so the
simulated chip speaks on the first `-serial`:

    qemu-system-arm -display none -icount shift=3,sleep=on,align=on \
        -M printer-boards,desc=printer.json,chip=0,world=world,sim=klipper.bin \
        -serial unix:mcu.sock,server=on,wait=off -serial null

The simulated axes start where the printer's do (the description's "start"),
so both runs home from the same place.

    microklippy printer.cfg --serial mcu=unix:mcu.sock --log mkl.log -c G28
    tools/compare_wirelogs.py messages.txt mkl.log
