# microklippy

A Klipper host written in Rust, without Python: it reads a Klipper
`printer.cfg`, talks to unchanged Klipper boards over Klipper's own MCU
protocol, and plans and steps the motion itself. The aim is a host small
enough for an ESP32-P4 board; for now it runs on a desktop.

microklippy is derived from [Klipper](https://www.klipper3d.org)
(Copyright (C) 2016-2024 Kevin O'Connor and contributors) and, like Klipper,
is free software under the GNU General Public License version 3 (see
`LICENSE`). Every file that follows Klipper's code says which part.

## State: phase 1 (desktop prototype)

What works, on a simulated BigTreeTech Octopus v1.1 running Klipper's own
firmware build (v0.12.0-125):

- Reads Klipper's `generic-bigtreetech-octopus-v1.1.cfg` (cartesian: X, Y, Z,
  extruder, heated bed, part fan): sections, multi-line values, includes, the
  SAVE_CONFIG block, `[board_pins]` aliases, inverted and pulled-up pins.
- Connects to the board, reads its data dictionary (identify), keeps its clock
  synchronised, and configures it: the board receives the same 24
  configuration commands, in the same order, as from Klipper, and reports the
  same configuration CRC (2352425235).
- Homes (G28, G28 X/Y/Z) through the endstops: trigger synchronisation,
  homing moves given out in small pieces, retract and second homing at half
  speed, the halt position worked back from the trigger.
- Moves (G0/G1 with look-ahead), G4, G90/G91, G92, M400, M84, M114, M105
  (temperatures read, heaters and fans configured but not yet controlled),
  GET_POSITION, STATUS.
- Starting again with the board still configured: its CRC is checked and the
  restart commands sent, as Klipper does.

Compared command by command with Klipper v0.12 homing the same simulated
board (`tools/compare_wirelogs.py`): the configuration and initial commands,
each homing move's trigger set-up, the number of steps before each trigger,
and everything sent after the trigger are identical; the step times, measured
from each move's first step, are within 7.1 us of Klipper's (Klipper's own
step compression allows 25 us). Absolute clocks differ only by when each host
started its moves. One run of G28: 0.43 s from start to ready, 13.9 s homing,
24 ms of processor time in the motion core and 6 ms in the planning core.

Not yet: heater and fan control, extrusion, several boards, CoreXY and other
kinematics, probes and sensorless homing, TMC drivers, input shaping, a
network API (Moonraker), the ESP32-P4 port itself.

## Design

- **Time** is a 64-bit count of a fixed host tick (one nanosecond). Each
  board's clock relates to it by integer offsets and rates: the clock sync is
  Klipper's decaying regression done in integers, and the print time maps to
  the main board's clock at its nominal rate, as Klipper's print time does.
  No double-precision seconds in the core.
- **Geometry** is float32 within a move segment, relative to its start;
  positions between moves are integers (1e-9 mm), so nothing drifts.
- **Two cores.** The motion core (board lines, clock sync, trapezoid queue,
  step generation, step compression, the boards' move queues, the homing
  trigger dispatch) runs on its own thread and never waits for the planning
  core: it reads one input queue and answers on another. The planning core
  (printer.cfg, G-code, look-ahead, homing logic) may block; it hands planned
  moves over and asks the motion core for what it needs. On the ESP32-P4 each
  becomes a task on its own processor core.
- **Boards are unchanged**: Klipper's framing, sequence numbers,
  retransmission and CRC; commands built from each board's data dictionary.

## Crates

| crate | what | no_std |
|---|---|---|
| `mkl-proto` | message blocks, VLQ parameters, the data dictionary (zlib JSON), encoding and decoding | yes (alloc) |
| `mkl-time` | host ticks, board clock maps, clock synchronisation in integers | yes |
| `mkl-link` | the host end of a board line: sequence numbers, acknowledgements, retransmission, receive window, command queues released by clock (serialqueue.c, without threads) | yes (alloc) |
| `mkl-motion` | step compression and move queue ordering (ported from chelper), trapezoid segments, a closed-form step solver for linear axes, the look-ahead | yes (alloc) |
| `mkl-config` | printer.cfg, pin names, thermistors | yes (alloc) |
| `mkl-host` | the desktop program `microklippy`: the two cores as threads, board lines on sockets or serial ports, the printer objects, toolhead, homing, G-code | std |

## Running it

    cargo build --release
    microklippy printer.cfg [--serial mcu=unix:PATH | --serial mcu=tcp:HOST:PORT] \
        [--log wire.log] [-c G28 -c "G1 X10 F3000" ...] [--stdin]

`--serial` replaces `[mcu] serial:` (a serial device path works too, on
Unix). `--log` writes every message on the line, decoded, in the form
scribbler's logic analyzer writes Klipper's (`messages.txt`), so that
`tools/compare_wirelogs.py KLIPPER_MESSAGES MICROKLIPPY_LOG` can compare
the two. `docs/testing-with-scribbler.md` describes the test bench.

## Tests

    cargo test --workspace

Among them: the step compressor and solver reproduce the commands Klipper
sent for X's first homing acceleration; the thermistor limits match the
values Klipper sent for the Octopus's two sensors.
