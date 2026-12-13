# microklippy

A Klipper host written in Rust, without Python: it reads a Klipper
`printer.cfg`, talks to unchanged Klipper boards over Klipper's own MCU
protocol, and plans and steps the motion itself. The aim is a host small
enough for an ESP32-P4 board; for now it runs on a desktop.

Will it run your printer? See [docs/compatibility.md](docs/compatibility.md).

microklippy is derived from [Klipper](https://www.klipper3d.org)
(Copyright (C) 2016-2024 Kevin O'Connor and contributors) and, like Klipper,
is free software under the GNU General Public License version 3 (see
`LICENSE`). Every file that follows Klipper's code says which part.

## Getting started

microklippy hasn't run on a real printer yet: everything below was tested in
the scribbler emulator. To try it in place of Klipper:

- [on a Creality K1C, K1 or K1 SE](docs/getting-started-k1.md) (Creality's
  1.3.x firmware; tested on the K1C with 1.3.3.46);
- [on a Raspberry Pi 3 or Zero 2 W](docs/getting-started-pi.md) running
  MainsailOS or Raspberry Pi OS (64-bit), with a printer on mainline Klipper.

## Stock printers: microklippy in Klippy's place

microklippy now runs stock Creality printers in place of their own Klippy,
inside scribbler's emulated printers: the vendor's `printer.cfg`, screen
program and services stay as they are and talk to microklippy over Klippy's
API socket (docs/architecture/modules.md, "Vendor profiles").

### The K1C pilot: passed

The first was a K1C on Creality's firmware 1.3.3.46 (four boards, CoreXY
with sensorless X and Y, the strain-gauge nozzle probe prtouch, ported in a
clean room). It passed all five gates against stock Klippy on the same
emulated printer:

1. It boots in Klippy's place, the screen connects, and temperatures and
   fans set from the screen match stock.
2. Homing, Z by prtouch included: the boards receive the same
   configuration (the same CRCs), the same prtouch and TMC commands, and the
   same Z steps.
3. Probing and a 5 x 5 mesh match stock within the spread stock shows
   between runs; SAVE_CONFIG writes the same block.
4. Prints from the screen and through Moonraker complete like stock's, with
   pause, resume, cancel and a power-loss resume.
5. A fresh K1C goes through Creality's own first-start pages and
   self-check (heating, fans, input shaping, auto levelling) and prints its
   first file.

On that last gate microklippy used 84 s of the printer's processor over
the self-check, against 433 s for stock Klippy, and 39 s against 102 s for
the first print.

Input shaping first gave scattered results (EI at 37.8, 34.6 and 52.4 Hz).
The cause was microklippy's own: its accelerometer queries took a reply
only if it arrived after the question, and scribbler's simulated board
answers faster than the serial line's own timing would allow, so a reply
could look early; after six such tries the measurement stopped mid-sweep.
Queries now match replies as Klipper does, by the send time of the
command they answer. Five calibrations in a row then gave EI 52.4 Hz with
0.0% vibration each time, as stock does, from the same 410,000 samples.

### The Ender-3 V3 KE pilot: passed

The second was an Ender-3 V3 KE on Creality's firmware 1.1.0.12: a Nebula
Pad, one main board, a bed slinger whose CR-Touch homes Z and probes the
mesh, and a strain gauge in the nozzle for the automatic Z offset and the
nozzle cleaning (Creality's compiled prtouch_v2 and z_compensate, both
ported in a clean room). Its profile, `creality-nebula`, switches what the
KE does differently from the K1 (docs/architecture/modules.md, 3.5). It
passed the same five gates against stock Klippy on the same emulated
printer, its chips simulated:

1. It boots in Klippy's place and the screen connects. The main board
   receives the same configuration (the same CRC as stock) and the same
   TMC2208 traffic.
2. Homing with the CR-Touch sends the same commands and the same Z steps;
   every trigger lands within a step of stock's.
3. `PROBE` gives 1.706 on both, `PROBE_ACCURACY` a range of 0, the 25-point
   mesh matches, and `SAVE_CONFIG` writes the same block.
4. Prints from the screen and through Moonraker complete like stock's, with
   pause, resume, cancel and a power-loss resume (the KE's own record and
   restore).
5. A new KE, with microklippy installed while the screen showed its
   language page, goes through Creality's first-start pages, the whole
   self-check (heating, nozzle cleaning, automatic Z offset, a 25-point
   mesh) and the screen's input shaping, then prints its first file from
   the screen. In scribbler's model of the printed plastic, the first layer
   lies exactly where stock's does: 0.30 mm above the bed for the G-code's
   0.2 mm, on both, since Creality's calibration leaves the nozzle 0.1 mm
   above where it touched.

Gate 5, side by side on two new KEs (fast heating on):

| | microklippy | stock Klippy |
|---|---|---|
| first-start pages and self-check | 6 min 52 s | 6 min 10 s |
| automatic Z offset | 1.698, from all four points (75 s) | 1.703, from two of its four (38 s) |
| input shaping from the screen | mzv 53.0 Hz in X, 43.8 Hz in Y | mzv 46.2 Hz in X, 41.2 Hz in Y |
| CPU, self-check | 40 s | 53 s |
| CPU, input shaping | 54 s, plus 79 s for the PSD helper | 218 s, plus 101 s |
| CPU, first print (with the screen's calibration) | 66 s | 109 s |
| memory at its peak (input shaping) | 57 MB | 88 MB |
| memory while printing | 29 MB | 44 MB |

(Memory is the PSS of Klipper's process and its children, Creality's
metadata reader and PSD helper included; the pad has 197 MB.) In gate 4's
Moonraker print with a pause, microklippy used 39 s of CPU against 67 s,
and 8 MB of memory against 19 MB.

Stock's input shaping scatters on the emulated pad: six calibrations of Y
gave mzv 43.0, 32.2, 40.4, 43.6, 44.0 and 43.8 Hz, keeping between 74% and
99% of the samples. On scribbler's emulated Nebula Pad, reading the
accelerometer over its bit-banged SPI keeps one of the pad's two cores 50
to 85% busy, both cores are nearly full during the sweep, stock Klippy is
starved for seconds at a time, and part of the samples are then dated
outside the measurement. microklippy needs
less than a third of the CPU, kept 99% of the samples in each of three runs
and gave 43.6 to 43.8 Hz. This is scribbler's to fix, not stock's.

Where Creality's compiled modules have bugs, microklippy fixes them (a
gauge that never triggers no longer drives the nozzle 25 mm into the bed,
the automatic Z offset uses all four of its points, and others); each one
is listed in modules.md, 3.5.

### Mainline Klipper v0.14 as the core

The core now follows mainline Klipper v0.14 for probing and bed meshes
(`probe`, `manual_probe`, `bed_mesh`, `bltouch`), with what Creality's
printers do differently kept behind their profiles
(docs/architecture/modules.md, 3.6). Checked in scribbler, each print's
first layer measured where the plastic really went:

- **A Raspberry Pi 3B with a BigTreeTech Octopus on Klipper v0.14**
  (MainsailOS 3.0.2), a BLTouch homing Z and probing a 5 x 5 mesh: G28 by
  probing, `PROBE` and `BED_MESH_CALIBRATE` give the same answers, the same
  probe status and the same SAVE_CONFIG block as Klipper v0.14 on the same
  printer, and a print's first layer lies where Klipper's does.
- **The K1C and the KE on Creality's firmware**, after the change: homing,
  the meshes (prtouch on the K1C, the CR-Touch on the KE) and prints from the
  screen and through the API match stock; on the K1C, a print's first layer
  lies at the same height as stock's, and a power-loss resume continues at
  the same height as stock's resume.
- **A K1C whose boards run Kalico's own firmware**, with crearmbian's
  configuration (the mainline profile): ready, homing with crearmbian's
  manual Z, `ACCELEROMETER_QUERY`, `SHAPER_CALIBRATE` and a print whose first
  layer lies at the G-code's 0.2 mm.

## State: phase 2 (motion) done

microklippy prints. On a simulated BigTreeTech Octopus v1.1 running
Klipper's own firmware build (v0.12.0-125), it prints a real slicer file
(the first three layers of an OrcaSlicer 3DBenchy) with the same steps as
Klipper v0.12 printing the same file on the same simulated board.

What works:

- Klipper's `printer.cfg` for a cartesian or CoreXY printer with one board:
  steppers, endstops, the extruder, heaters, the part fan, `[input_shaper]`,
  `[gcode_arcs]`, `[board_pins]`. The board receives the same configuration
  as from Klipper (the same CRC), and is restarted as Klipper restarts it.
- Homing (G28): trigger synchronisation, homing moves given out in small
  pieces, retract and second homing, the halt position worked back through
  the kinematics (both belts on CoreXY).
- Motion: Klipper's look-ahead and its timing (the flush and priming
  rules, the board's move queue), Klipper's iterative step solver for
  cartesian and CoreXY steppers and the extruder, pressure advance with its
  smoothing, input shaping (zv, mzv, zvd, ei, 2hump_ei, 3hump_ei, per axis,
  with damping ratios), Klipper's step compression.
- G-code: G0/G1, G2/G3 (gcode_arcs), G4, G17/G18/G19, G90/G91, G92, M82/M83,
  M104/M109, M140/M190, M106/M107, M204, M220, M221, M400, M84, M105, M114,
  SET_VELOCITY_LIMIT, SET_PRESSURE_ADVANCE, SET_INPUT_SHAPER,
  SET_HEATER_TEMPERATURE, GET_POSITION; `--file` prints a file as
  virtual_sdcard does.
- Heaters: PID and watermark control on each reading, the heater's PWM sent
  ahead as Klipper sends it, verify_heater. Fans with kick start.

Since then (phase 3, through the stock-printer pilots above): several
boards, probes and bed meshes, TMC2208 and TMC2209 drivers, macros, Klippy's
API socket. Not yet: the ESP32-P4 port itself (docs/roadmap.md).

Phase correction, an optional module: a port of
[klipper-phase-correction](https://github.com/tetsu97/klipper-phase-correction)
by tetsu97 (v0.16.0, GPLv3), which follows Prusa's phase stepping. It is on
for a printer whose `printer.cfg` has a `[phase_correction]` section, as with
the plugin installed in Klipper, and it can be left out of a build (the cargo
feature `phase-correction`, on by default). The motors' error over their
electrical cycle is measured with the accelerometer and cancelled by step
timing; the plugin's profile.json, its calibration and verification, its
status object and API endpoints, so its web panel and its Mainsail panel work
through Moonraker. Compared with Klipper v0.14.0 running the plugin on the
same emulated printer: the same correction applied to the steps, the same
reduction of the motor vibration (scribbler's true head, about -96 %).

### Phase 2 results

The bench: a BigTreeTech Octopus v1.1 simulated by scribbler, running
Klipper's own firmware build. On one side Klipper v0.12 runs inside an
emulated CB1 printer computer, recorded with `scribbler capture`. On the
other, microklippy drives the same board, run alone with `scribbler board`.
Both print the first three layers of an OrcaSlicer 3DBenchy (about 3200
lines, three minutes of printing, with a plain start and end in place of the
printer's macros) with pressure advance 0.04 and smoothing 0.04, in five
variants:

- mzv shaping at 50/45 Hz;
- no shaping;
- zv;
- ei;
- arcs: mzv, with five G2/G3 arcs (through `[gcode_arcs]`) before the layers.

A CoreXY printer on the same board prints two variants, mzv and no shaping.
Klipper's side heats fast (scribbler's `fast_heat`), which changes no step.
Steps are compared from the end of homing on, per stepper (X, Y, Z and the
extruder, or the A and B belts, Z and the extruder), about 650,000 steps a
print.

The gate (docs/roadmap.md) and the results:

- **Counts and directions: exact.** Every stepper takes the same number of
  steps in the same directions in all seven prints, with two exceptions, both
  on X (one in the mzv print, one in the arcs print). In each, Klipper kept a
  forward-back pair of steps less than 1.5 ms apart, which microklippy's
  step+dir+step filter cancelled; the net position is the same.
- **Step times against Klipper's sent steps.** microklippy's true step
  times, before compression, lie within 25.9 us of the steps Klipper sent, on
  every stepper of the five cartesian prints and the unshaped CoreXY print.
  The gate's bound there is 25 us plus the solver difference for that move.
  The steps the board ran for each host (both compressed) are within 25.5 us
  of each other.
- **One step listed as nearly still: CoreXY with mzv, B belt step 72562**
  (of 258,196). The gate lists such steps rather than failing them; the
  owner accepted this one on 2026-12-11.
  - It comes 52.85 us from Klipper's sent step, where gate 1's bound is
    28.8 us. Its neighbours are within 2 us.
  - B turns round there, during a near-diagonal move that x and y shape
    differently (50 and 45 Hz), and crosses the same step boundary twice,
    15.8 ms apart.
  - The roadmap's test flags it. With shaper_freq_x scaled from 50 to
    50.001 Hz, it moves by 83.1 us, against 3.1 and 0.13 us for its
    neighbours (steps 72561 and 72563).
  - On microklippy's own queue, Klipper's C places it within 3.8 us. The
    difference therefore comes from the move times, which Klipper keeps in
    double precision and microklippy in whole nanoseconds, not from the step
    solver.
- **The step solver against Klipper's C.** `tools/klipper-check --replay`
  runs each print's recorded move queues through both solvers. The counts
  and directions are identical, and the 99.9th percentile is at most 0.47 us.
  - Cartesian: the worst step is 3.9 us, at an X reversal.
  - CoreXY: the worst is 20 us, on belt steps 12 to 52 ms apart, where a
    belt is nearly still (under 0.002 of a step, about 25 nm).
  - Extruder: the worst is 1.1 us.
  - On print-like test moves for every shaper type, the counts are identical
    and the worst step is 2.2 us.
- **Timing.** Both hosts print each file in the same time (180 to 184 s
  with microklippy) without a stall. microklippy's motion core used 0.5 to
  1.1 s of processor time per print on the desktop.

### Cost per step

`tools/mkl-bench` runs the motion core (solver and step compression) on nine
cases, most of about 16,000 steps. QEMU's user-mode emulators count every
instruction it executes, for three targets:

- the ESP32-P4's riscv32imafc;
- the RP2350's thumbv8m.main-none-eabihf (Cortex-M33);
- the ESP32-S3's Xtensa LX7 (Espressif's Rust toolchain, upstream
  qemu-xtensa with its de233_fpu core).

All three have a single-precision FPU and none for double precision. The steps come out bit for bit the same on all three and on x86-64.
The table gives instructions a step, as solver + compressor:

| case | RV32IMAFC (ESP32-P4) | Cortex-M33 (RP2350) | Xtensa LX7 (ESP32-S3) |
|---|---|---|---|
| cartesian x | 486 + 183 | 370 + 214 | 807 + 188 |
| cartesian x, mzv 50 Hz | 926 + 196 | 884 + 230 | 1350 + 207 |
| cartesian x, ei 50 Hz | 965 + 197 | 926 + 231 | 1400 + 208 |
| cartesian x, 3hump_ei 50 Hz | 1317 + 203 | 1334 + 238 | 1843 + 216 |
| corexy a, mzv 50 / ei 40 Hz | 1265 + 199 | 1288 + 232 | 1800 + 212 |
| extruder | 957 + 267 | 668 + 390 | 1554 + 241 |
| extruder, pa 0.04 | 3049 + 367 | 2528 + 494 | 4735 + 372 |
| extruder, pa 0.4 | 1701 + 282 | 1392 + 349 | 2741 + 303 |
| cartesian x mzv + extruder pa 0.04 | 1046 + 205 | 980 + 238 | 1544 + 217 |

The S3 column is corrected for one detail of the emulator. Its core lacks the
S3's MUL32_HIGH instruction, so that build calls `__muldi3` (34 instructions)
for each 64-bit multiply. The correction removes 88% of the instructions
counted in it, which is what the S3 does inline. Float division is a library
call (`__divsf3`) in that build, as it is on the real chip with today's
toolchain: about 12% of the S3's instructions.

The counts are exact for these builds; the step rates are estimates. A
step's cycles are its instructions times the cycles per instruction, taken
as 1.2 to 2.0 for all three: in-order cores running from cache or SRAM,
with memory accesses about a quarter of the instructions and FPU work a
seventh. That puts each rate within a factor of about 1.7. On one core,
with the planning, the board lines and the clock sync on the other:

| steps a second, one core (CPI 1.2 - 2.0) | cartesian | cartesian mzv | CoreXY mzv/ei | X mzv + extruder PA |
|---|---|---|---|---|
| ESP32-P4 (RV32IMAFC, 400 MHz) | 299k - 498k | 178k - 297k | 137k - 228k | 160k - 266k |
| RP2350 (Cortex-M33, 150 MHz) | 128k - 214k | 67k - 112k | 49k - 82k | 62k - 103k |
| ESP32-S3 (Xtensa LX7, 240 MHz) | 121k - 201k | 77k - 128k | 60k - 99k | 68k - 114k |

A busy printer moving at 300 mm/s with 80 steps/mm on each of two axes asks
for about 50,000 steps a second, plus the extruder (about 4% of a print's
steps). The P4 can do that with input shaping on any kinematics, with room
to spare; the RP2350 and the S3 can do it, but not with much room once
shaping is on. On the desktop (x86-64), the solver takes 50 to 180 ns a
step, about twice as long as Klipper's C, which works in doubles. The
extruder with pressure advance costs less than Klipper's own form of it:
about 420 against 620 ns a step on x86-64. On RV32 the comparison uses
Klipper's form built into microklippy (feature `pa-absolute-form`): 3049
against 3151 instructions a step at PA 0.04, and 1701 against 1937 at
PA 0.4.

`docs/hardware-targets.md` turns these figures into a guide to the
hardware: which microcontrollers and Linux chips microklippy can run on,
what printers each can drive, and what has been measured so far.

## Design

- **Time** is a 64-bit count of a fixed host tick (one nanosecond). Each
  board's clock relates to it by integer offsets and rates: the clock sync is
  Klipper's decaying regression done in integers, and the print time maps to
  the main board's clock at its nominal rate, as Klipper's print time does.
  No double-precision seconds in the core.
- **Geometry** is float32 within a move segment, relative to its start;
  positions between moves are integers (1e-9 mm), so nothing drifts. The
  step solver works on positions relative to each stepper's own commanded
  position and times relative to a segment of at most 0.5 s, so float32
  keeps step times to tens of nanoseconds; its search is Klipper's, and it
  stops when a guess is within 50 ns of the step's time. Each step's clock is
  counted from an exact reference at the board's rate with multiplications
  only: no 64-bit division and no double precision per step.
- **Two cores.** The motion core (board lines, clock sync, trapezoid queue,
  step generation, step compression, the boards' move queues, the homing
  trigger dispatch) runs on its own thread and never waits for the planning
  core: it reads one input queue and answers on another. The planning core
  (printer.cfg, G-code, look-ahead, homing logic) may block; it hands planned
  moves over and asks the motion core for what it needs. On the ESP32-P4 each
  becomes a task on its own processor core. Room is left for a module that
  steps a motor on the board by itself, outside the step queue (Creality's
  prtouch moves Z that way): the motion core flushes and lends it that
  stepper, then takes it back with the board's position, as it already does
  at the end of a homing move (stepper_get_position, then the step
  compressor's and the kinematics' positions set from it).
- **Boards are unchanged**: Klipper's framing, sequence numbers,
  retransmission and CRC; commands built from each board's data dictionary.

## Crates

| crate | what | no_std |
|---|---|---|
| `mkl-proto` | message blocks, VLQ parameters, the data dictionary (zlib JSON), encoding and decoding | yes (alloc) |
| `mkl-time` | host ticks, board clock maps, clock synchronisation in integers | yes |
| `mkl-link` | the host end of a board line: sequence numbers, acknowledgements, retransmission, receive window, command queues released by clock (serialqueue.c, without threads) | yes (alloc) |
| `mkl-motion` | step compression and move queue ordering (ported from chelper), the trapezoid queue, Klipper's iterative step solver with cartesian, CoreXY and extruder positions, pressure advance and input shaping, the look-ahead | yes (alloc) |
| `mkl-config` | printer.cfg, pin names, thermistors | yes (alloc) |
| `mkl-host` | the desktop program `microklippy`: the two cores as threads, board lines on sockets or serial ports, the printer objects, toolhead, homing, heaters and fans, G-code | std |

## Running it

    cargo build --release
    microklippy printer.cfg [--serial mcu=unix:PATH | --serial mcu=tcp:HOST:PORT] \
        [--log wire.log] [-c G28 -c "G1 X10 F3000" ...] [--file print.gcode] [--stdin]

`--serial` replaces `[mcu] serial:` (a serial device path works too, on
Unix). `--log` writes every message on the line, decoded, in the form
scribbler's logic analyzer writes Klipper's (`messages.txt`), so that
`tools/compare_wirelogs.py KLIPPER_MESSAGES MICROKLIPPY_LOG` can compare
the two (homing, command by command), and `tools/compare_steps.py` compares
the steps of a whole print. `MKL_RAW_STEPS=FILE` records every step before
compression and `MKL_TRAPQ_LOG=FILE` every move of the queues, for
comparing with Klipper's own step solver (`tools/klipper-check --replay`).
`docs/testing-with-scribbler.md` describes the test bench.

## Tools

- `tools/klipper-check`: microklippy's step solver against Klipper's own C
  (klippy/chelper, compiled from a Klipper checkout given as KLIPPER_DIR;
  nothing of it is copied here), on print-like moves or on a print's
  recorded queues (`--replay`).
- `tools/compare_steps.py`: two hosts' steps over a whole print, from their
  decoded wire logs.
- `tools/mkl-bench`, `tools/count-insns.sh`, `tools/insn-mix.sh`: what the
  step solver and compressor cost per step, timed on the desktop and
  counted instruction by instruction on riscv32imafc, thumbv8m.main and
  Xtensa (ESP32-S3) under QEMU's user-mode emulators.

## Tests

    cargo test --workspace

Among them: the step compressor and solver reproduce the commands Klipper
sent for X's first homing acceleration; input shaping keeps a move's steps
and its cruise; pressure advance stays even through a long cruise; the
thermistor limits match the values Klipper sent for the Octopus's two
sensors.
