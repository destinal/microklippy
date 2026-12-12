# Roadmap

microklippy's plan, phase by phase. What each phase has to show before the
next starts is its gate.

What runs today, printer by printer, and what doesn't yet:
[compatibility.md](compatibility.md).

## 1. The desktop core (done)

Connect to an unchanged Klipper board, read its dictionary, keep its clock,
configure it exactly as Klipper does, and home. Gate: the board receives the
same configuration (the same CRC) and the same homing commands as from
Klipper, on scribbler's simulated BigTreeTech Octopus.

## 2. Motion (done)

Print, not only home: extrusion with pressure advance, Klipper's look-ahead
on real slicer G-code, G2/G3 arcs, input shaping (zv, mzv, zvd, ei, 2hump_ei,
3hump_ei), CoreXY besides cartesian, heaters and fans under control.

Gate (agreed with the owner, 2026-12-11), on a print against Klipper v0.12
on the same simulated board:

- every stepper takes the same number of steps in the same directions as
  with Klipper, apart from forward-back pairs that one host's step+dir+step
  filter cancelled and the other's kept, which are listed (the net position
  is the same);
- microklippy's true (uncompressed) step times lie within 25 us plus the
  solver difference measured for that move (the next point's bound) of the
  steps Klipper sent: Klipper places each step up to 25 us from its own
  true time, and the two true times differ by the solver difference;
- the step solver alone stays under 1 us of Klipper's own C on the same moves
  (at the 99.9th percentile; single steps where a stepper is nearly still
  can differ by a few microseconds, which the point above then allows);
- a step whose time moves far more than its neighbours' for a
  nanosecond-scale change in the input timing is listed, not failed (added
  2026-12-11). The test: replay the print's move queues through Klipper's C
  (`tools/klipper-check --replay`) a second time with each shaper frequency
  scaled by 1.00002, which moves the shaper's pulses by up to about 150 ns.
  Without shaping, start the moves from that step's move on 100 ns later
  instead (`KC_NUDGE`). A step is listed when its time moves by more than
  20 us and by more than ten times as much as each of its two neighbours'.
  On microklippy's own queue, Klipper's C must still place a listed step
  within a few microseconds of microklippy's, as the point above requires;
- the cost per step says which processors can do it.

Listed so far: one step of the CoreXY print with mzv shaping, B belt step
72562 (see the README). The gate passes; the results are in the README.

## 3. Printer features

Probes and bed meshes, TMC drivers, several boards (multi-MCU clock sync),
macros, the objects Moonraker and the slicers expect, on the module design
of docs/architecture/modules.md.

Gaps found so far on the mainline profile (compatibility.md lists the rest):

- `temperature_mcu`: the calibration figures of chips other than STM32 and
  the GD32F303 (RP2040, SAMD, LPC176x, AVR, ...). They get the STM32F1's
  now, so the reading is wrong; Klipper has their figures, or refuses.
- `QUERY_ENDSTOPS` and the `query_endstops/status` endpoint.
- The toolhead on v0.14: `minimum_cruise_ratio` in its status and
  `SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=`, where it still shows v0.11's
  `max_accel_to_decel` and takes `ACCEL_TO_DECEL`.
- `[include]` with wildcards, and paths taken from the including file's
  folder.
- The input-shaper fit on v0.14's (modules.md 3.6).
- Sensorless homing's TMC register writes around a homing move follow
  Klipper v0.11's `tmc.py`; v0.14 writes a different set (seen on the Pi 3B +
  Octopus). On that printer (TMC drivers and a BLTouch) the board's object
  ids are also numbered in another order than Klipper's.

## 4. The ESP32-P4

The no_std crates on the board: the motion core and the planning core as
tasks on the P4's two cores, the boards on its UARTs, USB and CAN.

## 5. The web interface

On small chips the interface is a JavaScript app that runs in the browser
(its static files served once by the chip, or opened from anywhere), talking
to a light HTTP and WebSocket API on the chip: status, G-code, file upload
and print control, temperatures, perhaps a simple live view. A
Moonraker-compatible API stays the option for the Linux build and for stock
setups, where Mainsail and Fluidd should work as they are.

## The Raspberry Pi Pico 2 (RP2350), a side target after the ESP32-P4

Headless: G-code from an SD card or USB, a shorter look-ahead to fit in
520 KB, boards over UARTs first (USB host at full speed and CAN through PIO
later). On the Pico 2 W, Wi-Fi only for the light API above. Its step-rate
budget, from the Cortex-M33 counts in the README at 150 MHz: one core
manages 128,000 to 214,000 steps a second unshaped, 67,000 to 112,000 with
mzv shaping, and 49,000 to 82,000 on a shaped CoreXY belt. That is enough
for a printer that needs about 50,000, with the planning on the other core.

## Stock printers

Running a vendor's printer as its own firmware does, alongside the phases
above (docs/architecture/modules.md):

- vendor profiles: what a printer's stock Klipper changes, chosen by the
  printer, the first one `creality-k1`;
- the K1C pilot: the stock K1C's modules in order, prtouch as the showcase
  (its board steps Z by itself, outside the step queue: the motion core
  lends it the stepper and takes the position back afterwards). Passed all
  five gates against stock (README);
- the Ender-3 V3 KE pilot (the Nebula Pad line, a CR-Touch beside the strain
  gauge, prtouch_v2 and z_compensate ported in a clean room): passed all
  five gates against stock (README);
- closed vendor modules rebuilt in a clean room, each checked on scribbler's
  bench against the stock printer;
- WASM modules, later.

## Klipper Proxy (queued, after the ESP32-P4)

Run your printer's Klipper on any host, through the printer's own mainboard.

- The printer's own board boots a small relay system: a crearmbian flavour,
  RAM-only or in slot B, the stock system untouched.
- It passes each controller chip's line, and its reset lines, byte for byte
  to any Klipper host (Klipper, Kalico or microklippy): over a USB gadget,
  one CDC-ACM port per chip plus a CDC-NCM network link, or over Ethernet.
- In split mode the printer keeps running its screen app (Creality's display
  server, KlipperScreen, or GrumpyScreen as a flavour), talking to the host's
  Klippy and Moonraker over that link.
- It is tried in scribbler first, on a virtual K1C.
