# Hardware targets

Where microklippy can run, and what it can drive there. There are two builds:

- **Standalone**, on a microcontroller with no Linux: the `no_std` crates
  as firmware, with the motion core on one processor core and the planning on
  the other. Only the motion core has been built for these chips so far, to
  count what a step costs (README, "Cost per step"). The firmware itself is
  phase 4 of the [roadmap](roadmap.md).
- **Linux**, on the printer's own computer or any single-board computer,
  where microklippy replaces Klippy in place: the vendor's `printer.cfg`,
  modules, screen program and Moonraker stay as they are
  ([modules.md](architecture/modules.md)).

State as of 2026-12-11.

## How to read the numbers

Every figure carries one of these marks:

| mark | meaning |
|---|---|
| **[measured]** | measured by microklippy's own tools or on scribbler's emulated printers; the conditions are given |
| **[estimate]** | worked out from measured figures and stated assumptions; it says what it rests on |
| **[vendor]** | from the chip or board maker's datasheet or product page (see Sources) |
| **[read]** | read from a printer's firmware, device tree, board photos or a real printer's `/proc/meminfo` during the survey of stock printers |
| **[not checked]** | believed, but not checked against a source for this page |

Prices are rough: US dollars, list or typical street prices seen in
December 2026. Memory prices rose sharply in 2026, so anything with a lot of
DRAM costs more than it did at launch.

## 1. Microcontrollers for a standalone microklippy

### 1.1 The chips

| | ESP32-P4 | ESP32-S3 | RP2350 (Pico 2) |
|---|---|---|---|
| cores | 2 x RISC-V (RV32IMAFC), plus a 40 MHz low-power core [vendor] | 2 x Xtensa LX7 [vendor] | 2 x Cortex-M33 (or 2 x Hazard3 RISC-V) [vendor] |
| clock | 400 MHz on chip revision v3.x; 360 MHz on the older v1.3, which is being retired [vendor] | 240 MHz [vendor] | 150 MHz [vendor] |
| RAM | 768 KB on-chip SRAM, and 16 or 32 MB PSRAM in the package [vendor] | 512 KB SRAM [vendor]; 8 MB octal PSRAM on the common N16R8 modules [vendor] | 520 KB SRAM [vendor]; PSRAM only as an add-on on a second chip select (8 MB on Pimoroni's Pico Plus 2) [vendor] |
| flash | external (16 MB on Waveshare's ESP32-P4-NANO) [vendor] | in package or on the module, 8-16 MB typical [vendor] | external QSPI, 4 MB on the Pico 2 [vendor] |
| FPU | single precision [vendor] | single precision [vendor] | single precision, plus a simple double-precision coprocessor on the Arm cores [vendor] |
| UARTs | 5, plus 1 low-power UART [vendor] | 3 [vendor] | 2, more through PIO (12 state machines) [vendor] |
| USB | USB 2.0 high-speed OTG and full-speed OTG [vendor] | full-speed OTG [vendor] | USB 1.1 full-speed host or device [vendor] |
| CAN | 3 TWAI controllers, CAN 2.0 up to 1 Mbit/s, no CAN FD [vendor] | 1 TWAI controller [vendor] | none; CAN through PIO (Klipper's own `can2040` does this on the RP2040) |
| network | Ethernet MAC on chip; no radio, so boards add an ESP32-C6 for Wi-Fi [vendor] | 2.4 GHz Wi-Fi 4 and Bluetooth LE [vendor] | none on the Pico 2; the Pico 2 W adds 2.4 GHz Wi-Fi 4 and Bluetooth [vendor] |
| a board, roughly | Waveshare ESP32-P4-NANO (Ethernet, ESP32-C6 Wi-Fi, 32 MB PSRAM): $19 [vendor, 2026-12] | N16R8 dev boards: $11-14 from marketplace sellers [seen 2026-12] | Pico 2: $5, Pico 2 W: $7 (list) [vendor] |
| microklippy status | motion core built and benchmarked under QEMU; firmware port next (phase 4) | motion core built and benchmarked under QEMU | motion core built and benchmarked under QEMU; a side target after the P4 |

How the boards would connect (Klipper's own links, unchanged):

- **USB:** most modern Klipper boards are full-speed USB CDC devices. The P4
  and the S3 can be USB hosts through their OTG ports, and the RP2350
  through its USB 1.1 controller. Several boards need a hub. The vendors'
  SDKs have USB host CDC-ACM support; microklippy hasn't used it yet.
- **UART:** a board on a serial line, as on many printers' own boards. The
  P4 has the most of them.
- **CAN:** Klipper uses classic CAN 2.0, which the P4's three controllers and
  the S3's one can carry, each with an external transceiver. The RP2350
  would need PIO.

### 1.2 What a step costs

`tools/mkl-bench` runs the motion core (step solver and step compression)
and counts every instruction under QEMU's user-mode emulators. The counts
are exact for these builds **[measured]**, and the steps come out bit for bit
the same on all three chips and on x86-64. The README has the full table;
in short, solver + compressor instructions a step:

| case | ESP32-P4 | RP2350 | ESP32-S3 |
|---|---|---|---|
| cartesian, no shaping | 486 + 183 | 370 + 214 | 807 + 188 |
| cartesian, mzv 50 Hz | 926 + 196 | 884 + 230 | 1350 + 207 |
| CoreXY belt, mzv 50 / ei 40 Hz | 1265 + 199 | 1288 + 232 | 1800 + 212 |
| extruder, pressure advance 0.04 | 3049 + 367 | 2528 + 494 | 4735 + 372 |

Turning instructions into steps a second needs a cycles-per-instruction
figure, taken as 1.2 to 2.0 for all three chips (in-order cores running from
cache or SRAM). That makes every rate below an **[estimate]**, good to a
factor of about 1.7. They assume one core does nothing but make steps, with
the planning, the board lines and the clock sync on the other core.

| steps a second, one core | cartesian | cartesian mzv | CoreXY mzv/ei |
|---|---|---|---|
| ESP32-P4 (400 MHz) | 299k - 498k | 178k - 297k | 137k - 228k |
| RP2350 (150 MHz) | 128k - 214k | 67k - 112k | 49k - 82k |
| ESP32-S3 (240 MHz) | 121k - 201k | 77k - 128k | 60k - 99k |

On a v1.3 P4 at 360 MHz, take a tenth off the P4's figures.

### 1.3 What each can drive

What a printer asks for at its fastest straight moves **[estimate]**, from
its steps per mm and speed. On CoreXY, a move along X turns both belts at
the full speed. The extruder adds a few per cent (about 4% of a print's
steps, the README's phase 2 bench). Input shaping doesn't add steps, but it
makes each one dearer, which the table above already counts.

| printer | steps/mm | speed | peak demand **[estimate]** |
|---|---|---|---|
| bed slinger (Ender-3 class), shaped | 80 (16 microsteps, 40 mm per turn) | 100 - 200 mm/s | 10k - 25k steps/s |
| fast CoreXY, shaped | 80 | 300 mm/s | about 50k steps/s |
| fast CoreXY, shaped | 80 | 500 mm/s | about 85k steps/s |
| K1 / K1C, shaped | 160 (32 microsteps, 40 mm per turn, as stock) | 600 mm/s | about 200k steps/s |

For scale, a real K1C slicer file on scribbler's emulated K1C (a disc with
arcs, K1C profiles) made 2.6 million steps in 141 s of printing: about 19,000
steps a second on average **[measured]**. The peaks are short. How much of a
peak the look-ahead and the boards' move queues can absorb on a slower chip
hasn't been measured.

So, by the estimates above:

| | bed slinger, 100-200 mm/s | fast CoreXY, 300 mm/s | fast CoreXY, 500 mm/s | K1 at 600 mm/s |
|---|---|---|---|---|
| ESP32-P4 | yes, with lots of room | yes, with room | yes | only at the optimistic end of the estimate (137k-228k against about 200k); yes at 16 microsteps (about 100k) |
| RP2350 | yes | just; no room at the pessimistic end (49k) | no | no |
| ESP32-S3 | yes | yes, with little room | at best just | no |

### 1.4 Limits of the standalone build

- **Memory for the look-ahead.** The P4 and the S3 (with PSRAM) have room
  for Klipper's full look-ahead, G-code buffering and the boards' data
  dictionaries. The RP2350 has 520 KB for everything, so it gets a shorter
  look-ahead ([roadmap](roadmap.md)). Its exact budget hasn't been
  measured.
- **Double precision in the planning.** The per-step path uses no doubles,
  but the planning core and the modules compute in `f64`, as Klippy does,
  so that probe results and mesh values match. On the P4 and the S3 that is
  software floating point. That's fine for code that runs a few times per
  command, but its cost hasn't been measured on these chips.
- **No Mainsail or Fluidd.** They need Moonraker, which is a Python program
  with a database and file management, and no microcontroller can run it.
  The plan for small chips is a JavaScript app that runs in the browser,
  talking to a light HTTP and WebSocket API on the chip: status, G-code,
  file upload, print control and temperatures (roadmap, phase 5). The
  Moonraker-compatible API stays the option for the Linux build.
- **Stock printer software needs Linux.** Every stock vendor stack in the
  survey runs its screen program, cloud services and closed modules on the
  printer's own Linux computer. A standalone microklippy is for printers
  with a mainline-like configuration (the
  [survey's table](architecture/modules.md#7-what-the-survey-found)), or
  with the printer's own computer relaying its boards (section 3).
- **No step-rate figure is measured on real hardware yet.** No ESP32-P4,
  S3 or RP2350 board has run microklippy.

### 1.5 Other plausible microcontrollers (not measured)

None of these has been built or counted. They are here because they look
like a good fit on paper.

- **STM32H7** (Cortex-M7, 480-550 MHz): double-precision FPU, about
  0.5-1 MB SRAM, FDCAN, Ethernet and USB high-speed (with an external PHY)
  [not checked]. Several Klipper mainboards already carry an STM32H723
  [not checked]. Most H7 parts have one core, so the motion core and the
  planning would share it.
- **NXP i.MX RT1062** (Teensy 4.1): a Cortex-M7 at 600 MHz with single and
  double-precision floating point, 1 MB RAM, 8 MB flash, pads for up to two
  8 MB PSRAM chips, USB host at high speed, 10/100 Ethernet, 3 CAN ports
  (one CAN FD) and 8 serial ports [vendor]. It has one core. A Teensy 4.1
  costs about $30-35 [not checked].

The Cortex-M7 runs nearly the same Thumb-2 code as the RP2350's M33 and can
issue two instructions a cycle, so at 550-600 MHz both look at least as fast
per step as the ESP32-P4 **[estimate, from clock and instruction set only]**.
With one core, though, the planning would take time away from the steps.

## 2. Linux SoCs for the Linux build

Here microklippy is an ordinary Linux program in Klippy's place. It needs
no Python, and the vendor's programs keep talking to it over Klippy's socket.

### 2.1 The printers' chips, and common single-board computers

| chip | printers | architecture and ABI | cores, clock | RAM | build status |
|---|---|---|---|---|---|
| **Ingenic X2000E** | K1, K1C, K1 SE, K1 Max; Nebula Pad printers (Ender-3 V3 KE, CR-10 SE, Ender-3 V3 SE kit, Ender-5 Max) | 32-bit little-endian MIPS (MIPS32r5), hard float FP-XX, **NaN-2008**; static **musl** build (see 2.3) | 2 x XBurst2 at 1.2 GHz, plus a small XBurst0 core [not checked] | 256 MiB [read] | **built and tested** on scribbler's emulated K1C (1.3.3.46, section 2.2); the KE port is in progress; not yet run on a real printer |
| **Ingenic X2600** | FlashForge Creator 5, Creator 5 Pro (stock, and OpenCreator from Scratch) | as the X2000E: 32-bit MIPS, XBurst2 | 2 x XBurst2, as the X2000E's [read]; plus a small RISC-V core [read]; clock not checked | 512 MiB on a real Creator 5 (X2600H) [read]; the X2600E has 256 MiB [read] | **not yet**; the MIPS build should run unchanged, but that hasn't been tried |
| **Allwinner T113** | Hi, Ender-3 V4, K2, K2 Pro, K2 Plus, K3, SPARKX i7 and i8 | 32-bit ARMv7-A, hard float (armhf); `armv7-unknown-linux-gnueabihf` or `-musleabihf` | 2 x Cortex-A7 up to 1.2 GHz [not checked]; the T113-i also has a C906 RISC-V core, which runs the main controller's firmware on the SPARKX i8's own board [read] | T113-S4 (SPARKX i7): 256 MiB in the package [read]; Hi and V4: 512 MiB in the device tree, unconfirmed [read]; K2, K3: unknown | **not yet** |
| **Allwinner H616** | Sovol SV08; BigTreeTech CB1 (and the Pad 7 built on it) | 64-bit ARMv8-A; static **musl** build, `aarch64-unknown-linux-musl` (`tools/build-aarch64.sh`) | 4 x Cortex-A53, about 1.5 GHz [not checked] | 1 GB (SV08: likely, from a retailer page) [read] | **built and run** on scribbler's emulated CB1 (BTT's CB1 image), in Klipper's place (started by hand, the Klipper service stopped) with Moonraker and Mainsail, driving an emulated Octopus with Klipper v0.14 firmware (the phase-correction work, section 2.3); not yet on a real board; the SV08 not tried |
| **Rockchip RK3328** | QIDI Plus 4 (Makerbase MKS Pi board) | 64-bit ARMv8-A; `aarch64` | 4 x Cortex-A53, about 1.5 GHz [not checked] | not checked | **the aarch64 build should run**; not tried |
| **Rockchip RK3562** | Snapmaker U1 | 64-bit ARMv8-A; `aarch64` | 4 x Cortex-A53 [read], up to 2.0 GHz [not checked] | 1 GiB DDR3L [read] | **the aarch64 build should run**, but the U1's changed MCU commands need a profile first; not tried |
| **Raspberry Pi 3 / 4 / 5** | any Klipper printer | `aarch64` on a 64-bit OS, `armv7` on a 32-bit one | Pi 3: 4 x A53 at 1.2 GHz (3B+ 1.4 GHz); Pi 4: 4 x A72 at 1.5-1.8 GHz; Pi 5: 4 x A76 at 2.4 GHz [vendor] | 1 GB (Pi 3); 1-8 GB (Pi 4); 1-16 GB (Pi 5) [vendor] | **aarch64: built and run** on scribbler's emulated Pi 3 Model B (MainsailOS 3.0.2, 64-bit) as the Klipper service, with Mainsail, an emulated Octopus and a print ([getting-started-pi.md](getting-started-pi.md)); not yet on a real Pi; Pi 4 and 5 not tried; `armv7`: not built |
| **Generic SBCs, x86-64 PCs** | any Klipper printer | `aarch64`, `armv7` or `x86_64` Linux | - | - | **x86-64: built and tested**: it's the desktop build that passed phases 1 and 2; aarch64: the build above; `armv7`: not built |

The 64-bit ARM build (`tools/build-aarch64.sh`, static musl, the same pinned
compiler as the MIPS build) has run on two emulated computers, the CB1 and
the Pi 3B; the 32-bit ARM targets are ordinary Rust targets too, but nobody
has built them yet, so they're marked "not yet". On
the printers that run stock vendor software, whether microklippy can stand
in for Klippy depends on the vendor's changes more than on the chip. The
survey graded each printer, and the summary is in
[modules.md, section 7](architecture/modules.md#7-what-the-survey-found):
the K1 family, the Nebula Pad printers, the Ender-3 V4, the SV08 and the
stock Creator 5 are supportable; the Hi, SPARKX and K2 lines are edge cases;
and the K3 is not supportable for now.

Some rough prices for comparison: a Raspberry Pi 4 with 1 GB is still $35
[vendor]; a used Pi 3B sells for about $20-35 [seen 2026-12]; and Raspberry
Pi raised the prices of its 2 GB and larger boards three times in 2026
[vendor]. The printers' own chips aren't sold on their own.

### 2.2 Measured: the K1C pilot (X2000E)

The K1C pilot ran microklippy in Klippy's place on scribbler's emulated K1C,
running Creality's firmware 1.3.3.46, against stock Klippy on the same
emulated printer.

Before reading the figures, note how they were taken:

- **Emulated, not real hardware.** The X2000E is emulated by QEMU. CPU time
  is the Klipper process's own (user plus system, all threads), in the
  guest's time. The absolute seconds are not a real K1C's; the ratio
  between the two hosts is what carries over.
- **Shared host.** Other emulated printers loaded the host computer, so
  wall times aren't like for like. The CPU figures are each guest's own and
  do compare.
- **Speed tweaks.** Heating was sped up (scribbler's fast heating). This
  changes waiting times, not the steps.
- **No stalls.** There was no "Timer too close" and no retransmission in
  any measured window.

**Self-check and probing [measured]**

Probing uses Creality's strain-gauge probe, through microklippy's
clean-room prtouch, with the controller chips emulated. The shaper rows ran
Creality's `INPUTSHAPER` macro with the chips simulated, on a build with the
accelerometer bug below fixed.

| command | stock Klippy CPU s | microklippy CPU s |
|---|---|---|
| G28 from cold | 14.0 | 4.3 |
| G28 Z | 6.4 | 1.8 |
| PROBE (the first after G28) | 18.9 | 4.5 |
| PROBE_ACCURACY, 10 samples | 22.8 | 4.8 |
| BED_MESH_CALIBRATE, 5 x 5 | 75.4 | 17.5 |
| input shaper calibration (`INPUTSHAPER`), 5 runs each, medians | 205.4 | 82.6 |

- **Probe reaction time.** From the bed board's last result to the stop
  command, the median was 49.4 ms with stock Klippy and 16.3 ms with
  microklippy in G28, and 14.4 ms against 5.4 ms in the mesh.
- **Input shaper calibration.** Both hosts fitted the same shaper (ei,
  52.4 Hz) from the same number of accelerometer samples (about 411,000).
  Both use the vendor's own native PSD helper, which runs as a separate
  process. Each run took 281 s with microklippy against 365 s with stock,
  medians.

**The whole first-start self-check [measured]**

This ran on fresh printers, through Creality's own first-start pages:
heating, fans, input shaping, auto levelling and a 5 x 5 mesh. Both hosts
completed it.

| | stock Klippy CPU s | microklippy CPU s |
|---|---|---|
| whole first-start self-check | 433.4 | 83.9 |

This figure overstates the gap. In that microklippy run, a bug (since fixed)
stopped the accelerometer early, so the shaper fit got about half the
samples. The shaper-only comparison above is the fair one: microklippy used
about 2.5 times less CPU for it.

**Printing [measured]**

| print | stock Klippy CPU s: whole run / printing | microklippy CPU s: whole run / printing |
|---|---|---|
| small plate, started from the screen, on a fresh printer after the self-check | 102.0 / 37.8 | 38.8 / 21.8 |
| disc with 222 arcs, through Moonraker | 39.4 / 29.1 | 16.5 / 12.0 |

- **Same results.** Both hosts printed every file to "complete". The plate
  had the same layers and the same filament use. In the disc print, the
  belts and the extruder took the same steps, or ended at the same net
  position where one host's filter cancelled a forward-back pair.
- **Per step [estimate, derived from measured figures].** Dividing the disc
  print's CPU time while printing by its 2.6 million steps gives about
  4.6 us of CPU per step for microklippy against about 11 us for Klippy.
  That covers all the work, not only stepping: G-code, look-ahead, heaters,
  status and the API.
- **Share of the CPU.** While printing the plate, microklippy used about a
  quarter of one emulated core.
- **Binary.** The static MIPS binary was about 2.2 MB at the boot gate
  **[measured]**. Memory use on the printer hasn't been measured.

### 2.3 Notes per chip

- **X2000E and X2600 (MIPS).**
  - Rust supports 32-bit little-endian MIPS only as a tier 3 target, so the
    build uses a pinned nightly compiler with `-Z build-std`. The target is
    described in `build/mipsel-nan2008-linux-musl.json`, and zig supplies
    musl and the linker (`tools/build-mips.sh`).
  - The program is static musl with NaN-2008 floating point: the K1's
    kernel refuses legacy-NaN programs, and there's no static NaN-2008
    glibc for mipsel to link against. Being static, it doesn't depend on
    the vendor's C library or its Python 3.8.
  - The XBurst2 has a double-precision FPU, so the `f64` planning code runs
    in hardware here.
- **T113 (32-bit ARM).**
  - Two Cortex-A7 cores and 256-512 MiB are the smallest Linux computers
    on this list. They also run the vendor's screen program and services.
  - A static musl build (`armv7-unknown-linux-musleabihf`) would keep
    microklippy independent of each firmware's glibc, as on MIPS.
  - On the Hi, the K2 line and the SPARKX printers, closed vendor modules
    (closed-loop motor control, RS-485 transports, the K2's own planner)
    set the limit, not the chip.
- **H616, RK3328, RK3562 (64-bit ARM).**
  - The build is static musl (`aarch64-unknown-linux-musl`), linked by
    zig, so it doesn't depend on the system's C library. It first ran on
    the emulated CB1 for the phase-correction port, as an ordinary program
    with Moonraker on its socket. That work also added Klipper v0.14's
    firmware messages (the batched `query_analog_in`, the ADXL345's bulk
    sensor protocol), `temperature_host` and the STM32F4's temperature
    calibration, on the branch `phase-correction`.
  - Four A53 cores and 1 GB are plenty for microklippy beside Moonraker
    and the vendor's programs. The SV08 and the stock Creator 5 are near
    mainline; the U1 changes Klipper's MCU commands, so it needs a large
    profile.
- **Raspberry Pi and other SBCs.**
  - Use `aarch64` on a 64-bit OS, and `armv7` on a 32-bit OS on a Pi 2 or
    later. Original Pi and Pi Zero boards are ARMv6, which would need
    `arm-unknown-linux-gnueabihf` (not planned).
  - Mainsail and Fluidd work there through Moonraker, as with Klippy.
  - On a Pi 3B (emulated), `tools/pi/mkl-install.sh` runs microklippy as the
    Klipper service through a systemd drop-in, with the service's own
    arguments; [getting-started-pi.md](getting-started-pi.md) has the steps
    and what a generic printer can use so far.
  - The Zero 2 W has the Pi 3's processor family with 512 MB [vendor];
    nothing has measured microklippy's memory use there yet.

## 3. Klipper Proxy

[Klipper Proxy](roadmap.md#klipper-proxy-queued-after-the-esp32-p4) is
queued after the ESP32-P4 port. It runs your printer's Klipper host
somewhere else while the printer's own board relays its controller chips:

- **The relay.** The printer's Linux board boots a small relay system,
  RAM-only or in a second slot, leaving the stock system untouched.
- **The link.** It passes each chip's serial line and reset lines, byte for
  byte, to any Klipper host (Klipper, Kalico or microklippy on a PC, a Pi or
  an ESP32-P4). It does this over a USB gadget (one serial port per chip,
  plus a network link) or over Ethernet.
- **Split mode.** The printer keeps its screen program running, talking to
  the remote host over that link.

This is how a standalone microklippy could drive a printer whose stock
software needs Linux, and how a slow printer computer could hand its work
to a faster one.

## 4. Which should I pick?

- **You want to replace Klippy on a printer you already own** (K1 family,
  Nebula Pad, and later the T113, SV08, Creator 5 and U1): use the Linux
  build on the printer's own computer. It's the only way to keep the
  vendor's screen and services. On the K1C it used between 1.7 and 4.8
  times less CPU than Klippy, in emulation. Only the K1C (X2000E) build has been tested,
  and only in emulation. Start there, and wait for your printer's pilot if
  it's another model.
- **You build your own printer or run mainline Klipper on a Pi:** for now,
  run the Linux build on the Pi or SBC you have, so that Mainsail and
  Fluidd keep working. The 64-bit ARM build has run on an emulated Pi 3B
  and CB1 ([getting-started-pi.md](getting-started-pi.md)), not yet on real
  hardware, and a generic printer can't use probes or bed meshes yet.
- **You want a printer host with no Linux at all:** the **ESP32-P4** is the
  target. It has the most step-rate headroom by the estimates (shaped
  CoreXY at 500 mm/s), Ethernet, three CAN controllers, high-speed USB and
  16-32 MB PSRAM, on a board for about $19. Expect the light browser UI,
  not Mainsail. The firmware is the next phase; it doesn't exist yet.
- **You want the cheapest option and print at bed-slinger speeds:** the
  **RP2350** (Pico 2 W, $7) should do it, headless, with G-code from an SD
  card or USB and a shorter look-ahead. It's a side target after the P4.
- **The ESP32-S3** costs about the same as a P4 board, has built-in Wi-Fi
  and fits bed slingers and moderate CoreXY speeds, but it has less
  headroom and only full-speed USB. It hasn't been chosen as a target, and
  only its step cost has been measured.
- **A K1 at 600 mm/s with no Linux** is beyond every microcontroller
  measured, except perhaps the P4 at the optimistic end of its estimate.
  Keep it on its own computer, or use Klipper Proxy with a desktop or Pi
  host.

## Sources

Vendor specifications:

- ESP32-P4: Espressif, [ESP32-P4 product page](https://www.espressif.com/en/products/socs/esp32-p4);
  [ESP32-P4 Series Datasheet v0.7](https://documentation.espressif.com/esp32-p4_datasheet_en.pdf)
  (cores, 768 KB L2MEM, 16/32 MB in-package PSRAM, five UARTs, three TWAI,
  USB HS and FS OTG, EMAC);
  [chip revision v3.x user guide](https://documentation.espressif.com/esp32-p4-chip-revision-v3.x_user_guide_en.html)
  and [PCN on retiring v1.3](https://documentation.espressif.com/en/PCN202600801_ESP32-P4_Chip_Revision_v3.2_Upgrade_Chip_Revision_v1.3_Demand_Collection_and_EOL_Plan_Description.html)
  (360 MHz on v1.3, 400 MHz on v3.x).
- ESP32-P4 board: Waveshare, [ESP32-P4-NANO](https://www.waveshare.com/esp32-p4-nano.htm?sku=29026).
- ESP32-S3: Espressif, [ESP32-S3 product page](https://www.espressif.com/en/products/socs/esp32-s3);
  [ESP32-S3 Series Datasheet](https://documentation.espressif.com/esp32-s3_datasheet_en.pdf)
  (single-precision FPU, three UARTs, one TWAI, full-speed USB OTG, in-package
  flash/PSRAM variants).
- RP2350: Raspberry Pi, [RP2350 product page](https://www.raspberrypi.com/products/rp2350/);
  [RP2350 datasheet](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf)
  (double-precision coprocessor, second QSPI chip select for PSRAM);
  [Pico 2 W launch](https://www.raspberrypi.com/news/raspberry-pi-pico-2-w-on-sale-now/) ($7; Pico 2 $5).
- i.MX RT1062: PJRC, [Teensy 4.1](https://www.pjrc.com/store/teensy41.html).
- Raspberry Pi boards: [raspberrypi.com product pages](https://www.raspberrypi.com/products/);
  [2026 price rises](https://www.raspberrypi.com/news/more-memory-driven-price-rises/).

microklippy's own figures: the README ("Phase 2 results", "Cost per step"),
[roadmap.md](roadmap.md), and [modules.md](architecture/modules.md)
(build targets, the K1C pilot, the survey). The printers' chips and memory
sizes come from the survey of stock printers and from scribbler's printer
models.
