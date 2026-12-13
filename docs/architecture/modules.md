# Modules, vendor profiles and the stock software stack

Status, 2026-12-12: partly built. The K1C pilot (`creality-k1`) and the
Ender-3 V3 KE pilot (`creality-nebula`) run those printers in Klippy's place
and passed their gates against stock, and the core follows mainline Klipper
v0.14 for `probe`, `manual_probe`, `bed_mesh` and `bltouch` (3.6). They are
built in the pilot's shape (1.11): one thread, plain functions on the
printer state, modules compiled into `mkl-host`. Still design: the `Object`
trait, the async executor and `ModuleDef` registry (1.2-1.8), the crate split
of section 2 (`mkl-core`, `mkl-modules`, `mkl-profile`, the vendor crates,
`mkl-api`), the other vendors' profiles, and WASM (5). What runs today, by
printer and by config section, is in [compatibility.md](../compatibility.md).

## What this is for

microklippy should be a host for every printer scribbler supports, where that
is feasible, and it should replace the vendor's Klippy **in place**: the
vendor's `printer.cfg`, the vendor's extra modules, the vendor's screen
program, cloud services and Moonraker keep working unchanged, because they
all talk to Klippy's API and Klippy's API is what microklippy offers. It runs
on the printer's own Linux computer (beside Moonraker and the vendor's screen
program, and in crearmbian images) and, where it fits, on an ESP32-P4.

Three decisions shape the design:

- **Modules** are Rust modules compiled in, with an object API that follows
  Klippy's own: config sections, G-code commands, events, status objects, MCU
  commands, webhooks endpoints, timers. A build includes the modules its
  configuration needs. The API leaves room for a WASM plugin layer later.
- **Vendor profiles** cover the vendors' changes to Klippy's core. A profile
  per vendor and firmware switches core behaviours and API extras on; it is
  chosen automatically from the printer's firmware. One core serves mainline
  Klipper and each fork.
- **Closed vendor modules** (compiled or obfuscated) are ported clean-room:
  one job reads and writes a specification in its own words, another writes
  the Rust module from the specification alone, and the result is checked
  against the real module on scribbler's bench.

The survey behind this (which Klipper each stock firmware runs, what the
vendors changed, which modules they add and what their programs ask of
Klippy) is summarised in "What the survey found" below.

## 1. The object model

Klippy is a set of *printer objects* wired together at start-up. microklippy
keeps that shape, because vendor modules are written against it and the
behaviour the screen programs see (start-up order, error texts, status
fields) falls out of it.

### 1.1 Start-up, as Klippy does it

Klippy (`klippy.py`, `configfile.py`) reads `printer.cfg`, then:

1. loads the core objects (`webhooks`, `gcode`, `gcode_move`, `pins`, `mcu`s,
   `toolhead` with its kinematics, `heaters` on demand, ...);
2. for every config section, loads the module named by its first word:
   `[heater_bed]` loads `extras/heater_bed`, `[gcode_macro CLEAN]` calls
   `extras/gcode_macro`'s prefix loader with the section `gcode_macro CLEAN`.
   A module may `load_object` another (a probe loads `homing`), which loads it
   once, by name;
3. checks that every option of every section was read (unread options are an
   error) and that nothing in the SAVE_CONFIG block conflicts;
4. sends `klippy:mcu_identify` (each MCU connects and reads its data
   dictionary), then `klippy:connect` (each MCU builds and sends its
   configuration, other objects finish their set-up), then `klippy:ready`.

microklippy does the same, in the same order. The order matters: OIDs are
handed out in load order, and the configuration CRC the MCU reports depends on
the exact command order, which phase 1 already reproduces.

### 1.2 The registry

```rust
/// A printer object: one per loaded section (or core object).
pub trait Object: 'static {
    /// What other objects may ask of it: interfaces it provides.
    fn provide<'a>(&'a self, req: &mut Provide<'a>) {}
    /// Status for the API (objects/query and objects/subscribe); None if the
    /// object has no status (Klippy: no get_status method).
    fn status(&self, eventtime: Ticks, want: &FieldSet) -> Option<Status> { None }
}

pub struct Printer { /* registry, events, gcode, webhooks, reactor, mcus */ }
impl Printer {
    pub fn add_object(&self, name: &str, obj: Rc<dyn Object>);
    pub fn lookup_object(&self, name: &str) -> Option<ObjRef>;
    pub fn lookup_objects(&self, prefix: &str) -> Vec<(String, ObjRef)>;
    pub async fn load_object(&self, section: &str) -> Result<ObjRef, ConfigError>;
}
```

Klippy hands out Python objects and callers use whatever methods they find.
In Rust, callers ask an object for an *interface*: `obj.get::<dyn Heater>()`,
`obj.get::<dyn ProbeEndstop>()`, `obj.get::<dyn Toolhead>()`. `provide` fills
in the interfaces an object implements (the shape of the standard library's
provider API). The core defines the interfaces Klippy's own modules call on
each other, named after Klippy's methods:

| interface | Klippy methods it mirrors | provided by |
|---|---|---|
| `Toolhead` | `get_position`, `set_position`, `manual_move`, `move`, `dwell`, `wait_moves`, `get_last_move_time`, `register_lookahead_callback`, `get_kinematics`, `flush_step_generation` | toolhead |
| `Kinematics` | `get_steppers`, `calc_position`, `set_position`, `home`, `check_move`, `get_status` | kinematics |
| `Rail` / `Stepper` | `get_steppers`, `get_endstops`, `get_commanded_position`, `mcu_to_commanded_position`, `get_step_dist`, `setup_itersolve`, `set_trapq` | stepper |
| `Endstop` | `add_stepper`, `get_steppers`, `home_start`, `home_wait`, `query_endstop` | mcu endstop, probe wrappers |
| `ProbeEndstop` | `Endstop` plus `multi_probe_begin/end`, `probe_prepare`, `probe_finish`, `get_position_endstop` | probe, prtouch, ... |
| `Heater` | `set_temp`, `get_temp`, `check_busy`, `get_max_power`, `alter_target`, `get_status` | heaters |
| `Fan`, `OutputPin`, `Led` | `set_speed`, `set_pin`, `set_color` | fans, pins, leds |
| `GcodeMoveState` | `get_status`, `reset_last_position`, `set_move_transform` | gcode_move |
| `MoveTransform` | `get_position`, `move` | bed_mesh, skew, vendor transforms |
| `Homing` | `HomingMove`, `Homing` state, `probing_move` | homing |
| `SdCard` | `is_active`, `do_pause`, `do_resume`, `get_file_position`, `set_file_position` | virtual_sdcard |

A vendor module that calls a method Klippy objects do not have (a vendor's
own interface between two of its modules) defines its own trait in its crate.

**Concurrency.** All printer objects live on the planning core, on one
thread: `Rc`, and `RefCell` inside each object. A borrow is never held across
an `.await` (Clippy's `await_holding_refcell_ref` is denied), which is the
Rust form of Klippy's rule that state may change whenever a greenlet pauses.

### 1.3 Modules and how a section finds its module

```rust
pub struct ModuleDef {
    /// "heater_bed"; for prefix modules "gcode_macro" (matches "gcode_macro NAME").
    pub name: &'static str,
    pub prefix: bool,
    pub load: fn(&mut LoadCx, &Section) -> LoadFuture,   // Klippy's load_config / load_config_prefix
    /// MCU commands the module needs, checked against each MCU's dictionary at identify.
    pub mcu_commands: &'static [&'static str],
}
```

A build is a list of `ModuleDef`s (`&'static [ModuleDef]`, put together by the
binary crate from the module crates' features: no global constructors, so it
works without `std`). A section whose module the build lacks is an error that
names the module and the feature that brings it in ("[prtouch_v2] needs the
module prtouch_v2: build with --features creality/prtouch_v2"). The tool
`mkl-select printer.cfg` reads a config and prints the features it needs.

`LoadCx` gives a loading module what Klippy's `config` object gives: typed
option getters with Klippy's defaults, limits and *error texts* (`getfloat`,
`getint`, `getboolean`, `getchoice`, `getlist`, `getfloatlist`, `getsection`,
`get_prefix_sections`), access to the `Printer`, and the active vendor profile.
Unread options are reported exactly as Klippy reports them.

### 1.4 Events

Klippy's `register_event_handler(name, cb)` / `send_event(name, *args)`.
Handlers may block (they run in a greenlet), and `send_event` returns each
handler's result.

```rust
printer.on(Event::Ready, |p| async move { ... });          // core events, typed
printer.on_named("prtouch:probe_done", |p, args: &Value| async move { ... }); // module events
let results: Vec<Value> = printer.send_event(Event::HomingMoveBegin(hmove)).await;
```

The core events are an enum with typed payloads: `klippy:mcu_identify`,
`klippy:connect`, `klippy:ready`, `klippy:shutdown`, `klippy:disconnect`,
`klippy:firmware_restart`, `homing:home_rails_begin/end`,
`homing:homing_move_begin/end`, `toolhead:set_position`,
`toolhead:sync_print_time`, `toolhead:manual_move`, `gcode:request_restart`,
`idle_timeout:printing/ready/idle`, `stepper_enable:motor_off`,
`extruder:activate_extruder`, `virtual_sdcard:reset_file`,
`print_stats:*`. Vendor events are strings with a `Value` payload, so a
vendor module can send an event that another vendor module (or a later WASM
plugin) listens for without the core knowing it.

### 1.5 G-code commands

```rust
gcode.register_command("PRTOUCH_PROBE_ZOFFSET", handler, Ready::Required, "help text");
gcode.register_mux_command("SET_HEATER_TEMPERATURE", "HEATER", "extruder", handler, "help");
gcode.register_output_handler(cb);   // like Klippy's, for gcode/subscribe_output
```

Handlers are `async fn(&mut GcodeCommand) -> Result<(), CommandError>`.
`GcodeCommand` is Klippy's `GCodeCommand`: `get`, `get_int`, `get_float` with
`minval`/`maxval`/`above`/`below`, `get_command_parameters`, `get_raw_command_parameters`,
`respond_info`, `respond_raw`, `ack`. Parsing (numbers, `*` checksums, `N`
line numbers, `M117`-style raw text, the extended `NAME KEY=VALUE` form) and
**every error message** are Klippy's, word for word: screen programs match
them. Commands run one at a time under the G-code mutex, as in Klippy;
`run_script_from_command` and `run_script` behave the same (a script from a
command runs inline, a script from the API waits for the mutex).

A vendor profile may change a core command (see 3.3): the profile picks the
handler, the command stays registered by the core.

### 1.6 Status objects

`Object::status(eventtime, want)` returns the fields Klippy's `get_status`
returns, as a small value tree (`Value`: null, bool, int, float, string,
list, map). `want` is the set of fields a client asked for, so an object may
skip work nobody reads (Klippy computes everything; the result is the same).

The API layer implements `objects/list`, `objects/query` and
`objects/subscribe` exactly as Klippy's `webhooks.py` does: a subscription is
polled every 250 ms and only changed fields are sent. Float formatting in the
JSON follows Python's `repr` (shortest round-trip), so clients that compare
strings see the same text.

### 1.7 Webhooks endpoints

```rust
webhooks.register_endpoint("info", handler);
webhooks.register_mux_endpoint("pause_resume/pause", "...", "...", handler);
```

Handlers are `async fn(&mut WebRequest) -> Result<Value, WebError>`, with
Klippy's `get_str`/`get_int`/`get_float`/`get_dict`, `send`,
`get_client_connection` and the error shape Moonraker expects. The server
side is Klippy's: a Unix socket (`-a PATH`), JSON messages ended by `0x03`,
`id`/`method`/`params`, `response_template` for subscriptions,
`register_remote_method` so a client can offer methods that macros call with
`action_call_remote_method`. The core registers what Klippy's core does
(`info`, `emergency_stop`, `register_remote_method`, `list_endpoints`,
`gcode/help`, `gcode/script`, `gcode/restart`, `gcode/firmware_restart`,
`gcode/subscribe_output`, `objects/list`, `objects/query`,
`objects/subscribe`); modules register theirs (`query_endstops/status`,
`pause_resume/*`, `motion_report/dump_*`, ...). A profile adds the vendor's
extras (3.3).

On the ESP32-P4 the same endpoints are served over a socket on the network
and, later, behind a small Moonraker-compatible front (phase 4 of the plan).

### 1.8 The reactor: timers, pauses, completions

Klippy's reactor runs greenlets: any handler may `pause()` and every timer
keeps running meanwhile. Rust's `async` is the same thing made explicit, so
the planning core runs a **single-threaded executor** with a timer queue:

```rust
let t = reactor.register_timer(|now| async move { ...; Some(now + PERIOD) }, first_wake);
reactor.update_timer(t, when);
reactor.pause_until(when).await;           // reactor.pause
let c = reactor.completion(); c.complete(v); let v = c.wait(timeout).await;
reactor.register_callback(cb);             // run soon, from any context
```

Time is microklippy's `Ticks` (u64 nanoseconds of the host clock) and
`PrintTime` (u64 ticks of print time) from `mkl-time`; modules convert to
seconds only where Klippy shows seconds to the user. The executor is ours
(a few hundred lines, `no_std` + `alloc`): it runs on the planning thread on
Linux and as the planning task on the P4. No `tokio` in the core.

### 1.9 MCU commands and responses

Every `[mcu NAME]` is an `McuHandle` with Klippy's MCU object API:

```rust
let oid = mcu.create_oid();
mcu.register_config_callback(|cx| async move { cx.add_config_cmd("config_hx711s oid=%d ...") });
mcu.add_config_cmd(cmd, ConfigPhase::Init /* or Config, OnRestart */);
let cq = mcu.alloc_command_queue();
let cmd = mcu.lookup_command("hx711s_start oid=%c ...", Some(cq))?;   // fails at identify if missing
cmd.send(&[oid, ...], min_clock, req_clock);
let q = mcu.lookup_query_command("query_x oid=%c", "x_state oid=%c v=%i", Some(oid))?;
let reply = q.send(&[oid]).await?;
mcu.register_response("hx711s_data", Some(oid), handler);    // runs on the planning core
mcu.seconds_to_clock(s); mcu.print_time_to_clock(pt); mcu.estimated_print_time(eventtime);
mcu.get_constant("ADC_MAX")?;
```

The board lines belong to the motion core (phase 1): commands go to it on its
input queue, with the queue, `min_clock` and `req_clock` Klippy would give
them, and responses come back on the answer queue, routed by name and OID to
the handler that registered them. Only two kinds of handlers run *in* the
motion core, because they cannot wait for the planning core: the trigger
dispatch of homing (`trsync_state`), already there, and step generation. A
module that needs a fast reaction to a board's message (a probe that stops
the steppers on a load-cell threshold) does it the way Klippy does: the MCU
reports through a `trsync`, and the motion core dispatches it.

Pins go through `pins.setup_pin(kind, params)` exactly as in Klippy
(`endstop`, `digital_out`, `pwm`, `adc`), with `[board_pins]` aliases and
`duplicate_pin_override`.

At identify, every command a loaded module declared (`ModuleDef::mcu_commands`
plus each `lookup_command`) is checked against that MCU's data dictionary,
and a missing one stops start-up with Klippy's own message. This is how a
vendor module that needs vendor MCU firmware fails cleanly on a board that
lacks it.

### 1.10 What stays outside modules

- The motion core (board lines, clock sync, trapezoid queue, itersolve,
  step compression, trsync dispatch): phase 1 and 2 crates, not modules.
  Kinematics are modules on the planning side (config, limits, homing) with a
  `no_std` step-solver half that runs in the motion core.
- `configfile` (reading, includes, SAVE_CONFIG writing byte-compatible with
  Klippy, so the file a vendor self-check saves looks the same), the G-code
  parser, webhooks transport, the reactor.

### 1.11 The pilot's shape (owner, 2026-12-11)

The K1C pilot does not build the async executor and the `Object` trait yet.
Its planning core keeps Klippy's own model: one thread, a re-entrant event
pump, and plain functions on the printer state (`fn(&mut Printer, ...)`).
A handler that waits (M109, M400, a query to a board) calls `pause()`, which
keeps handling board messages, API requests and timers, as Klippy's reactor
runs other greenlets while one pauses. Rust's borrow rules then forbid
holding a reference into the printer's state across the wait, which is
Klippy's rule that state may change whenever a greenlet pauses. G-code
scripts from the API and from timers wait in a queue for the G-code mutex.

Why: it is the shortest way to a stock printer that behaves as Klippy does,
and every vendor module ported now is written in the same style as the
Python it comes from. The async executor and the `Object` trait come with
the ESP32-P4 port, where the planning core becomes a task; the modules then
move to them.

## 2. Crates

| crate | what | no_std |
|---|---|---|
| `mkl-proto`, `mkl-time`, `mkl-link`, `mkl-motion`, `mkl-config` | phase 1 and 2: protocol, time, board lines, motion core, printer.cfg | yes (alloc) |
| `mkl-core` | `Printer`, registry, `Object`/`ModuleDef`, events, G-code dispatcher and parser, `Value`/status, webhooks routing (transport-free), the reactor executor, `McuHandle`, pins, configfile access with Klippy's getters and errors | yes (alloc) |
| `mkl-modules` | ports of Klippy's core objects and upstream `extras/` (toolhead, kinematics' planning half, homing, heaters, fans, probe, bed_mesh, gcode_macro, virtual_sdcard, print_stats, idle_timeout, pause_resume, ...), one Cargo feature per module | yes (alloc), except file-backed ones behind a `fs` trait |
| `mkl-jinja` | the template engine `gcode_macro` needs (Jinja2 as Klipper uses it, with Python's string and number methods); a thin layer over an existing Rust Jinja engine if it fits `no_std`, our own subset otherwise | yes (alloc) |
| `mkl-profile` | `Profile` (what a vendor profile can switch, 3.2), detection (3.1), the mainline profile | yes |
| `mkl-vendor-creality`, `mkl-vendor-sovol`, `mkl-vendor-snapmaker`, `mkl-vendor-flashforge` | each vendor's profiles and modules, one feature per module | yes (alloc), unless a module needs files |
| `mkl-api` | the Klippy API server: Unix socket on Linux, TCP on the P4; later the Moonraker-compatible front for the P4 | std / no_std halves |
| `mkl-host` | the Linux program: threads for the two cores, serial and CAN lines, files, the `klippy.py`-compatible command line | std |
| `mkl-esp32p4` | later: the P4 firmware (two tasks, UART/USB/CAN lines, flash file system) | no_std |

Rules:

- `mkl-core` and module crates never touch `std`: files (`virtual_sdcard`,
  `save_variables`, SAVE_CONFIG, vendor state files) go through a small `Fs`
  trait the host supplies; on the P4 it maps to its flash file system.
- Module code may use `f64`. Klippy computes in double precision, and the
  numbers users see (probe results, mesh values, Z offsets written to
  `printer.cfg`) must match. On the P4 that is software floating point on the
  planning core, which is fine for code that runs a few times per command;
  anything per-step stays in the motion core's integer/f32 paths.
- Targets for the Linux program: `armv7-unknown-linux-gnueabihf` (the
  Allwinner T113 printers, Sovol's H616 as `aarch64`) is an ordinary Rust
  target; the Ingenic X2000E printers (the K1 family, the Nebula Pad, the
  Creator 5) are 32-bit little-endian MIPS, which Rust supports only as a
  tier 3 target (`mipsel-unknown-linux-gnu`/`-musl`): built with a pinned
  nightly and `-Z build-std`, statically linked, so it does not depend on the
  vendor's C library. In practice the target is musl, not glibc, with hard
  float (FP-XX) and the NaN-2008 encoding: the K1's kernel refuses
  legacy-NaN programs, Ingenic's system is built for NaN-2008, and there is
  no static NaN-2008 glibc for mipsel to link against. zig supplies musl and
  the linker; the target is a target description file
  (`build/mipsel-nan2008-linux-musl.json`), see `tools/build-mips.sh`.
- A module that needs heavy maths off the planning core (resonance analysis,
  long least-squares fits) gets a `Worker` handle: a thread on Linux, a
  low-priority task on the P4 (where it may simply be left out of the build).

## 3. Vendor profiles

The survey found every vendor changes Klippy's core as well as adding
modules: Creality changes toolhead, gcode, mcu, homing, heaters, webhooks
and more on every firmware line. Core changes cannot be modules, because they
change what core objects do. A **profile** is the switchboard for them.

### 3.1 How a profile is chosen

In this order, the first that answers wins:

1. `--profile ID` on the command line (for tests and for the bench).
2. The profile file microklippy's installer writes into microklippy's own
   state folder when it replaces the vendor's Klippy. The installer
   fingerprints the Klippy it replaces: the hashes of its `klippy/` files
   (the same method as the survey's base finder: which upstream commit it
   came from, which files differ, which vendor files are present, which
   compiled modules and their sizes) and the firmware's version file. The
   fingerprint maps to a profile ID through a table in `mkl-profile`.
3. At every start, the firmware's version file is read again (an OTA update
   may have changed the firmware under microklippy). If it moved to a version
   no profile knows, microklippy uses the nearest older profile of the same
   line and says so in its log and in `info`'s `state_message`.
4. With no installer record (a crearmbian image, a desktop bench):
   fingerprints of `printer.cfg` (vendor sections such as `[prtouch_v2]`,
   `[box]`, `[motor_control]`) and of the MCUs' data dictionaries (vendor
   commands, version strings) pick the vendor line.
5. Otherwise the mainline profile.

`printer.cfg` is never changed to choose a profile.

### 3.2 What a profile can switch

```rust
pub struct Profile {
    pub id: &'static str,                 // "creality-k1/1.3.3"
    pub base: KlipperBase,                // upstream commit the vendor forked from
    pub behaviour: Behaviour,             // core switches, below
    pub endpoints: &'static [EndpointDef],// extra webhooks endpoints
    pub status_extras: &'static [StatusExtra], // extra fields on core status objects
    pub commands: &'static [CommandOverride],  // core G-code commands added or changed
    pub defaults: &'static [OptionDefault],    // config defaults that differ from mainline
    pub messages: &'static [MessageOverride],  // texts and error codes the vendor's programs match
    pub info: InfoOverride,               // `info` fields (software_version, app, ...)
    pub paths: Paths,                     // log, socket, gcode and state file locations
}
```

- **Base behaviour.** Klippy itself changed between v0.10 and v0.14 in ways
  clients see (status fields, option names, error texts, homing details). The
  profile's `base` picks which version's behaviour the core shows; the core
  implements the current mainline and keeps switches for the differences
  vendors' bases need. The survey's bases span v0.11 to v0.13, plus Kalico.
- **Core switches** (`Behaviour`): flags and small enums for each vendor
  change to a core object that the survey found, each named after what it
  does (examples from the survey: "G28 hands Z homing to the probe object"
  on Creality, "out-of-range step sequences are folded back instead of
  failing" on the Nebula Pad, "the multi-MCU trsync timeout is four times
  mainline's" on the Creator 5). A switch's code lives in
  the core object it changes, guarded by the flag, with a comment naming the
  profile(s) that set it. A vendor change too big for a flag (a different
  `virtual_sdcard`) becomes a vendor module that *replaces* the core one for
  that profile: the profile lists which core modules it replaces.
- **API extras:** endpoints, status fields on core objects, `info` fields,
  G-code commands the vendor added to core objects.
- **Defaults and texts:** config defaults, messages and error codes.

### 3.3 The first profile: `creality-k1`

For the K1, K1C, K1 Max and K1 SE on firmware 1.3.x (pristine reference:
1.3.3.46). The survey found the same patch set, nearly file for file, on the
Nebula Pad printers (KE, CR-10 SE, Ender-3 V3 SE kit) and, on Python 3.9, on
the Hi, Ender-3 V4 and SPARKX i7: `creality-k1` is the first of a
`creality-v011` family of profiles that share most switches.

- **Identity:** `/etc/ota_info` (`ota_board_name=CR4CU220812S11`,
  `ota_version=1.3.x`), the model from the vendor's start script's choice of
  config folder, `[prtouch_v2]` in `printer.cfg`, Creality MCU builds in the
  dictionaries.
- **Base:** upstream v0.11.0-41 (December 2022). Core behaviour as of that
  commit wherever a client can see the difference.
- **Errors as JSON:** almost every error text becomes
  `{"code":"keyNNN","msg":"...","values":[...]}`, including `state_message`
  after config errors and shutdowns (Klippy's restart hint appended). The
  screen shows the key; master-server parses the object. The profile holds the
  key table (from Creality's GPL Python: it is open code) and the core's error
  sites report a key, not a text, so the mainline profile renders the
  upstream text and this one the JSON.
- **Homing hand-over:** with a `[prtouch_v2]` section, `G28` homes X and Y one
  at a time and hands Z to the probe object's own Z homing; probing hands each
  point to the probe's own routine and travels between mesh points through
  it (no lift). `STEPPER_Z_SENEORLESS` (the vendor's spelling) and the
  corexy sensorless-Z helper.
- **Heaters:** the watermark control variant for 20-120 C bed targets, PID
  settle limits widened, the bed target capped below `max_temp`, heaters off
  before a verify_heater shutdown, `breakheater` endpoint, status fields
  `extruder_temperature_wait` / `bed_temperature_wait`.
- **configfile:** `CXSAVE_CONFIG` (writes the SAVE_CONFIG block without a
  restart); live re-creation of a module (`input_shaper` after calibration).
- **toolhead / gcode_move:** `square_corner_max_velocity`; `SET_POSITION`;
  the power-loss restore of G-code state; status adds `absolute_coord`,
  `absolute_extrude`; 1.3.3.46's Qmode acceleration cap.
- **Replaced core modules:** `virtual_sdcard` (layer counting, first-layer
  pause, power-loss state, print history, timelapse hook, metadata),
  `print_stats`, `pause_resume` (with `cancel_continue_print`,
  `check_continue_print_state`, `set_print_first_layer`,
  `getBootLoaderVersion`), `bed_mesh` (save/restore/enable/disable/output;
  1.3.3.46 `get_mesh`/`update_mesh`), the resonance path (`adxl345`,
  `shaper_calibrate` through the vendor's native PSD helper, endpoint
  `getAdxl345Status`, `UPDATE_INPUT_SHAPER`).
- **Endpoints:** `breakheater`, `pause_resume/*`, `getBootLoaderVersion`,
  `getAdxl345Status`, `get_cx_fan_status`; 1.3.3.46: `shakehands`,
  `get_mesh`, `update_mesh`.
- **Status extras** master-server reads: `virtual_sdcard.layer`,
  `layer_count`, `first_layer_stop`, `run_dis`; `print_stats.power_loss`,
  `z_pos`; `fan_feedback.fan0_speed`/`fan1_speed`; the heaters' wait flags.
- **File contract** with master-server, in
  `/usr/data/creality/userdata/config/`: `z_pos.json` (written from the move
  path when Z moves more than 5 mm), `temperature_info.json`,
  `print_file_name.json`, `gcode_layer.json`, `print_history.json`,
  `exclude_object_info.json`, `pipe.json` (event reports); it reads
  `user_print_refer.json`. These are `Fs` writes from the planning core, never
  from the motion core.
- **Paths and start-up:** socket `/tmp/klippy_uds`, log
  `/usr/data/printer_data/logs/klippy.log`, the host MCU at
  `/tmp/klipper_host_mcu`; `nice` levels as the vendor sets them.
- **Texts master-server parses** from G-code output ("// probe at",
  "PID parameters:", "Probing mesh point", "Done printing file", ...): these
  are upstream texts, kept word for word in every profile anyway.

One switch changes what is sent to the MCUs: the K1's Klippy has an older
`MCU_trsync.start()` (reports every 0.4 of the timeout from the start clock,
no per-MCU report offset, extended after 0.8 of that; `report_ticks`
12000000 on the K1C's main board where current Klipper sends 9000000),
found in gate 2's capture. Otherwise the K1's MCU-side changes are logging
and priorities only. (Not so for every Creality line:
the Nebula firmware folds out-of-range step sequences back instead of
stopping, and the SPARKX i7 filters steps and throttles on a new MCU query;
those become switches in their own profiles.)

### 3.4 Differences from stock (`creality-k1`, the K1C pilot)

Every place where microklippy on the K1C deliberately does not do what
Creality's Klippy does, so that comparisons with stock stay explainable.
Unintended differences are bugs and are not listed here.

prtouch (decided by the owner, 2026-12-11; prtouch is ported clean-room, from
a specification of the compiled module and the bench, never from Creality's
published source):

| what | stock | microklippy | why |
|---|---|---|---|
| `SAFE_DOWN_Z` | crashes every time (an internal error, Klippy shuts down) | does what the command is for, per the specification; a G-code error where the specification cannot say; never a shutdown | stock bug |
| a mesh after earlier probes without a G28 | crashes at its 25th probe: the count of probes runs from the last G28, not from the mesh's start | the mesh's points are counted from its own `BED_MESH_CALIBRATE` | stock bug; the screen homes first, so its flows are unchanged |
| a probe that never triggers | G28 Z retries for ever, silently, each try driving Z 306 mm down | untriggered tries count against `tri_try_max_times`; then the module's "no trigger" error (key533) | stock bug, a safety matter on a real printer |
| a lost bed board during a probe | `PROBE` never returns, even after the shutdown | the wait ends at the shutdown with "Probing failed due to printer shutdown" (key5) | stock bug |
| `TEST_SWAP` (debug) | asks the main board's object 0 instead of 4 (works because the board answers anyway) | asks object 4 | stock slip; that one field differs in captures |
| `START_STEP_PRTOUCH` (debug) | moves Z on the board without telling Klipper | the same move, then Z is marked unhomed | stock bug: Klipper's Z was wrong afterwards |
| `SAFE_MOVE_Z` | sends only its stop commands, moves nothing | the same (a no-op), kept on purpose; also with `STA=1` and non-zero `DIS`, `SPD` and `RDO`, where stock would start a pressure-armed move (never seen on the bench) | as stock |
| `SAFE_DOWN_Z`, in detail | — | a guarded down move of `DOWN_DIS` (5 mm) at the probing speed with the gauges armed, so it stops on contact, then `UP_DIS` (0) up, both on the board; Z is then unhomed | the specification knows only the parameters and the speed |
| the pressure side's stop after a touch | sent and not waited for (Python's pace leaves 0.1-0.3 s before the next command) | acknowledged by the bed board before anything else is sent; a board-driven lift that still ends short is completed once | microklippy's next command follows within milliseconds and overtook the stop (a lift ended at once, Z lost) |
| a board-driven move right after host Z moves | starts once `wait_moves()` sees the estimated board clock past the last move; Python's pace adds 0.1-0.3 s | starts once the board itself reports a clock past the last queued Z step (`get_clock`, when the lease is taken) | the estimate runs ahead of the board when its time is slowed; a host step run after the board's start set the shared dir pin back, and the board's move went the wrong way (mesh probes and G28 Z ran away from the bed, key533) |
| a G28 Z ended by a shutdown | "Homing failed due to printer shutdown" (key4) only for X/Y moves | the same for prtouch's Z homing | follows from the B4 fix |

Elsewhere:

| what | stock | microklippy | why |
|---|---|---|---|
| a print started after `PRINT_PREPARED`, before any `CX_ROUGH_G28` since the start (`START_PRINT` then skips its preparation) | `CX_PRINT_DRAW_ONE_LINE` formats the print temperatures that only `CX_ROUGH_G28` sets, gets `None`: an internal error (key60) and a shutdown; `CX_NOZZLE_CLEAR` by hand fails the same way | both use `custom_macro`'s `default_extruder_temp` and `default_bed_temp` until a `CX_ROUGH_G28` sets the print's own; the print goes on | stock bug (decided by the owner, 2026-12-11) |
| resuming after a power cut (`CX_RESTORE_GCODE_STATE`; the KE's has the same steps) | after `G28 X Y` lifts Z 3 mm and the default mesh is loaded, the raw Z is set to the saved G-code Z plus the lifts, without the mesh; the move back down goes through the mesh, so its correction is counted twice and the print goes on higher by the mesh's height there (lower where the mesh is negative): +0.061 mm on a K1C whose mesh averages 0.070 | the raw Z set includes the mesh's correction at the saved X/Y and the layer's Z (with its fade), so the print goes on at the layer's height | stock bug (decided by the owner, 2026-12-12). The saved place is where the file had been read to, not where the head stopped; the mesh's difference between the two (0.002 mm on that K1C) is left |
| sections not ported yet | loaded | skipped with a log line, only with `--allow-unported` (the pilot) | the pilot's stages |
| writing klippy.log | Klippy's queue logger writes from a thread | the same: a writer thread, lines batched | /usr/data is mounted `sync`; written inline, each line waited for the flash |
| the G-code file's metadata (layer count, history) | `virtual_sdcard` runs Creality's `metadata.py` with the firmware's Python and blocks Klippy until it ends | the same program, run on a thread; the boards and the API are served while it runs | a Rust reader is still to come (the P4 has no Python) |
| the file being printed | a reactor timer that pauses between lines while another script waits for the G-code mutex | the main loop runs the file between waiting scripts; the same order | the pilot's single-threaded planning core (1.11) |
| `time.sleep()` in `virtual_sdcard` (timelapse moves, the end of a print) | blocks the whole of Klippy for that long | a pause of the same length that keeps serving the boards and the API | |
| JSON files of the file contract (`print_file_name.json`, `pipe.json` ...) | keys in Python's insertion order | keys sorted | the values and their types are the same; master-server reads them as JSON |
| shaper calibration's PSD | `shaper_calibrate` runs `/usr/bin/calc_psd` in a child process (shared memory `psm_*`) | the same helper, the same protocol, from a low-priority thread; Rust's own PSD only where the helper is missing, and for `low_mem: False` / `MEASURE_AXES_NOISE` (numpy on stock) | |
| `psm_samples` after a calibration | may be left in `/dev/shm` | deleted; its size always fits every sample (stock's can be 4 bytes short and lose the last sample) | |
| the calibration's child-process messages ("current nice", "process id") | printed by the child, never reach a client | not sent | |

### 3.5 Differences from stock (`creality-nebula`, the Ender-3 V3 KE pilot)

The Nebula Pad line (firmware 1.1.0.x; the KE on 1.1.0.12) runs the K1's
patch set with its own differences, which the `creality-nebula` profile
switches: no prtouch hand-over in homing and probing (the CR-Touch homes Z
and probes the mesh), the KE's `custom_macro`, layer keys and heater
corrections. The rows below are the deliberate differences from Creality's
Klippy on the KE; the K1 rows above that are not about prtouch apply too.

prtouch_v2 (the nozzle strain gauge) and z_compensate (the automatic Z
offset and nozzle clean), ported clean-room from a specification of the
compiled modules and the bench (decided by the owner, 2026-12-12). Every
error of theirs still shuts Klipper down, as on stock: Creality's screen
expects that flow.

| what | stock | microklippy | why |
|---|---|---|---|
| a gauge that never triggers | each touch travels `g29_down_min_z` (25 mm) whatever the height, waits out 35 s, then key523 | a touch goes no lower than `[stepper_z] position_min` (-5 on the KE); then the same key523 | stock bug (K5): a 20 mm and deeper dive into the bed on a real printer |
| the safety lift before an error | waits for step records the buffer already holds and stops at once: no lift; with empty buffers it lifts for 20 s and Klipper is told the old height | lifts `g29_down_min_z` (no higher than `position_max`, only with Z homed) and waits for the move's end; Klipper is told the new height | stock bug (K4, Z5) |
| a failed nozzle clean or Z-offset calibration | leaves the bed mesh off (and the clean's speed limits lowered) | both put back before the error | stock bug (Z1) |
| the error text | "Shutdown due to " added again on each error of the same kind in one Klippy process | added once | stock bug (K2) |
| Z-offset calibration points | four built, the first two probed | all four probed; the offset is their mean less `tri_expand_mm` | stock bug (Z2) |
| key401 | shared by CAL_DATA_ERROR and Z_OFFSET_CALIBRATION | kept: CAL_DATA_ERROR is never raised, so key401 always means a bad Z offset; the screen shows any code as "key:N" | as stock (owner: distinct codes only if needed) |
| `TEST_PRTH` ("For Debug Cmd") | key529 and a shutdown, after up to 20 s of Z moving up unseen | a line saying it has no function here | stock bug (K3) |
| `SAFE_MOVE_Z STA=1` | an internal error (key60) and a shutdown | stock's steps up to that point, then a plain G-code error | stock bug (K6); what stock meant next is not known |
| `CHECK_BED_MESH` | always key533 and a shutdown: it also compares a `[prtouch default] version` the KE never writes | passes when the four corners agree with the mesh; key533 and a shutdown only when they do not | stock bug (K7) |
| `START_STEP_PRTOUCH`, `SAFE_DOWN_Z` | move Z on the board without telling Klipper | the same moves, then Z is unhomed | stock bug (K9), as the K1's B6 |
| `manual_get_pres` (re-reading lost pressure records) | sent to the step object | sent to the pressure object | stock slip (K11), as the K1's B5 |
| waiting for a touch that ran out of travel | until the timeout | ends when the step side reports its travel done | follows from the floor above |
| the lift after a touch | the touch's travel in steps is turned into millimetres and back, truncated: a travel of 969 steps (4.845 mm) lifts 968, and the group ends a step below its start without Klipper knowing | lifts the travel in steps, and logs it when the two differ | stock slip; seen on a new KE, whose touches start lower (z_offset 0), where it stopped the first self-check |

Elsewhere:

| what | stock | microklippy | why |
|---|---|---|---|
| BLTouch / CR-Touch | Creality's copy of bltouch.py (2021) | mainline's (v0.14) with Creality's four differences as switches: z_offset ≥ 0, a failed sensor wait is an error, the deploy check (key194) on every move on the sensor, JSON texts | the core follows mainline (owner, 2026-12-11) |

### 3.6 Core modules on mainline v0.14

The core follows mainline Klipper v0.14, with each vendor's differences as
profile switches in the module they change (3.2). Done that way so far:

- `probe` and `manual_probe` (probe sessions, `ProbeResult`, `[probe]`,
  homing Z by probing on the mainline profile); the Creality profiles keep
  Klipper v0.11's texts, figures, status and Z homing, and Creality's own
  changes, as listed at the top of `probe.rs`;
- `bed_mesh` (its probe manager, zero reference, adaptive meshes, the
  `bed_mesh/dump_mesh` endpoint); the Creality profiles keep v0.11's default
  profile at connect, `profile_name`, `relative_reference_index`,
  `BED_MESH_CALIBRATE` parameters and arithmetic, and Creality's commands
  and endpoints, as listed at the top of `bed_mesh.rs`;
- `bltouch` (Creality's four differences as switches);
- `safe_z_home` (mainline only: no Creality printer has one);
- the homing trigger's reason numbers (`trsync_start`, `trsync_trigger`):
  Klipper v0.13 renumbered them; the Creality profiles keep v0.11's;
- `temperature_mcu` (v0.14's chip table and refusal, the user's own
  calibration points; Creality's figures on the Creality profiles). One
  deliberate addition: Kalico's figures for the chips its builds name
  `gd32e230x8`, `gd32f303xe` and `gd32f303xb`, which v0.14 would refuse, so
  that Kalico boards (the K1C's) keep their reading;
- the toolhead: v0.14's look-ahead (its junction, its flush after 0.150 s
  of moves and its forward pass), `minimum_cruise_ratio` and `extra_axes`;
  the Creality profiles keep v0.11's look-ahead and `max_accel_to_decel`;
- `input_shaper`'s shapers (`shaper_defs`): v0.14's ei, 2hump_ei and
  3hump_ei, mzv with n pulses (the `name(args)` form), each shaper's largest
  damping ratio, up to ten pulses, and v0.14's `SET_INPUT_SHAPER` (each
  axis checked and reported in turn); the Creality profiles keep v0.11's
  definitions and `SET_INPUT_SHAPER`. Not yet: v0.14's Z shaper;
- the TMC2208/TMC2209 drivers (`tmc`): v0.14's register fields and their
  order (stealthChop for any `stealthchop_threshold` given, 0 included;
  TCOOLTHRS from `coolstep_threshold`; COOLCONF), sensorless homing's
  register changes (only TCOOLTHRS where it is 0, every changed field put
  back as it was), and stepping on both edges as v0.14 decides it
  (`STEPPER_STEP_BOTH_EDGE` firmware); the Creality profiles keep v0.11's;
- a rail's endstop is set up before its stepper, as v0.14's `PrinterRail`
  does, so the board's object ids are numbered as Klipper v0.14 numbers
  them; the Creality profiles keep v0.11's order (stepper first);
- the heaters' PWM: v0.14's limit of 3 s on the board (`MAX_HEAT_TIME`) and
  its refresh before then; the Creality profiles keep v0.11's 5 s. With
  these and the TMC changes the Pi 3B + Octopus board gets the same
  configuration as from Klipper v0.14, CRC included;
- `query_endstops` (the same module in v0.11 and v0.14): v0.14 names each
  endstop after its stepper section (`stepper_x`), v0.11 (the Creality
  profiles) by the axis (`x`).

- `resonance_tester` and `shaper_calibrate` (`resonance_v014.rs` and
  `shaper_calibrate.rs`'s `v014`): v0.14's test generator, test moves,
  options, fit, CSV files and the result put to use at once. The Creality
  profiles keep the port of Creality's 1.3.3.46 files (`resonance.rs`:
  Klipper v0.11 with Creality's changes: the Y-to-X copy, `CXSAVE_CONFIG`,
  `UPDATE_INPUT_SHAPER`, `calc_psd`, the `AUTOTUNE_SHAPERS` macro's list).

Beyond mainline, as optional modules: phase correction (`[phase_correction]`,
a port of tetsu97's klipper-phase-correction plugin), present in a build
with the `mkl-host` cargo feature `phase-correction` (on by default) and in
use only where `printer.cfg` has its section. Without it the section is
refused as any other microklippy doesn't have.

### 3.7 Keeping the lists current

Every deliberate difference, from a vendor's stock firmware or from mainline
Klipper, is added in the same commit as the code that makes it: here (3.4,
3.5 or 3.6) and in the user-facing summary,
[docs/compatibility.md](../compatibility.md). The same goes for a section or
G-code command that becomes supported, and for a printer or chip firmware
that gets tested. Unintended differences are bugs and are listed in neither.

## 4. Closed vendor modules: the clean-room process

Most vendor modules are readable Python under the GPL: they are ported like
upstream Klippy code, by reading them, and keep their copyright notice.
Modules shipped only compiled (`.so` built from C or Cython, `.pyc` without
source) or obfuscated are not ported from their code. The process is the one
scribbler used for its simulated TJC panel.

### 4.1 Who does what

| role | sees | writes | never |
|---|---|---|---|
| **Reader** (one job per module) | the compiled module (disassembly or decompilation where needed), its strings and symbols, the vendor's open Python around it, the stock `printer.cfg`, the vendor's MCU data dictionaries, and the module's behaviour in a scribbler printer running the stock firmware (wire captures, G-code replies, status, files it writes) | the specification, in its own words | puts code, pseudo-code transcribed from the decompiled code, or copied tables or constants into the specification |
| **Writer** (a separate job) | the specification, upstream Klipper, microklippy, the MCU data dictionaries (they are the interface) | the Rust module and its tests | looks at the compiled module, the decompiled output or the reader's working notes |
| **Verifier** (either job, or a third) | both printers on scribbler's bench | the comparison report | changes the module or the specification itself: differences go back as questions |

Numbers the module's *interface* exposes (option names and defaults, G-code
parameters, MCU command names and formats, status field names, messages the
user sees) belong in the specification: they are what a compatible module
must accept and produce. Numbers *inside* the algorithm (filter
coefficients, thresholds, tables) are described by what they do and how they
were measured on the bench ("the threshold is the noise level measured over
the first samples, times a factor; on the bench the factor came out near 3");
where the exact value matters for identical results, the reader measures it
from behaviour and says so.

### 4.2 Where things live

- Reader's working notes and decompiled output: the reading job's own work
  folder on the bench machine, never in a repository.
- Specifications: in a private `mkl-specs/<vendor>/<module>/SPEC.md` folder
  on the bench machine while they are being written, each with the parts the TJC specification
  had: how to read it; the interface (config, G-code, MCU commands, events,
  status, files); the behaviour, step by step, in words; a test plan; what
  is still open; how sure each part is; and dated addenda answering the
  writer's questions, which win over the earlier parts. When the module is
  verified, the specification moves into this repository under
  `docs/specs/<vendor>/<module>.md` (it holds no vendor code, so it can be
  public) and the module's source names it.
- The Rust module: `crates/mkl-vendor-<vendor>/src/<module>.rs`.
- Bench recipes and comparison results: `docs/specs/<vendor>/<module>-verify.md`.

### 4.3 Verifying on scribbler's bench

The same scribbler printer (stock firmware, emulated or simulated boards)
runs twice per scenario:

1. **Reference:** the stock firmware's own Klippy, with the closed module.
   scribbler's logic analyzer records every board's line (decoded with the
   board's dictionary); Moonraker or the Klippy socket records G-code replies
   and status; the files the module writes are kept.
2. **microklippy:** the same printer with microklippy in Klippy's place
   (installed into the emulated printer's file system the way the real
   installer will do it, so the vendor's screen program and Moonraker talk to
   it), or, earlier in the work, with the boards alone through
   `scribbler board` and microklippy on the desktop.

Each scenario is a script of G-code and API calls (a probe at one point, a
full Z-offset calibration, a bed mesh, a print start, an error such as a
probe that never triggers). The comparison, extending
`tools/compare_wirelogs.py`, checks: the configuration commands and CRC; the
module's MCU commands in order, with their parameters, and timing within the
tolerance the specification gives; G-code replies and errors, word for word;
status fields; files written; and the end result (the Z offset or mesh
values, which must agree within the spread the reference itself shows over
repeated runs, since simulated sensors add noise). A scenario passes when
every check passes; a difference is a question for the reader, answered in
an addendum.

## 5. WASM, later

Modules are compiled in. A WASM layer would let a module be added to a
running printer without rebuilding microklippy: a community module, or a
module the owner wants to try on one printer.

**What it would expose:** the module API of section 1, as a component-model
interface (WIT), the guest written in any language that compiles to it:

- imports: config getters for the plugin's own section(s); `register-command`
  and `register-mux-command`, `respond-info`, `run-script`; events (subscribe,
  send a module event); timers and `pause`; status of other objects
  (read-only, as `objects/query` gives it); MCU commands through
  `lookup-command`, `lookup-query-command` and `register-response` on the MCUs
  the section names; `register-endpoint`; a key-value store for the module's
  own saved state (no general file access); the log;
- exports: `load(section)`, the callbacks (command, event, timer, response,
  endpoint), and `get-status(fields)`.

Asynchrony is the host's: a guest call returns quickly, and waiting is a
callback (a timer, a response, a completion), until component-model async is
mature enough to map guest futures onto the reactor directly.

**What limits it:**

- No access to the motion core: no kinematics, step generation or trsync
  dispatch in WASM. A plugin may move the toolhead only through `run-script`
  or a `Toolhead`-like import that queues moves (manual moves, homing moves),
  never per-step code.
- No `provide`: a plugin cannot implement core interfaces such as `Heater`
  or `ProbeEndstop` in the first version (a WASM probe would sit in homing's
  hot path); later, selected interfaces could be exported through WIT.
- A time budget per call (fuel), and a memory cap per plugin, so a plugin
  cannot stall the planning core: on the P4 a call that runs over a few
  milliseconds is cut off and the printer shuts down as on any other module
  error.
- Speed: on Linux a JIT (wasmtime) makes plugins nearly native. On the P4
  only an interpreter (wasmi) fits, 10 to 50 times slower than native, and
  `f64` in WASM is software floating point there: fine for macros and
  event-driven logic, not for signal processing.
- Licence: a plugin that is a port of vendor code is still a port; WASM does
  not change the clean-room rule.

Nothing in section 1 needs to change for this: the module API already goes
through `Printer`, handles and async callbacks, never through shared
pointers into the core, so a WASM shim is one more caller of the same API.

## 6. The K1C pilot

The K1C has four MCUs (the main board, the nozzle board and the bed's
"leveling" board on 230400-baud serial lines, and Klipper's Linux host MCU
for the I2C EEPROM), CoreXY with sensorless X/Y homing on TMC2209s, and a
strain-gauge nozzle probe. Its stock stack has no Moonraker: Creality's
`master-server` is Klippy's only client, on `/tmp/klippy_uds`, and the
screen, LAN and cloud programs go through it.

### 6.1 What phase 2 must have delivered first

CoreXY, the extruder trapq, several MCUs on one print time (four, one of them
the Linux host MCU), TMC2209 over UART, input shaping (the K1C's
SAVE_CONFIG block carries shaper settings), pressure advance; and one
motion-core addition this pilot needs: **resynchronising a stepper after the
MCU moved it by itself** (see prtouch below).

### 6.2 Modules, in order

| stage | modules | origin | kind |
|---|---|---|---|
| 1. boots and idles | the core objects (`toolhead`, `gcode`, `gcode_move`, `webhooks`, `configfile`, `pins`, four `mcu`s, `corexy`, `extruder`, `stepper`); `heaters`, `heater_bed`, `verify_heater`, `thermistor`, `adc_temperature`, `temperature_sensor`, `temperature_mcu`; `fan`, `heater_fan`, `output_pin`, `multi_pin`, `static_digital_output`; `idle_timeout`, `statistics`, `gcode_macro` (with `mkl-jinja`), `delayed_gcode`, `filament_switch_sensor`; profile `creality-k1` (JSON errors, watermark, `breakheater`) | upstream, several with profile switches | open |
| | `custom_macro`, `fan_feedback`, `bl24c16f` (host MCU I2C) | Creality | open |
| 2. homes | `homing` (the profile's hand-over), `tmc2209`/`tmc_uart`/`tmc` (virtual endstops), `force_move`, `homing_override`, `query_endstops` | upstream, profile switches | open |
| 3. probes | `probe`, **`prtouch_v2`** (the loader) **with the prtouch v1 behaviour** the K1C config selects, `bed_mesh` (vendor commands), `manual_probe` | Creality / upstream | **prtouch: closed** (clean-room) |
| 4. prints, with the screen | `virtual_sdcard` (Creality's), `print_stats`, `pause_resume`, `exclude_object`, `gcode_arcs`, `display_status`, the G-code metadata reader (Rust, in place of the vendor's Python subprocess), the event reports (`pipe.json`), the file contract, `CXSAVE_CONFIG`, endpoints | Creality, upstream | open |
| 5. self-check | `adxl345` (on the nozzle board), `resonance_tester`, `shaper_calibrate` (in Rust, or through the vendor's native PSD helper as stock does), `input_shaper` with live reload, `PID_CALIBRATE` | upstream, Creality changes | open |

Done means: the K1C in scribbler, with microklippy in Klippy's place inside
the emulated printer, does the screen's first-start self-check (heating,
nozzle cleaning, Z offset, mesh, shaper), a print started from the screen and
one sent over Creality's LAN protocol, a pause, resume and cancel, and a
power-loss resume; and every scenario of section 4.3 compares equal with the
stock Klippy.

### 6.3 The showcase: prtouch

The K1C's `[prtouch_v2]` section loads Creality's small open loader, which
picks one of two compiled implementations by `pr_version`: the K1C, K1 and
K1 SE use version 1, the K1 Max version 2. Both speak the same MCU commands
(present in all three of the K1's MCU dictionaries) and offer the same probe
interface; version 2 adds per-point thresholds and a mesh correction. The
pilot ports version 1 and specifies version 2 alongside it, since the reader
sees both and the K1 Max is the next printer.

What makes it the showcase:

- **It moves Z itself.** For a touch, the host sets up the main MCU to step
  Z on its own (a step count, a period, an acceleration ramp, a return), the
  bed board samples four load cells, and the trigger travels from the bed
  board to the main board over a wire between them. None of it goes through
  the step queue or a trsync. Afterwards the host reads back steps and
  pressure buffers and works out the touch height. microklippy must
  therefore let a module own a stepper for a while: flush the step queue,
  hand the stepper to the module, then resynchronise the stepper's position
  from the MCU and the toolhead's position from the module's result. This is
  the motion-core hook named in 6.1, and the first time a module touches the
  motion core's state, so it is designed with care: a `Toolhead::lend_stepper`
  call that the planning core makes and the motion core obeys between moves
  (designed in `stepper-lending.md`).
- **It owns Z homing and probing** through the homing hand-over of the
  profile (3.3), so it exercises `ProbeEndstop` plus Creality's extra
  calls (Z homing, point probing, travel between points, mesh post-processing,
  nozzle cleaning, temperature set-up).
- **Its numbers are user-visible:** the Z offset and the mesh are saved to
  `printer.cfg` and shown on the screen, so verification compares results
  across repeated runs, not only commands.

The reader job writes `mkl-specs/creality/prtouch/SPEC.md` covering:
configuration options (including the per-point hold options the K1C config
sets, and how version 1 treats them, which strings alone do not show), G-code
commands (`SAFE_MOVE_Z`, `NOZZLE_CLEAR`, `PRTOUCH_READY`, `SELF_CHECK_PRTOUCH`,
`ACCURATE_HOME_Z`, `CHECK_BED_MESH`, ...), the MCU command sequences of a
touch, a wipe and a self-check (with timing), how the touch height is worked
out from steps and pressures (described in words, the constants measured on
the bench), error cases and their keys, and its use of threads (an optional
debug sender, or more). The writer job writes
`crates/mkl-vendor-creality/src/prtouch.rs`. The verification scenarios:
`G28`, `G28 Z` alone, `SAFE_MOVE_Z`, `NOZZLE_CLEAR`, a single probe, a 5 x 5
mesh, the screen's Z-offset calibration, a touch that never triggers, a bed
board that does not answer.

## 7. What the survey found

The full survey is kept with the bench notes; in short:

| printers | Klipper base | Python | closed modules in use | grade | ESP32-P4 |
|---|---|---|---|---|---|
| generic Klipper (CB1 image) | v0.12.0-125, unchanged | 3.9 | none | the baseline | yes |
| Sovol SV08 | v0.12.0-40, 13 files changed | 3.9 | none (3 small open modules) | supportable, easy | the motion side, not the stock stack |
| K1, K1C, K1 SE, K1 Max (1.3.x) | v0.11.0-41, ~60 files changed | 3.8 | prtouch v1 (K1, K1C, K1 SE) or v2 (K1 Max) | supportable, edge cases | no (stock stack) |
| KE, CR-10 SE, Ender-3 V3 SE kit (Nebula Pad) | v0.11.0-41, ~70 files changed | 3.8 | prtouch v2 (Nebula build), z_compensate | supportable | no |
| Ender-3 V4, Hi | v0.11.0-41, ~66 files changed | 3.9 | prtouch v3; Hi also closed-loop X/Y motor control and the RS-485 transport | V4 supportable; Hi edge case | no |
| SPARKX i7, i8 on the i7 board | v0.11.0-41, ~69 files, MCU traffic changed | 3.9 | prtouch v3, RS-485/CAN transport, racks | edge case | no |
| K2, K2 Pro | v0.11.0-41, ~71 files | 3.9 + Cython | the motion planner itself, the RS-485 stack, CFS, motors, prtouch v3 | edge case | no |
| Creator 5, Creator 5 Pro (stock) | v0.12.0-256, 30 files, timing changed | 3.8 | none (a changed C helper, open) | supportable with a profile | no |
| Creator 5 / Pro on OpenCreator from Scratch | Kalico (hard fork) | 3.13 | none | supportable as a Kalico profile | no |
| Snapmaker U1 | v0.12.0-262, 55 files, MCU command formats changed | 3.11 | 2 (one analysis module, one separate program) | demanding | no |
| K3; K1C / K1 Max on the CFS-C firmware; SPARKX i8 own board | v0.11 (K3), v0.12 (CFS-C, .pyc only), v0.13 (i8 own) | 3.8-3.9 | many | not supportable now | no |

Three conclusions shape this design: every vendor changes the core, so
profiles are needed from the first printer; every stock stack has exactly one
privileged client of Klippy's socket (Creality's master-server, FlashForge's
screen program), which defines the compatibility surface far more narrowly
than "all of Moonraker"; and the stock stacks all need the printer's own Linux
computer, so the ESP32-P4 is for printers whose software is mainline-like.
