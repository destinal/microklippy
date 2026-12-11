# Lending a stepper to a module

Status: built for the K1C pilot's stage 3 (prtouch), 2026-12-11:
`crates/mkl-host/src/lending.rs`. Only `Resync::Toolhead` is implemented; prtouch
borrows Z for each touch group, each G28 Z touch and each board-driven lift.

## Why

Creality's prtouch moves Z on the main board by itself: for a touch, the
host tells the board a step count, a step period, an acceleration ramp and
whether to come back, and the board steps the Z motors without Klipper's
step queue and without a trsync. The trigger comes from the bed board over a
wire. Afterwards the host reads back how far Z went and works out the touch
height.

While that happens, the motion core must not step Z, and when it is over the
motion core's idea of where Z is (its step compressor's last position, the
step solver's commanded position, the toolhead's position) must be made to
agree with where the motors are. Klipper does the same thing at the end of
every homing move: `note_homing_end()` resets the step clock,
`stepper_get_position` reads the board's step count, and the toolhead's
position is set from the result. Lending generalises that to a module that
owns a stepper for a while.

## The planning core's side

```rust
/// Hands steppers to a module. Waits until every queued move has run, flushes
/// the steppers' steps and stops generating steps for them.
fn lend_steppers(&mut self, steppers: &[usize], to: &str) -> PResult<Lease>;

/// Takes them back: each stepper's board position, then the toolhead's.
fn return_steppers(&mut self, lease: Lease, how: Resync) -> PResult<()>;

pub struct Lease {
    pub steppers: Vec<usize>,
    /// The first board clock (per stepper's board) at which the module may
    /// command the board: after the last step the host queued.
    pub min_clock: Vec<u64>,
    pub to: String,
}

pub enum Resync {
    /// The board's own step counter followed the module's steps: read it
    /// (stepper_get_position) and take the position from it.
    FromBoard,
    /// The board's counter did not move; the module knows how many steps it
    /// made (its own report). Position = position at lending + delta.
    Delta(Vec<i64>),
    /// The toolhead's position along the axis afterwards (a touch height), in
    /// mm; given with either of the above.
    Toolhead { axis: usize, pos: f64 },
}
```

`lend_steppers()`:

1. `wait_moves()`: the look-ahead is flushed and the print time has passed,
   so nothing queued can still move the stepper.
2. `ToMotion::LendSteppers`: the motion core flushes step generation up to
   the end of the queue (`flush_step_generation()`), marks the steppers lent
   and answers with each board's clock after the last step sent, which
   becomes `Lease::min_clock`. A lent stepper's step solver is not run.
3. The planning core records the lease: a G-code move that would move a lent
   stepper (a Z move while prtouch has Z) fails with an error naming the
   module, instead of being planned. Moves of other axes go on (prtouch moves
   X and Y between probe points itself through the toolhead).

`return_steppers()`:

1. For `FromBoard`, `stepper_get_position` per stepper, as at the end of a
   homing move.
2. `ToMotion::ReturnStepper { stepper, mcu_pos, reset_cmd }`: the motion core
   resets the stepper's step compressor and queues `reset_step_clock` (as
   `StepperHomingEnd` does), sets its last position
   (`stepcompress_set_last_position`) and the offset between the commanded
   and the board position, and clears the lent mark.
3. The toolhead's position along the axis is set (`set_position`, which the
   motion core applies to every stepper keeping its board position), from
   `Resync::Toolhead` when the module gives one, or from the stepper's new
   position through the kinematics otherwise.

## Rules

- Lending happens between moves only: the motion core refuses a lend while
  any stepper concerned still has moves in the trapezoid queue after the
  flush (it answers with an error, which the module reports).
- Lending is per stepper, so on a printer with several Z motors the module
  borrows all of them; a lease names every stepper it holds.
- The motors stay enabled while lent (the module expects them on); a motor
  off (M84, idle timeout) during a lease ends it with the axis unhomed.
- A shutdown during a lease ends it: the steppers are marked returned and
  the axis is unhomed, so the next move needs homing.
- The module may send its own commands to the board only from
  `Lease::min_clock` on. Its board commands go on its own command queue, as
  any module's do.

## What prtouch actually needs (from its specification, 2026-12-11)

Creality's prtouch never reads the board's step count back. Before a touch it
waits for the toolhead to drain (`wait_moves()`); afterwards it only
re-declares the toolhead's position along Z (`set_position(...,
homing_axes=[2])`, a dozen call sites). Klipper's step counters stay as
Klipper last commanded them. So for prtouch:

- `lend_steppers()` is `wait_moves()` plus the lent mark (no Z steps queued
  while lent; X and Y are not moved during a touch either);
- `return_steppers()` uses neither `FromBoard` nor `Delta`: only
  `Resync::Toolhead`, a `set_position()` that re-bases the planner and the
  steppers' commanded positions without sending anything to the board.

The board drives the shared Z direction pin itself during a touch; its
stepper code then sets the direction pin by the pin's real level, so the
next queued Z move is not confused. That stays on the board, as stock.
`FromBoard` and `Delta` remain in the design for modules that need them.
