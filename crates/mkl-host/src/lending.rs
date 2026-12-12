// Lending a stepper to a module (docs/architecture/stepper-lending.md): a
// module such as Creality's prtouch has the board step a motor by itself for
// a while. The planning core first lets every queued move run, then marks
// the steppers lent: the motion core does not generate steps for them, and a
// G-code move that would move one fails with an error naming the module.
// Returning them re-bases the planner and the steppers' commanded positions.

use crate::msgs::ToMotion;
use crate::printer::{PResult, Printer};
use crate::toolhead::pos_mm;
use mkl_motion::trapq::mm64_to_pos;
use mkl_time::{ms, HOST_HZ};

/// The steppers a module holds.
#[derive(Debug)]
pub struct Lease {
    /// The printer's stepper indices.
    pub steppers: Vec<usize>,
    /// Per stepper: the first board clock at which the module may command the
    /// board (after the last step the host queued). prtouch sends with min_clock 0, as stock.
    #[allow(dead_code)]
    pub min_clock: Vec<u64>,
    pub to: String,
}

/// How the positions are taken back.
#[allow(dead_code)] // FromBoard and Delta: for modules that need them (prtouch uses Toolhead only)
pub enum Resync {
    /// The board's own step counter followed the module's steps.
    FromBoard,
    /// The board's counter did not move; the module made this many steps per stepper.
    Delta(Vec<i64>),
    /// Only the toolhead's position along `axis` afterwards (mm): a
    /// set_position() that sends nothing to the board.
    Toolhead { axis: usize, pos: f64 },
}

/// What the planning core keeps while a lease is out.
#[derive(Debug, Clone)]
pub struct LentState {
    pub steppers: Vec<usize>,
    /// The axes a move of which would move a lent stepper.
    pub axes: Vec<usize>,
    pub to: String,
}

impl Printer {
    /// The axes whose moves step stepper `s` (both X and Y on CoreXY).
    fn axes_of_stepper(&self, s: usize) -> Vec<usize> {
        for (a, r) in self.rails.iter().enumerate() {
            if r.steppers.contains(&s) {
                if self.corexy && a < 2 {
                    return vec![0, 1];
                }
                return vec![a];
            }
        }
        Vec::new()
    }

    /// Hands steppers to a module: waits until every queued move has run, flushes
    /// their steps and stops generating steps for them.
    pub fn lend_steppers(&mut self, steppers: &[usize], to: &str) -> PResult<Lease> {
        if let Some(l) = &self.lent {
            return Err(format!("Steppers already lent to {}", l.to));
        }
        if self.shutdown.is_some() {
            return Err("Printer is shutdown".into());
        }
        self.wait_moves();
        let pt = self.get_last_move_time();
        let motion: Vec<usize> = steppers.iter().map(|&s| self.steppers[s].motion).collect();
        self.motion(ToMotion::LendSteppers {
            steppers: motion,
            lent: true,
        });
        let st = self.sync(None);
        let min_clock = steppers
            .iter()
            .map(|&s| self.print_time_to_clock(self.steppers[s].mcu, st.print_time.max(pt)))
            .collect::<Vec<u64>>();
        // wait_moves() trusts the estimate of the board's clock, which runs ahead of the board whenever
        // its time is slowed (an emulator under load; seen 4 ms ahead after a 0.6 s lift). A module that
        // then drives the motor itself shares its dir pin with the host's last queued steps: one of them
        // run after the module's start sets the pin back, and the module's move goes the wrong way
        // (G28 Z and mesh probes running 306 mm away from the bed). Stock's Python leaves 0.1-0.3 s
        // here; microklippy asks each board its clock until the last queued step has run.
        for (i, &s) in steppers.iter().enumerate() {
            let mcu = self.steppers[s].mcu;
            for _ in 0..50 {
                let Ok(m) = self.query_text(mcu, "get_clock", "clock", None) else {
                    break;
                };
                let now = self.clock32_to_clock64(mcu, m.int("clock") as u32);
                if now >= min_clock[i] {
                    break;
                }
                let left = (min_clock[i] - now) as f64 * HOST_HZ as f64 / self.mcus[mcu].freq.max(1.);
                self.pause((left as u64).clamp(ms(1), ms(100)));
            }
        }
        let mut axes = Vec::new();
        for &s in steppers {
            for a in self.axes_of_stepper(s) {
                if !axes.contains(&a) {
                    axes.push(a);
                }
            }
        }
        self.lent = Some(LentState {
            steppers: steppers.to_vec(),
            axes,
            to: to.to_string(),
        });
        Ok(Lease {
            steppers: steppers.to_vec(),
            min_clock,
            to: to.to_string(),
        })
    }

    /// Takes the steppers back and re-bases the positions.
    pub fn return_steppers(&mut self, lease: Lease, how: Resync) -> PResult<()> {
        let motion: Vec<usize> = lease.steppers.iter().map(|&s| self.steppers[s].motion).collect();
        let still_lent = self.lent.as_ref().is_some_and(|l| l.to == lease.to);
        self.lent = None;
        self.motion(ToMotion::LendSteppers {
            steppers: motion,
            lent: false,
        });
        if !still_lent {
            // ended by a motor-off or a shutdown: the axis is unhomed, nothing to re-base
            return Ok(());
        }
        match how {
            Resync::Toolhead { axis, pos } => {
                let mut p = self.th.commanded_pos;
                p[axis] = mm64_to_pos(pos);
                self.set_position(p, &[axis]);
            }
            Resync::FromBoard | Resync::Delta(_) => {
                return Err("stepper lending: only Resync::Toolhead is built yet".into());
            }
        }
        Ok(())
    }

    /// toolhead.move()'s check while a lease is out.
    pub fn check_lent_move(&self, axes_d: &[f32; 4], end: [mkl_motion::trapq::Pos; 4]) -> PResult<()> {
        let Some(l) = &self.lent else { return Ok(()) };
        if l.axes.iter().any(|&a| axes_d[a] != 0.0) {
            return Err(format!(
                "Move while {} has the {} motor: {:.3} {:.3} {:.3} [{:.3}]",
                l.to,
                l.steppers
                    .iter()
                    .map(|&s| self.steppers[s].name.as_str())
                    .collect::<Vec<_>>()
                    .join(", "),
                pos_mm(end[0]),
                pos_mm(end[1]),
                pos_mm(end[2]),
                pos_mm(end[3])
            ));
        }
        Ok(())
    }

    /// A motor-off or a shutdown ends a lease: its axes are unhomed.
    pub fn end_lease(&mut self, why: &str) {
        if let Some(l) = self.lent.take() {
            crate::klog!("stepper lending: the lease to {} ended by {why}; its axes are unhomed", l.to);
            for &a in &l.axes {
                self.th.limits[a] = (1.0, -1.0);
            }
            let motion: Vec<usize> = l.steppers.iter().map(|&s| self.steppers[s].motion).collect();
            self.motion(ToMotion::LendSteppers {
                steppers: motion,
                lent: false,
            });
        }
    }
}
