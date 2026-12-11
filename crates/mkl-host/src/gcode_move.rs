// gcode_move's state: absolute or relative coordinates, the G92 base, the
// SET_GCODE_OFFSET homing origin, the speed and the factors.
//
// Follows Klipper's klippy/extras/gcode_move.py (Copyright (C) 2016-2021
// Kevin O'Connor <kevin@koconnor.net>), GPLv3.

use mkl_motion::trapq::Pos;

#[derive(Debug, Clone)]
pub struct GcodeMove {
    pub absolute_coord: bool,
    pub absolute_extrude: bool,
    pub base_position: [Pos; 4],
    pub last_position: [Pos; 4],
    pub homing_position: [Pos; 4],
    pub speed: f64,
    pub speed_factor: f64,
    pub extrude_factor: f64,
    /// G17 (0), G18 (1), G19 (2)
    pub arc_plane: usize,
}

impl Default for GcodeMove {
    fn default() -> Self {
        GcodeMove {
            absolute_coord: true,
            absolute_extrude: true,
            base_position: [0; 4],
            last_position: [0; 4],
            homing_position: [0; 4],
            speed: 25.,
            speed_factor: 1. / 60.,
            extrude_factor: 1.,
            arc_plane: 0,
        }
    }
}
