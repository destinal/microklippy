// Pin descriptions ("^!PG6", "mcu:PA1") and board_pins aliases.
//
// Follows Klipper's klippy/pins.py (Copyright (C) 2016-2021 Kevin O'Connor
// <kevin@koconnor.net>), GPLv3.

use alloc::borrow::ToOwned;
use alloc::collections::BTreeMap;
use alloc::format;
use alloc::string::String;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PinParams {
    pub chip: String,
    pub pin: String,
    pub invert: bool,
    /// 1 pull-up, -1 pull-down, 0 none
    pub pullup: i32,
}

/// Parses a pin description (pins.parse_pin()).
pub fn parse_pin(desc: &str, can_invert: bool, can_pullup: bool) -> Result<PinParams, String> {
    let mut p = desc.trim();
    let mut pullup = 0;
    let mut invert = false;
    if can_pullup && (p.starts_with('^') || p.starts_with('~')) {
        pullup = if p.starts_with('^') { 1 } else { -1 };
        p = p[1..].trim();
    }
    if can_invert && p.starts_with('!') {
        invert = true;
        p = p[1..].trim();
    }
    let (chip, pin) = match p.split_once(':') {
        Some((c, n)) => (c.trim(), n.trim()),
        None => ("mcu", p),
    };
    if pin.contains(|c: char| c.is_whitespace() || c == '^' || c == '~' || c == '!' || c == ':') {
        return Err(format!("Invalid pin description '{desc}'"));
    }
    Ok(PinParams {
        chip: chip.to_owned(),
        pin: pin.to_owned(),
        invert,
        pullup,
    })
}

/// [board_pins] aliases for one chip (pins.PinResolver's aliases).
#[derive(Debug, Default, Clone)]
pub struct Aliases {
    map: BTreeMap<String, String>,
}

impl Aliases {
    /// Adds "NAME=VALUE, NAME=VALUE" pairs (newlines and commas separate).
    pub fn add(&mut self, text: &str) -> Result<(), String> {
        for part in text.split([',', '\n']) {
            let part = part.trim();
            if part.is_empty() {
                continue;
            }
            let (name, value) = part
                .split_once('=')
                .ok_or_else(|| format!("Unable to parse aliases in {part}"))?;
            self.map.insert(name.trim().to_owned(), value.trim().to_owned());
        }
        Ok(())
    }

    /// The pin an alias stands for (or the name itself); "<GND>"-style names
    /// are reserved and refused.
    pub fn resolve<'a>(&'a self, pin: &'a str) -> Result<&'a str, String> {
        let v = self.map.get(pin).map(|s| s.as_str()).unwrap_or(pin);
        if v.starts_with('<') && v.ends_with('>') {
            return Err(format!("pin {pin} is reserved for {v}"));
        }
        Ok(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pin_forms() {
        assert_eq!(
            parse_pin("!PF14", true, false).unwrap(),
            PinParams {
                chip: "mcu".into(),
                pin: "PF14".into(),
                invert: true,
                pullup: 0
            }
        );
        assert_eq!(parse_pin("^!toolhead:PB5", true, true).unwrap().pullup, 1);
        assert_eq!(parse_pin("^!toolhead:PB5", true, true).unwrap().chip, "toolhead");
        assert!(parse_pin("!PF14", false, false).is_err());
        let mut a = Aliases::default();
        a.add("EXP1_1=PE8, EXP1_9=<GND>").unwrap();
        assert_eq!(a.resolve("EXP1_1").unwrap(), "PE8");
        assert!(a.resolve("EXP1_9").is_err());
    }
}
