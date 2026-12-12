//! Interactive command parser (same grammar as the Python `main.py`).

use crate::error::{Error, Result};

#[derive(Debug, PartialEq)]
pub enum Command {
    Empty,
    Quit,
    Zero(u8),
    Status(Option<u8>),
    Speed(u8, f64),
    Torque(u8, f64),
    Move {
        id: u8,
        deg: f64,
        speed: Option<f64>,
    },
}

pub const USAGE: &str = "Commands:\n\
  <id> <deg> [rad/s]   move to an angle (optional speed)\n\
  v <id> <rad/s>       set default travel speed\n\
  t <id> <Nm>          set max torque limit\n\
  status [id]          print telemetry\n\
  zero <id>            save current angle as 0 deg\n\
  q                    disable all motors and exit";

fn arg<'a>(parts: &[&'a str], i: usize) -> Result<&'a str> {
    parts
        .get(i)
        .copied()
        .ok_or_else(|| Error::Invalid("missing argument; try: 2 45, v 2 0.5, t 2 3".into()))
}

fn id(s: &str) -> Result<u8> {
    s.parse::<u8>()
        .map_err(|_| Error::Invalid(format!("'{s}' is not a motor ID")))
}

fn num(s: &str) -> Result<f64> {
    let v: f64 = s
        .parse()
        .map_err(|_| Error::Invalid(format!("'{s}' is not a number")))?;
    if v.is_finite() {
        Ok(v)
    } else {
        Err(Error::Invalid(format!("'{s}' is not a finite number")))
    }
}

pub fn parse(line: &str) -> Result<Command> {
    let line = line.trim().to_ascii_lowercase().replace([',', '='], " ");
    let parts: Vec<&str> = line.split_whitespace().collect();
    let Some(&cmd) = parts.first() else {
        return Ok(Command::Empty);
    };

    match cmd {
        "q" | "quit" | "exit" => Ok(Command::Quit),
        "zero" => Ok(Command::Zero(id(arg(&parts, 1)?)?)),
        "status" => match parts.get(1) {
            Some(s) => Ok(Command::Status(Some(id(s)?))),
            None => Ok(Command::Status(None)),
        },
        "v" => Ok(Command::Speed(id(arg(&parts, 1)?)?, num(arg(&parts, 2)?)?)),
        "t" => Ok(Command::Torque(id(arg(&parts, 1)?)?, num(arg(&parts, 2)?)?)),
        _ => {
            let m = id(cmd)?;
            let deg = num(arg(&parts, 1)?)?;
            let speed = match parts.get(2) {
                Some(s) => Some(num(s)?),
                None => None,
            };
            Ok(Command::Move { id: m, deg, speed })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_commands() {
        assert_eq!(parse("  ").unwrap(), Command::Empty);
        assert_eq!(parse("Q").unwrap(), Command::Quit);
        assert_eq!(parse("zero 6").unwrap(), Command::Zero(6));
        assert_eq!(parse("status").unwrap(), Command::Status(None));
        assert_eq!(parse("status 2").unwrap(), Command::Status(Some(2)));
        assert_eq!(parse("v 2 0.5").unwrap(), Command::Speed(2, 0.5));
        assert_eq!(parse("t=2,3").unwrap(), Command::Torque(2, 3.0));
        assert_eq!(
            parse("6 45").unwrap(),
            Command::Move {
                id: 6,
                deg: 45.0,
                speed: None
            }
        );
        assert_eq!(
            parse("6 -45 1.5").unwrap(),
            Command::Move {
                id: 6,
                deg: -45.0,
                speed: Some(1.5)
            }
        );
    }

    #[test]
    fn rejects_bad_input() {
        assert!(parse("6").is_err());
        assert!(parse("zero").is_err());
        assert!(parse("6 abc").is_err());
        assert!(parse("6 nan").is_err());
        assert!(parse("6 inf").is_err());
        assert!(parse("hello").is_err());
        assert!(parse("300 10").is_err());
    }
}
