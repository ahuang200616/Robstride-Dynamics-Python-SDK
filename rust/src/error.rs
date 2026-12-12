use std::fmt;

#[derive(Debug)]
pub enum Error {
    /// Bus / device I/O failure.
    Bus(String),
    /// No adapter found.
    NoDevice(String),
    /// A motor ID that is not part of the arm.
    UnknownMotor(u8),
    /// The same motor ID was registered twice.
    DuplicateMotor(u8),
    /// A command that needs an enabled motor was sent to a disabled one.
    NotEnabled(u8),
    /// A requested value is outside the allowed range.
    OutOfRange(String),
    /// Bad user input.
    Invalid(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Bus(m) => write!(f, "bus error: {m}"),
            Error::NoDevice(m) => write!(f, "no device: {m}"),
            Error::UnknownMotor(id) => write!(f, "no active motor with ID {id}"),
            Error::DuplicateMotor(id) => write!(f, "motor ID {id} registered twice"),
            Error::NotEnabled(id) => write!(f, "motor {id} is not enabled"),
            Error::OutOfRange(m) => write!(f, "out of range: {m}"),
            Error::Invalid(m) => write!(f, "invalid input: {m}"),
        }
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;
