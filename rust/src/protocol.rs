//! RobStride "private protocol" framing. Pure functions, no I/O.
//!
//! 29-bit extended ID layout used by this driver:
//! `comm_type << 24 | host_id << 8 | motor_id` for commands, and for feedback
//! `comm_type << 24 | mode << 22 | fault << 16 | motor_id << 8 | host_id`.

use std::f64::consts::PI;

pub const DEFAULT_MASTER_ID: u8 = 0xFD;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// 29-bit extended CAN ID.
    pub id: u32,
    pub data: [u8; 8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum CommType {
    Feedback = 0x02,
    Enable = 0x03,
    Disable = 0x04,
    ZeroPos = 0x06,
    WriteParam = 0x12,
}

/// Parameter indices (see the motor manuals).
pub mod param {
    pub const RUN_MODE: u16 = 0x7005;
    pub const LIMIT_TORQUE: u16 = 0x700B;
    pub const LOC_REF: u16 = 0x7016;
    pub const LIMIT_SPD: u16 = 0x7017;
}

/// `run_mode` value for position mode.
pub const RUN_MODE_POSITION: u8 = 1;

pub fn arb_id(comm: CommType, host_id: u8, motor_id: u8) -> u32 {
    ((comm as u32) << 24) | ((host_id as u32) << 8) | motor_id as u32
}

pub fn frame_enable(host: u8, motor: u8) -> Frame {
    Frame {
        id: arb_id(CommType::Enable, host, motor),
        data: [0; 8],
    }
}

pub fn frame_disable(host: u8, motor: u8) -> Frame {
    Frame {
        id: arb_id(CommType::Disable, host, motor),
        data: [0; 8],
    }
}

/// Set the current mechanical position as zero (motor must be disabled first).
pub fn frame_zero(host: u8, motor: u8) -> Frame {
    Frame {
        id: arb_id(CommType::ZeroPos, host, motor),
        data: [1, 0, 0, 0, 0, 0, 0, 0],
    }
}

pub fn frame_write_u8(host: u8, motor: u8, index: u16, value: u8) -> Frame {
    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&index.to_le_bytes());
    data[4] = value;
    Frame {
        id: arb_id(CommType::WriteParam, host, motor),
        data,
    }
}

pub fn frame_write_f32(host: u8, motor: u8, index: u16, value: f32) -> Frame {
    let mut data = [0u8; 8];
    data[0..2].copy_from_slice(&index.to_le_bytes());
    data[4..8].copy_from_slice(&value.to_le_bytes());
    Frame {
        id: arb_id(CommType::WriteParam, host, motor),
        data,
    }
}

/// Decoded fields of a feedback frame's 29-bit ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FeedbackId {
    pub comm_type: u8,
    pub motor_id: u8,
    /// Fault bits (bits 16..=21 of the ID).
    pub fault: u8,
}

pub fn parse_feedback_id(id: u32) -> FeedbackId {
    FeedbackId {
        comm_type: ((id >> 24) & 0x1F) as u8,
        motor_id: ((id >> 8) & 0xFF) as u8,
        fault: ((id >> 16) & 0x3F) as u8,
    }
}

/// Raw 16-bit fields of a feedback frame payload (big-endian).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RawFeedback {
    pub pos: u16,
    pub vel: u16,
    pub torque: u16,
    pub temp: u16,
}

pub fn parse_feedback_data(data: &[u8; 8]) -> RawFeedback {
    RawFeedback {
        pos: u16::from_be_bytes([data[0], data[1]]),
        vel: u16::from_be_bytes([data[2], data[3]]),
        torque: u16::from_be_bytes([data[4], data[5]]),
        temp: u16::from_be_bytes([data[6], data[7]]),
    }
}

/// Map a 16-bit raw value onto `[min, max]`.
pub fn uint_to_float(x: u16, min: f64, max: f64) -> f64 {
    (x as f64) * (max - min) / 65535.0 + min
}

/// Position feedback range is +-4*pi for every model.
pub const POS_RANGE_RAD: f64 = 4.0 * PI;

pub const FAULT_NAMES: [&str; 6] = [
    "UNDERVOLTAGE",
    "OVERCURRENT",
    "OVERTEMP",
    "ENCODER_ERR",
    "HALL_ERR",
    "UNCALIBRATED",
];

pub fn fault_string(mask: u8) -> String {
    if mask == 0 {
        return "0x00 (OK)".to_string();
    }
    let names: Vec<&str> = FAULT_NAMES
        .iter()
        .enumerate()
        .filter(|(bit, _)| mask & (1 << bit) != 0)
        .map(|(_, n)| *n)
        .collect();
    format!("0x{mask:02X} ({})", names.join(", "))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arb_ids_match_python() {
        assert_eq!(arb_id(CommType::WriteParam, 0xFD, 6), 0x1200_FD06);
        assert_eq!(arb_id(CommType::Enable, 0xFD, 6), 0x0300_FD06);
        assert_eq!(arb_id(CommType::Disable, 0xFD, 6), 0x0400_FD06);
        assert_eq!(arb_id(CommType::ZeroPos, 0xFD, 6), 0x0600_FD06);
    }

    #[test]
    fn write_frames_match_python() {
        // Python: init_motor() on ID 6 first frames.
        assert_eq!(
            frame_write_u8(0xFD, 6, param::RUN_MODE, 1).data,
            [5, 112, 0, 0, 1, 0, 0, 0]
        );
        assert_eq!(
            frame_write_f32(0xFD, 6, param::LIMIT_SPD, 10.0).data,
            [23, 112, 0, 0, 0, 0, 32, 65]
        );
        assert_eq!(
            frame_write_f32(0xFD, 6, param::LIMIT_TORQUE, 3.0).data,
            [11, 112, 0, 0, 0, 0, 64, 64]
        );
    }

    #[test]
    fn fault_strings() {
        assert_eq!(fault_string(0), "0x00 (OK)");
        assert_eq!(fault_string(0x04), "0x04 (OVERTEMP)");
        assert_eq!(fault_string(0x21), "0x21 (UNDERVOLTAGE, UNCALIBRATED)");
    }

    #[test]
    fn uint_to_float_endpoints() {
        assert_eq!(uint_to_float(0, -17.0, 17.0), -17.0);
        assert!((uint_to_float(65535, -17.0, 17.0) - 17.0).abs() < 1e-12);
    }
}
