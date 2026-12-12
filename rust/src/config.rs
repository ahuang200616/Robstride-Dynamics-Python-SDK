//! The arm's motors. Edit this table to match the hardware.
//!
//! `max_torque_nm` is the cap written to the motor at start-up. It is set to
//! each model's *rated* torque, which is conservative: the motors can briefly
//! exceed it (up to peak torque), and `t <id> <Nm>` raises it at runtime.

use crate::model::Model;
use crate::motor::MotorConfig;

const SPEED: f64 = 1.5;
const LIMIT: (f64, f64) = (-90.0, 90.0);

pub const ARM: [MotorConfig; 6] = [
    // M2 shoulder tilt
    MotorConfig {
        id: 2,
        name: "tilt",
        model: Model::Rs04,
        max_torque_nm: Model::Rs04.rated_torque_nm(),
        default_speed_rad: SPEED,
        limit_deg: LIMIT,
    },
    // M1 base: rotates the entire assembly
    MotorConfig {
        id: 6,
        name: "base",
        model: Model::Rs03,
        max_torque_nm: Model::Rs03.rated_torque_nm(),
        default_speed_rad: SPEED,
        limit_deg: LIMIT,
    },
    // M6 end effector
    MotorConfig {
        id: 7,
        name: "end_effector",
        model: Model::EduLite05,
        max_torque_nm: Model::EduLite05.rated_torque_nm(),
        default_speed_rad: SPEED,
        limit_deg: LIMIT,
    },
    // M5 wrist roll
    MotorConfig {
        id: 9,
        name: "wrist_roll",
        model: Model::EduLite05,
        max_torque_nm: Model::EduLite05.rated_torque_nm(),
        default_speed_rad: SPEED,
        limit_deg: LIMIT,
    },
    // M3 elbow tilt
    MotorConfig {
        id: 11,
        name: "elbow_tilt",
        model: Model::Rs03,
        max_torque_nm: Model::Rs03.rated_torque_nm(),
        default_speed_rad: SPEED,
        limit_deg: LIMIT,
    },
    // M4 wrist tilt
    MotorConfig {
        id: 14,
        name: "wrist_tilt",
        model: Model::Rs01,
        max_torque_nm: Model::Rs01.rated_torque_nm(),
        default_speed_rad: SPEED,
        limit_deg: LIMIT,
    },
];

pub fn find(id: u8) -> Option<MotorConfig> {
    ARM.iter().copied().find(|c| c.id == id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_are_unique_and_valid() {
        for (i, a) in ARM.iter().enumerate() {
            assert!((1..=127).contains(&a.id));
            assert!(
                ARM[i + 1..].iter().all(|b| b.id != a.id),
                "duplicate id {}",
                a.id
            );
            assert!(a.max_torque_nm <= a.model.peak_torque_nm());
        }
    }

    #[test]
    fn find_works() {
        assert_eq!(find(6).unwrap().model, Model::Rs03);
        assert!(find(1).is_none());
    }
}
