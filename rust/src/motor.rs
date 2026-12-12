//! One motor's state machine. No I/O: methods return the frames to send and
//! consume the feedback frames received, so everything here is unit-testable.

use std::f64::consts::PI;
use std::fmt;
use std::time::Instant;

use crate::error::{Error, Result};
use crate::model::Model;
use crate::protocol::{self, param, Frame, POS_RANGE_RAD, RUN_MODE_POSITION};

pub const MIN_SPEED_RAD: f64 = 0.05;
/// Upper bound for trajectory speed, rad/s.
pub const HW_MAX_SPEED_RAD: f64 = 5.0;
pub const MIN_TORQUE_NM: f64 = 0.1;
/// Speed limit written to `limit_spd` at init, rad/s.
pub const LIMIT_SPD_RAD: f32 = 10.0;
/// Extra setpoint writes after a trajectory ends so the final target sticks.
const SETTLE_CYCLES: u32 = 4;
/// Fault bits that make the controller disable the motor (everything except
/// UNCALIBRATED, bit 5).
pub const DISABLE_FAULT_MASK: u8 = 0b01_1111;

/// Static description of one motor in the arm.
#[derive(Clone, Copy, Debug)]
pub struct MotorConfig {
    pub id: u8,
    pub name: &'static str,
    pub model: Model,
    /// Torque cap written to the motor at init (N*m); clamped to the model's peak.
    pub max_torque_nm: f64,
    pub default_speed_rad: f64,
    /// Allowed joint angle range in degrees.
    pub limit_deg: (f64, f64),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Telemetry {
    pub motor_id: u8,
    pub fault_code: u8,
    pub pos_deg: f64,
    pub vel_rad: f64,
    pub torque_nm: f64,
    pub temp_c: f64,
}

impl fmt::Display for Telemetry {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "Telemetry [ID {}] -> Pos: {:+6.1} deg | Vel: {:+5.2} rad/s | Torque: {:+5.2} Nm | Temp: {:4.1} C | Fault: {}",
            self.motor_id,
            self.pos_deg,
            self.vel_rad,
            self.torque_nm,
            self.temp_c,
            protocol::fault_string(self.fault_code)
        )
    }
}

#[derive(Default, Debug)]
struct Traj {
    active: bool,
    start_deg: f64,
    target_deg: f64,
    start: Option<Instant>,
    duration_s: f64,
    settle: u32,
}

#[derive(Debug)]
pub struct Motor {
    cfg: MotorConfig,
    host: u8,
    max_torque_nm: f64,
    default_speed_rad: f64,
    enabled: bool,
    pos_deg: f64,
    /// Last commanded setpoint; what status/hold frames re-assert.
    target_deg: f64,
    last: Option<Telemetry>,
    traj: Traj,
}

fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    v.max(lo).min(hi)
}

impl Motor {
    pub fn new(cfg: MotorConfig, host: u8) -> Self {
        let peak = cfg.model.peak_torque_nm();
        Motor {
            cfg,
            host,
            max_torque_nm: clamp(cfg.max_torque_nm, MIN_TORQUE_NM, peak),
            default_speed_rad: clamp(cfg.default_speed_rad, MIN_SPEED_RAD, HW_MAX_SPEED_RAD),
            enabled: false,
            pos_deg: 0.0,
            target_deg: 0.0,
            last: None,
            traj: Traj::default(),
        }
    }

    pub fn id(&self) -> u8 {
        self.cfg.id
    }
    pub fn config(&self) -> &MotorConfig {
        &self.cfg
    }
    pub fn is_enabled(&self) -> bool {
        self.enabled
    }
    pub fn is_moving(&self) -> bool {
        self.traj.active
    }
    pub fn max_torque_nm(&self) -> f64 {
        self.max_torque_nm
    }
    pub fn default_speed_rad(&self) -> f64 {
        self.default_speed_rad
    }
    pub fn telemetry(&self) -> Option<Telemetry> {
        self.last
    }
    pub fn pos_deg(&self) -> f64 {
        self.pos_deg
    }
    pub fn target_deg(&self) -> f64 {
        self.target_deg
    }

    // ---- frames ----------------------------------------------------------

    pub fn frame_run_mode_position(&self) -> Frame {
        protocol::frame_write_u8(self.host, self.cfg.id, param::RUN_MODE, RUN_MODE_POSITION)
    }
    pub fn frame_enable(&self) -> Frame {
        protocol::frame_enable(self.host, self.cfg.id)
    }
    pub fn frame_disable(&self) -> Frame {
        protocol::frame_disable(self.host, self.cfg.id)
    }
    pub fn frame_zero(&self) -> Frame {
        protocol::frame_zero(self.host, self.cfg.id)
    }
    pub fn frame_limit_spd(&self) -> Frame {
        protocol::frame_write_f32(self.host, self.cfg.id, param::LIMIT_SPD, LIMIT_SPD_RAD)
    }
    pub fn frame_limit_torque(&self) -> Frame {
        protocol::frame_write_f32(
            self.host,
            self.cfg.id,
            param::LIMIT_TORQUE,
            self.max_torque_nm as f32,
        )
    }
    fn frame_loc_ref(&self, deg: f64) -> Frame {
        protocol::frame_write_f32(
            self.host,
            self.cfg.id,
            param::LOC_REF,
            deg.to_radians() as f32,
        )
    }
    /// Re-assert the last commanded setpoint (also elicits a feedback frame).
    pub fn frame_hold(&self) -> Frame {
        self.frame_loc_ref(self.target_deg)
    }

    // ---- state transitions ----------------------------------------------

    /// Call after the enable frame was acknowledged.
    pub fn on_enabled(&mut self) {
        self.enabled = true;
        self.target_deg = self.pos_deg;
    }

    pub fn on_disabled(&mut self) {
        self.enabled = false;
        self.traj.active = false;
    }

    pub fn forget_telemetry(&mut self) {
        self.last = None;
    }

    /// Point the setpoint at the measured position.
    pub fn sync_target(&mut self) {
        self.target_deg = self.pos_deg;
    }

    pub fn set_default_speed(&mut self, speed_rad: f64) -> Result<()> {
        if !speed_rad.is_finite() {
            return Err(Error::Invalid("speed must be a finite number".into()));
        }
        self.default_speed_rad = clamp(speed_rad, MIN_SPEED_RAD, HW_MAX_SPEED_RAD);
        Ok(())
    }

    /// Clamp to [0.1 N*m, model peak] and return the frame that applies it.
    pub fn set_max_torque(&mut self, torque_nm: f64) -> Result<Frame> {
        if !torque_nm.is_finite() {
            return Err(Error::Invalid("torque must be a finite number".into()));
        }
        self.max_torque_nm = clamp(torque_nm, MIN_TORQUE_NM, self.cfg.model.peak_torque_nm());
        Ok(self.frame_limit_torque())
    }

    /// Start a smooth move. Rejects targets outside the joint limits instead
    /// of silently clamping them.
    pub fn set_target(
        &mut self,
        target_deg: f64,
        speed_rad: Option<f64>,
        duration_s: Option<f64>,
        now: Instant,
    ) -> Result<()> {
        if !self.enabled {
            return Err(Error::NotEnabled(self.cfg.id));
        }
        if !target_deg.is_finite() {
            return Err(Error::Invalid("angle must be a finite number".into()));
        }
        let (lo, hi) = self.cfg.limit_deg;
        if target_deg < lo || target_deg > hi {
            return Err(Error::OutOfRange(format!(
                "motor {} angle {target_deg} outside {lo}..{hi} deg",
                self.cfg.id
            )));
        }
        let speed = clamp(
            speed_rad
                .filter(|s| s.is_finite())
                .unwrap_or(self.default_speed_rad),
            MIN_SPEED_RAD,
            HW_MAX_SPEED_RAD,
        );

        self.traj.start_deg = self.pos_deg;
        self.traj.target_deg = target_deg;
        self.target_deg = target_deg;
        self.traj.start = Some(now);

        self.traj.duration_s = match duration_s {
            Some(d) if d.is_finite() && d > 0.0 => d,
            // Scale by pi/2 so the S-curve's peak speed matches `speed`.
            _ => (target_deg - self.pos_deg).abs() / speed.to_degrees().max(1.0) * (PI / 2.0),
        };
        self.traj.active = true;
        self.traj.settle = 0;
        Ok(())
    }

    /// Next setpoint frame of the active trajectory, if any.
    pub fn update(&mut self, now: Instant) -> Option<Frame> {
        if !self.traj.active {
            return None;
        }
        let start = self.traj.start?;
        let elapsed = now.saturating_duration_since(start).as_secs_f64();
        let d = self.traj.duration_s;
        if d > 0.0 && elapsed < d {
            let alpha = elapsed / d;
            let smooth = 0.5 * (1.0 - (PI * alpha).cos());
            let wp = self.traj.start_deg + (self.traj.target_deg - self.traj.start_deg) * smooth;
            Some(self.frame_loc_ref(wp))
        } else {
            let frame = self.frame_loc_ref(self.traj.target_deg);
            self.traj.settle += 1;
            if self.traj.settle >= SETTLE_CYCLES {
                self.traj.active = false;
            }
            Some(frame)
        }
    }

    /// Consume a feedback frame addressed from this motor. Returns true if the
    /// reported fault means the motor should be disabled now.
    pub fn on_feedback(&mut self, fault_bits: u8, data: &[u8; 8]) -> bool {
        let raw = protocol::parse_feedback_data(data);
        let m = self.cfg.model;
        let v = m.velocity_range_rad_s();
        let t = m.peak_torque_nm();
        let t = Telemetry {
            motor_id: self.cfg.id,
            fault_code: fault_bits,
            pos_deg: protocol::uint_to_float(raw.pos, -POS_RANGE_RAD, POS_RANGE_RAD).to_degrees(),
            vel_rad: protocol::uint_to_float(raw.vel, -v, v),
            torque_nm: protocol::uint_to_float(raw.torque, -t, t),
            temp_c: raw.temp as f64 / 10.0,
        };
        self.pos_deg = t.pos_deg;
        self.last = Some(t);
        self.enabled && (fault_bits & DISABLE_FAULT_MASK) != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    const HOST: u8 = 0xFD;

    fn cfg(model: Model) -> MotorConfig {
        MotorConfig {
            id: 6,
            name: "test",
            model,
            max_torque_nm: 3.0,
            default_speed_rad: 1.5,
            limit_deg: (-90.0, 90.0),
        }
    }

    fn enabled_motor(model: Model) -> Motor {
        let mut m = Motor::new(cfg(model), HOST);
        m.on_enabled();
        m
    }

    #[test]
    fn telemetry_decode_matches_python() {
        // Python (RS01 ranges): arb fault=4, data = u16be(40000, 33000, 31000, 321)
        let mut m = enabled_motor(Model::Rs01);
        let data = [156, 64, 128, 232, 121, 24, 1, 65];
        let disable = m.on_feedback(4, &data);
        let t = m.telemetry().unwrap();
        assert!((t.pos_deg - 158.9196612497139).abs() < 1e-9);
        assert!((t.vel_rad - 0.3121995880064077).abs() < 1e-9);
        assert!((t.torque_nm - -0.9169909208819718).abs() < 1e-9);
        assert!((t.temp_c - 32.1).abs() < 1e-12);
        assert_eq!(t.fault_code, 4);
        assert!(disable, "overtemp must disable an enabled motor");
    }

    #[test]
    fn decode_uses_per_model_ranges() {
        let data = [128, 0, 255, 255, 255, 255, 0, 0]; // vel and torque at max
        for (model, v, t) in [
            (Model::Rs01, 44.0, 17.0),
            (Model::Rs03, 20.0, 60.0),
            (Model::Rs04, 15.0, 120.0),
            (Model::EduLite05, 50.0, 6.0),
        ] {
            let mut m = enabled_motor(model);
            m.on_feedback(0, &data);
            let tel = m.telemetry().unwrap();
            assert!((tel.vel_rad - v).abs() < 1e-9, "{model:?} vel");
            assert!((tel.torque_nm - t).abs() < 1e-9, "{model:?} torque");
        }
    }

    #[test]
    fn uncalibrated_alone_does_not_disable() {
        let mut m = enabled_motor(Model::Rs01);
        assert!(!m.on_feedback(0b10_0000, &[0; 8]));
        assert!(m.on_feedback(0b00_0001, &[0; 8]));
    }

    #[test]
    fn disabled_motor_never_requests_disable() {
        let mut m = Motor::new(cfg(Model::Rs01), HOST);
        assert!(!m.on_feedback(0b00_0100, &[0; 8]));
    }

    #[test]
    fn trajectory_matches_python() {
        // Golden values from robstride_driver.py: start 10 deg -> 45 deg at 1.5 rad/s.
        let golden: [(f64, [u8; 4], bool); 8] = [
            (0.0, [194, 184, 50, 62], true),
            (0.5, [4, 95, 55, 63], true),
            (1.0, [219, 15, 73, 63], true),
            (5.0, [219, 15, 73, 63], true),
            (5.0, [219, 15, 73, 63], true),
            (5.0, [219, 15, 73, 63], false),
            (5.0, [0, 0, 0, 0], false),
            (5.0, [0, 0, 0, 0], false),
        ];

        let mut m = enabled_motor(Model::Rs01);
        m.pos_deg = 10.0;
        let base = Instant::now();
        m.set_target(45.0, Some(1.5), None, base).unwrap();
        assert!((m.traj.duration_s - 0.639696581552088).abs() < 1e-12);

        for (t, value, moving) in golden {
            let frame = m.update(base + Duration::from_secs_f64(t));
            match frame {
                Some(f) => {
                    assert_eq!(f.id, 0x1200_FD06);
                    assert_eq!(&f.data[..4], &[22, 112, 0, 0]);
                    assert_eq!(&f.data[4..], &value[..], "t={t}");
                }
                None => assert_eq!(value, [0; 4], "t={t}"),
            }
            assert_eq!(m.is_moving(), moving, "t={t}");
        }
    }

    #[test]
    fn rejects_out_of_range_and_disabled() {
        let now = Instant::now();
        let mut m = Motor::new(cfg(Model::Rs01), HOST);
        assert!(matches!(
            m.set_target(10.0, None, None, now),
            Err(Error::NotEnabled(6))
        ));
        m.on_enabled();
        assert!(matches!(
            m.set_target(91.0, None, None, now),
            Err(Error::OutOfRange(_))
        ));
        assert!(matches!(
            m.set_target(f64::NAN, None, None, now),
            Err(Error::Invalid(_))
        ));
        assert!(m.set_target(90.0, None, None, now).is_ok());
    }

    #[test]
    fn torque_is_clamped_to_model_peak() {
        let mut m = Motor::new(cfg(Model::EduLite05), HOST);
        m.set_max_torque(100.0).unwrap();
        assert_eq!(m.max_torque_nm(), 6.0);
        m.set_max_torque(0.0).unwrap();
        assert_eq!(m.max_torque_nm(), MIN_TORQUE_NM);
    }

    #[test]
    fn disable_stops_trajectory() {
        let mut m = enabled_motor(Model::Rs01);
        m.set_target(30.0, None, None, Instant::now()).unwrap();
        assert!(m.is_moving());
        m.on_disabled();
        assert!(!m.is_moving());
        assert!(m.update(Instant::now()).is_none());
    }
}
