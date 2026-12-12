//! Owns the bus and all motors; does the sequencing and routes feedback.

use std::thread::sleep;
use std::time::{Duration, Instant};

use crate::bus::CanBus;
use crate::error::{Error, Result};
use crate::motor::{Motor, MotorConfig, Telemetry};
use crate::protocol::{self, CommType, Frame, DEFAULT_MASTER_ID};

/// Upper bound on frames handled in one drain, so a chatty bus can't stall the loop.
const MAX_DRAIN_FRAMES: usize = 64;

#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// Wait between a command and reading its reply.
    pub settle: Duration,
    /// Per-read timeout while draining.
    pub drain: Duration,
    pub after_mode: Duration,
    pub enable_wait: Duration,
    pub after_enable: Duration,
    pub after_limit_spd: Duration,
    pub after_limit_torque: Duration,
    pub after_disable_for_zero: Duration,
    pub after_zero: Duration,
}

impl Timing {
    /// Delays used on real hardware (same as the Python driver).
    pub fn hardware() -> Self {
        let ms = Duration::from_millis;
        Timing {
            settle: ms(3),
            drain: ms(2),
            after_mode: ms(30),
            enable_wait: ms(50),
            after_enable: ms(30),
            after_limit_spd: ms(20),
            after_limit_torque: ms(20),
            after_disable_for_zero: ms(50),
            after_zero: ms(100),
        }
    }

    /// No delays (tests).
    pub fn instant() -> Self {
        let z = Duration::ZERO;
        Timing {
            settle: z,
            drain: z,
            after_mode: z,
            enable_wait: z,
            after_enable: z,
            after_limit_spd: z,
            after_limit_torque: z,
            after_disable_for_zero: z,
            after_zero: z,
        }
    }
}

pub struct Arm<B: CanBus> {
    bus: B,
    motors: Vec<Motor>,
    host: u8,
    timing: Timing,
    /// (motor id, fault bits) seen on enabled motors, waiting to be disabled.
    pending_faults: Vec<(u8, u8)>,
    events: Vec<String>,
}

impl<B: CanBus> Arm<B> {
    pub fn new(bus: B, timing: Timing) -> Self {
        Arm {
            bus,
            motors: Vec::new(),
            host: DEFAULT_MASTER_ID,
            timing,
            pending_faults: Vec::new(),
            events: Vec::new(),
        }
    }

    pub fn add_motor(&mut self, cfg: MotorConfig) -> Result<()> {
        if self.motors.iter().any(|m| m.id() == cfg.id) {
            return Err(Error::DuplicateMotor(cfg.id));
        }
        self.motors.push(Motor::new(cfg, self.host));
        Ok(())
    }

    pub fn motors(&self) -> &[Motor] {
        &self.motors
    }

    pub fn motor(&self, id: u8) -> Option<&Motor> {
        self.motors.iter().find(|m| m.id() == id)
    }

    pub fn any_moving(&self) -> bool {
        self.motors.iter().any(Motor::is_moving)
    }

    /// Messages (e.g. automatic fault shutdowns) since the last call.
    pub fn take_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }

    #[cfg(test)]
    pub(crate) fn bus(&self) -> &B {
        &self.bus
    }

    fn index(&self, id: u8) -> Result<usize> {
        self.motors
            .iter()
            .position(|m| m.id() == id)
            .ok_or(Error::UnknownMotor(id))
    }

    // ---- bus plumbing ----------------------------------------------------

    fn exchange(&mut self, frame: Frame, wait: Duration) -> Result<()> {
        self.bus.send(&frame)?;
        sleep(wait);
        self.drain()?;
        self.handle_faults()
    }

    fn drain(&mut self) -> Result<()> {
        for _ in 0..MAX_DRAIN_FRAMES {
            match self.bus.recv(self.timing.drain)? {
                Some(f) => self.dispatch(&f),
                None => break,
            }
        }
        Ok(())
    }

    fn dispatch(&mut self, f: &Frame) {
        let id = protocol::parse_feedback_id(f.id);
        if id.comm_type != CommType::Feedback as u8 {
            return;
        }
        if let Some(m) = self.motors.iter_mut().find(|m| m.id() == id.motor_id) {
            if m.on_feedback(id.fault, &f.data) {
                self.pending_faults.push((id.motor_id, id.fault));
            }
        }
    }

    fn handle_faults(&mut self) -> Result<()> {
        while let Some((id, fault)) = self.pending_faults.pop() {
            if let Some(m) = self.motors.iter_mut().find(|m| m.id() == id) {
                m.on_disabled();
            }
            self.events.push(format!(
                "motor {id} reported fault {}; disabled",
                protocol::fault_string(fault)
            ));
            self.bus.send(&protocol::frame_disable(self.host, id))?;
            self.drain()?;
        }
        Ok(())
    }

    // ---- motor operations ------------------------------------------------

    /// Enable and wait for the motor's feedback. If it never answers, disable
    /// it again and fail rather than holding an unknown position.
    fn enable_checked(&mut self, idx: usize) -> Result<()> {
        self.motors[idx].forget_telemetry();
        let f = self.motors[idx].frame_enable();
        self.exchange(f, self.timing.enable_wait)?;
        self.motors[idx].on_enabled();
        if self.motors[idx].telemetry().is_none() {
            let id = self.motors[idx].id();
            let f = self.motors[idx].frame_disable();
            self.motors[idx].on_disabled();
            let _ = self.bus.send(&f);
            return Err(Error::Bus(format!(
                "motor {id} did not answer the enable command; check power, wiring, ID and bus speed"
            )));
        }
        Ok(())
    }

    /// Position mode, enable, speed and torque limits, then hold the current position.
    pub fn init_motor(&mut self, id: u8) -> Result<()> {
        let idx = self.index(id)?;
        let t = self.timing;

        let f = self.motors[idx].frame_run_mode_position();
        self.exchange(f, t.settle)?;
        sleep(t.after_mode);

        self.enable_checked(idx)?;
        sleep(t.after_enable);

        let f = self.motors[idx].frame_limit_spd();
        self.exchange(f, t.settle)?;
        sleep(t.after_limit_spd);

        let f = self.motors[idx].frame_limit_torque();
        self.exchange(f, t.settle)?;
        sleep(t.after_limit_torque);

        self.motors[idx].sync_target();
        let f = self.motors[idx].frame_hold();
        self.exchange(f, t.settle)
    }

    pub fn init_all(&mut self) -> Result<()> {
        let ids: Vec<u8> = self.motors.iter().map(Motor::id).collect();
        for id in ids {
            self.init_motor(id)?;
        }
        Ok(())
    }

    /// `duration_s` overrides the speed-derived trajectory time when positive.
    pub fn set_target(
        &mut self,
        id: u8,
        deg: f64,
        speed: Option<f64>,
        duration_s: Option<f64>,
        now: Instant,
    ) -> Result<()> {
        let idx = self.index(id)?;
        self.motors[idx].set_target(deg, speed, duration_s, now)
    }

    pub fn set_default_speed(&mut self, id: u8, speed_rad: f64) -> Result<f64> {
        let idx = self.index(id)?;
        self.motors[idx].set_default_speed(speed_rad)?;
        Ok(self.motors[idx].default_speed_rad())
    }

    /// Returns the torque limit actually applied (after clamping).
    pub fn set_max_torque(&mut self, id: u8, nm: f64) -> Result<f64> {
        let idx = self.index(id)?;
        let f = self.motors[idx].set_max_torque(nm)?;
        if self.motors[idx].is_enabled() {
            self.exchange(f, self.timing.settle)?;
        }
        Ok(self.motors[idx].max_torque_nm())
    }

    /// Re-assert the setpoint and return fresh telemetry. A disabled motor is
    /// not commanded; its last telemetry is returned.
    pub fn status(&mut self, id: u8) -> Result<Option<Telemetry>> {
        let idx = self.index(id)?;
        if self.motors[idx].is_enabled() {
            let f = self.motors[idx].frame_hold();
            self.exchange(f, self.timing.settle)?;
        }
        Ok(self.motors[idx].telemetry())
    }

    /// Save the current mechanical angle as zero.
    pub fn zero(&mut self, id: u8) -> Result<()> {
        let idx = self.index(id)?;
        let t = self.timing;

        let f = self.motors[idx].frame_disable();
        self.exchange(f, t.settle)?;
        self.motors[idx].on_disabled();
        sleep(t.after_disable_for_zero);

        let f = self.motors[idx].frame_zero();
        self.exchange(f, t.settle)?;
        sleep(t.after_zero);

        self.enable_checked(idx)
    }

    /// Enable one motor (fails if it does not answer).
    pub fn enable(&mut self, id: u8) -> Result<()> {
        let idx = self.index(id)?;
        self.enable_checked(idx)
    }

    /// Disable one motor and stop its trajectory.
    pub fn disable(&mut self, id: u8) -> Result<()> {
        let idx = self.index(id)?;
        let f = self.motors[idx].frame_disable();
        self.motors[idx].on_disabled();
        self.exchange(f, self.timing.settle)
    }

    /// Send the next setpoint of one motor, if it is moving.
    pub fn update_motor(&mut self, id: u8, now: Instant) -> Result<()> {
        let idx = self.index(id)?;
        if let Some(f) = self.motors[idx].update(now) {
            self.exchange(f, self.timing.settle)?;
        }
        Ok(())
    }

    /// Read and route any queued feedback without sending anything.
    pub fn poll(&mut self) -> Result<()> {
        self.drain()?;
        self.handle_faults()
    }

    /// Send an arbitrary frame (diagnostic tools). Does not touch motor state.
    pub fn send_raw(&mut self, frame: &Frame) -> Result<()> {
        self.bus.send(frame)
    }

    /// Read one frame of any type (diagnostic tools). Bypasses motor routing.
    pub fn recv_raw(&mut self, timeout: Duration) -> Result<Option<Frame>> {
        self.bus.recv(timeout)
    }

    /// Send the next setpoint of every moving motor.
    pub fn update(&mut self, now: Instant) -> Result<()> {
        let frames: Vec<Frame> = self
            .motors
            .iter_mut()
            .filter_map(|m| m.update(now))
            .collect();
        for f in frames {
            self.exchange(f, self.timing.settle)?;
        }
        Ok(())
    }

    /// Best-effort disable of every motor. Never fails.
    pub fn disable_all(&mut self) {
        for i in 0..self.motors.len() {
            let f = self.motors[i].frame_disable();
            self.motors[i].on_disabled();
            let _ = self.bus.send(&f);
        }
        let _ = self.drain();
    }
}

impl<B: CanBus> Drop for Arm<B> {
    fn drop(&mut self) {
        self.disable_all();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::MockBus;
    use crate::model::Model;

    const FB_ZERO_ISH: [u8; 8] = [128, 0, 128, 0, 128, 0, 1, 65];

    fn cfg(id: u8, model: Model) -> MotorConfig {
        MotorConfig {
            id,
            name: "t",
            model,
            max_torque_nm: 3.0,
            default_speed_rad: 1.5,
            limit_deg: (-90.0, 90.0),
        }
    }

    fn arm_with(bus: MockBus) -> Arm<MockBus> {
        let mut arm = Arm::new(bus, Timing::instant());
        arm.add_motor(cfg(6, Model::Rs01)).unwrap();
        arm
    }

    #[test]
    fn init_sequence_matches_python() {
        let bus = MockBus::new().with_replying_motor(6, FB_ZERO_ISH, 0);
        let mut arm = arm_with(bus);
        arm.init_motor(6).unwrap();

        let sent = &arm.bus().sent;
        // Python init_motor() on ID 6: mode, enable, limit_spd, limit_torque, hold.
        let expected: [(u32, [u8; 8]); 4] = [
            (0x1200_FD06, [5, 112, 0, 0, 1, 0, 0, 0]),
            (0x0300_FD06, [0; 8]),
            (0x1200_FD06, [23, 112, 0, 0, 0, 0, 32, 65]),
            (0x1200_FD06, [11, 112, 0, 0, 0, 0, 64, 64]),
        ];
        assert_eq!(sent.len(), 5);
        for (f, (id, data)) in sent.iter().zip(expected) {
            assert_eq!((f.id, f.data), (id, data));
        }
        // Last frame is a loc_ref write (index 0x7016, little-endian bytes 22, 112).
        assert_eq!(sent[4].id, 0x1200_FD06);
        assert_eq!(&sent[4].data[..4], &[22, 112, 0, 0]);
        assert!(arm.motor(6).unwrap().is_enabled());
    }

    #[test]
    fn init_aborts_if_motor_is_silent() {
        let mut arm = arm_with(MockBus::new());
        let err = arm.init_motor(6).unwrap_err();
        assert!(matches!(err, Error::Bus(_)));
        assert!(!arm.motor(6).unwrap().is_enabled());
        // The last frame sent must be a disable, and no setpoint was ever written.
        let sent = &arm.bus().sent;
        assert_eq!(sent.last().unwrap().id, 0x0400_FD06);
        assert!(!sent.iter().any(|f| f.data[0] == 22 && f.data[1] == 112));
    }

    #[test]
    fn disable_and_zero_match_python() {
        let bus = MockBus::new().with_replying_motor(6, FB_ZERO_ISH, 0);
        let mut arm = arm_with(bus);
        arm.init_motor(6).unwrap();
        arm.bus.sent.clear();
        arm.zero(6).unwrap();
        let sent = &arm.bus().sent;
        // Python set_zero_position(): disable, zero, enable.
        assert_eq!(sent[0].id, 0x0400_FD06);
        assert_eq!(
            (sent[1].id, sent[1].data),
            (0x0600_FD06, [1, 0, 0, 0, 0, 0, 0, 0])
        );
        assert_eq!(sent[2].id, 0x0300_FD06);
        assert_eq!(sent.len(), 3);
    }

    #[test]
    fn set_max_torque_matches_python() {
        let bus = MockBus::new().with_replying_motor(6, FB_ZERO_ISH, 0);
        let mut arm = arm_with(bus);
        arm.init_motor(6).unwrap();
        arm.bus.sent.clear();
        assert_eq!(arm.set_max_torque(6, 2.5).unwrap(), 2.5);
        let f = arm.bus().sent[0];
        assert_eq!((f.id, f.data), (0x1200_FD06, [11, 112, 0, 0, 0, 0, 32, 64]));
    }

    #[test]
    fn fault_disables_motor_and_stops_move() {
        let bus = MockBus::new().with_replying_motor(6, FB_ZERO_ISH, 0);
        let mut arm = arm_with(bus);
        arm.init_motor(6).unwrap();
        arm.set_target(6, 30.0, None, None, Instant::now()).unwrap();
        assert!(arm.any_moving());

        // The motor now answers with an overcurrent fault.
        arm.bus.replies[0].2 = 0b00_0010;
        arm.update(Instant::now()).unwrap();

        assert!(!arm.motor(6).unwrap().is_enabled());
        assert!(!arm.any_moving());
        assert_eq!(arm.bus().sent.last().unwrap().id, 0x0400_FD06);
        let events = arm.take_events();
        assert_eq!(events.len(), 1);
        assert!(events[0].contains("OVERCURRENT"));
    }

    #[test]
    fn feedback_is_routed_by_motor_id() {
        let mut bus = MockBus::new().with_replying_motor(6, FB_ZERO_ISH, 0);
        bus.replies.push((7, FB_ZERO_ISH, 0));
        let mut arm = Arm::new(bus, Timing::instant());
        arm.add_motor(cfg(6, Model::Rs01)).unwrap();
        arm.add_motor(cfg(7, Model::EduLite05)).unwrap();
        arm.init_all().unwrap();
        assert!(arm.motor(6).unwrap().telemetry().is_some());
        assert!(arm.motor(7).unwrap().telemetry().is_some());
        // Same raw torque bytes decode against each model's own range.
        let t6 = arm.motor(6).unwrap().telemetry().unwrap().torque_nm;
        let t7 = arm.motor(7).unwrap().telemetry().unwrap().torque_nm;
        assert!(t6.abs() < 17.0 / 30000.0 + 1e-3 && t7.abs() < 6.0 / 30000.0 + 1e-3);
    }

    #[test]
    fn drop_disables_every_motor() {
        let mut bus = MockBus::new().with_replying_motor(6, FB_ZERO_ISH, 0);
        bus.replies.push((7, FB_ZERO_ISH, 0));
        let sent_after;
        {
            let mut arm = Arm::new(bus, Timing::instant());
            arm.add_motor(cfg(6, Model::Rs01)).unwrap();
            arm.add_motor(cfg(7, Model::EduLite05)).unwrap();
            arm.disable_all();
            sent_after = arm.bus().sent.clone();
        }
        let ids: Vec<u32> = sent_after.iter().map(|f| f.id).collect();
        assert_eq!(ids, vec![0x0400_FD06, 0x0400_FD07]);
    }

    #[test]
    fn duplicate_and_unknown_ids() {
        let mut arm = arm_with(MockBus::new());
        assert!(matches!(
            arm.add_motor(cfg(6, Model::Rs01)),
            Err(Error::DuplicateMotor(6))
        ));
        assert!(matches!(arm.init_motor(99), Err(Error::UnknownMotor(99))));
    }
}
