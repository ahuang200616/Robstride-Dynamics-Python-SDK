//! CAN backends. Everything above this layer only needs `CanBus`.

use std::collections::VecDeque;
use std::time::Duration;

use crate::error::{Error, Result};
use crate::protocol::Frame;

/// Minimal CAN interface used by the controller.
///
/// `recv` returns only extended-ID data frames with at least 8 data bytes
/// (anything else is skipped by the backend), or `None` on timeout.
pub trait CanBus {
    fn send(&mut self, frame: &Frame) -> Result<()>;
    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>>;
}

// ---------------------------------------------------------------------------
// Mock bus (tests and dry runs)
// ---------------------------------------------------------------------------

/// In-memory bus. Records everything sent; optionally answers every frame
/// addressed to a motor with a feedback frame, like a real motor would.
#[derive(Default)]
pub struct MockBus {
    pub sent: Vec<Frame>,
    pub inbox: VecDeque<Frame>,
    /// Motor IDs that auto-reply (feedback data, fault bits).
    pub replies: Vec<(u8, [u8; 8], u8)>,
}

impl MockBus {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_replying_motor(mut self, motor_id: u8, data: [u8; 8], fault: u8) -> Self {
        self.replies.push((motor_id, data, fault));
        self
    }

    pub fn feedback_frame(motor_id: u8, host: u8, data: [u8; 8], fault: u8) -> Frame {
        Frame {
            id: (2u32 << 24) | ((fault as u32) << 16) | ((motor_id as u32) << 8) | host as u32,
            data,
        }
    }
}

impl CanBus for MockBus {
    fn send(&mut self, frame: &Frame) -> Result<()> {
        self.sent.push(*frame);
        let motor = (frame.id & 0xFF) as u8;
        let host = ((frame.id >> 8) & 0xFF) as u8;
        if let Some((_, data, fault)) = self.replies.iter().find(|(id, _, _)| *id == motor) {
            self.inbox
                .push_back(MockBus::feedback_frame(motor, host, *data, *fault));
        }
        Ok(())
    }

    fn recv(&mut self, _timeout: Duration) -> Result<Option<Frame>> {
        Ok(self.inbox.pop_front())
    }
}

// ---------------------------------------------------------------------------
// Simulated motors (--dry-run)
// ---------------------------------------------------------------------------

/// Pretends to be motors: remembers each motor's last position setpoint and
/// reports it back as feedback. Lets the controller run with no hardware.
pub struct SimBus {
    motors: Vec<(u8, f32)>, // (id, position in rad)
    inbox: VecDeque<Frame>,
    /// Create a motor the first time a frame is addressed to it.
    auto: bool,
}

impl SimBus {
    pub fn new(ids: &[u8]) -> Self {
        SimBus {
            motors: ids.iter().map(|&i| (i, 0.0)).collect(),
            inbox: VecDeque::new(),
            auto: false,
        }
    }

    /// Every motor ID answers.
    pub fn auto() -> Self {
        SimBus {
            motors: Vec::new(),
            inbox: VecDeque::new(),
            auto: true,
        }
    }
}

impl CanBus for SimBus {
    fn send(&mut self, frame: &Frame) -> Result<()> {
        let motor = (frame.id & 0xFF) as u8;
        let host = ((frame.id >> 8) & 0xFF) as u8;
        let comm = ((frame.id >> 24) & 0x1F) as u8;
        if self.auto && !self.motors.iter().any(|(id, _)| *id == motor) {
            self.motors.push((motor, 0.0));
        }
        let Some(m) = self.motors.iter_mut().find(|(id, _)| *id == motor) else {
            return Ok(()); // nobody home: no reply, like a real bus
        };
        match comm {
            0x12 if u16::from_le_bytes([frame.data[0], frame.data[1]])
                == crate::protocol::param::LOC_REF =>
            {
                m.1 = f32::from_le_bytes([
                    frame.data[4],
                    frame.data[5],
                    frame.data[6],
                    frame.data[7],
                ]);
            }
            0x06 => m.1 = 0.0,
            _ => {}
        }
        let span = 8.0 * std::f64::consts::PI;
        let raw = (((m.1 as f64 + span / 2.0) / span) * 65535.0)
            .round()
            .clamp(0.0, 65535.0) as u16;
        let mut data = [0u8; 8];
        data[0..2].copy_from_slice(&raw.to_be_bytes());
        data[2..4].copy_from_slice(&32768u16.to_be_bytes());
        data[4..6].copy_from_slice(&32768u16.to_be_bytes());
        data[6..8].copy_from_slice(&250u16.to_be_bytes());
        self.inbox
            .push_back(MockBus::feedback_frame(motor, host, data, 0));
        Ok(())
    }

    fn recv(&mut self, _timeout: Duration) -> Result<Option<Frame>> {
        Ok(self.inbox.pop_front())
    }
}

// ---------------------------------------------------------------------------
// SocketCAN
// ---------------------------------------------------------------------------

#[cfg(target_os = "linux")]
pub use socketcan_bus::SocketCanBus;

#[cfg(target_os = "linux")]
mod socketcan_bus {
    use super::*;
    use socketcan::{CanFrame, CanSocket, EmbeddedFrame, ExtendedId, Id, Socket};
    use std::io::ErrorKind;
    use std::time::Instant;

    pub struct SocketCanBus {
        sock: CanSocket,
        iface: String,
    }

    impl SocketCanBus {
        /// The interface must already be up at 1 Mbit/s:
        /// `sudo ip link set can0 up type can bitrate 1000000`.
        pub fn open(iface: &str) -> Result<Self> {
            let sock = CanSocket::open(iface)
                .map_err(|e| Error::NoDevice(format!("cannot open {iface}: {e}")))?;
            Ok(SocketCanBus {
                sock,
                iface: iface.to_string(),
            })
        }
    }

    impl CanBus for SocketCanBus {
        fn send(&mut self, frame: &Frame) -> Result<()> {
            let id = ExtendedId::new(frame.id).ok_or_else(|| {
                Error::Invalid(format!("CAN ID 0x{:X} exceeds 29 bits", frame.id))
            })?;
            let f = CanFrame::new(id, &frame.data)
                .ok_or_else(|| Error::Invalid("could not build CAN frame".into()))?;
            self.sock.write_frame(&f).map_err(|e| {
                Error::Bus(format!(
                    "write to {} failed: {e} (is it up? sudo ip link set {} up type can bitrate 1000000)",
                    self.iface, self.iface
                ))
            })
        }

        fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>> {
            let deadline = Instant::now() + timeout;
            loop {
                let remaining = deadline
                    .saturating_duration_since(Instant::now())
                    .max(Duration::from_millis(1));
                match self.sock.read_frame_timeout(remaining) {
                    Ok(CanFrame::Data(f)) => {
                        if let Id::Extended(e) = f.id() {
                            let d = f.data();
                            if d.len() >= 8 {
                                let mut data = [0u8; 8];
                                data.copy_from_slice(&d[..8]);
                                return Ok(Some(Frame {
                                    id: e.as_raw(),
                                    data,
                                }));
                            }
                        }
                    }
                    Ok(_) => {} // remote / error frames: ignore
                    Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock) => {
                        return Ok(None);
                    }
                    Err(e) => {
                        return Err(Error::Bus(format!("read from {} failed: {e}", self.iface)))
                    }
                }
                if Instant::now() >= deadline {
                    return Ok(None);
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// candleLight / gs_usb over libusb (no kernel module, no can0)
// ---------------------------------------------------------------------------

#[cfg(feature = "usb")]
pub use usb_bus::GsUsbBus;

#[cfg(feature = "usb")]
mod usb_bus {
    use super::*;
    use rusb::{DeviceHandle, GlobalContext};
    use std::thread::sleep;

    const VENDOR_ID: u16 = 0x1D50;
    const PRODUCT_ID: u16 = 0x606F;
    const EP_OUT: u8 = 0x02;
    const EP_IN: u8 = 0x81;
    const REQ_HOST_FORMAT: u8 = 0;
    const REQ_BITTIMING: u8 = 1;
    const REQ_MODE: u8 = 2;
    const MODE_RESET: u32 = 0;
    const MODE_START: u32 = 1;
    const CAN_EFF_FLAG: u32 = 0x8000_0000;
    const CAN_ERR_FLAG: u32 = 0x2000_0000;
    const REQUEST_TYPE_OUT: u8 = 0x41; // host-to-device | vendor | interface
    const FRAME_LEN: usize = 20;

    pub struct GsUsbBus {
        handle: DeviceHandle<GlobalContext>,
        rx: VecDeque<Frame>,
    }

    fn usb_err(what: &str, e: rusb::Error) -> Error {
        Error::Bus(format!("{what}: {e}"))
    }

    impl GsUsbBus {
        /// Open the first 1d50:606f adapter and start it at 1 Mbit/s
        /// (48 MHz clock: brp 3, 1 + 1 + 12 + 2 time quanta).
        pub fn open() -> Result<Self> {
            let handle =
                rusb::open_device_with_vid_pid(VENDOR_ID, PRODUCT_ID).ok_or_else(|| {
                    Error::NoDevice("candleLight adapter (1d50:606f) not found".into())
                })?;
            // Detach gs_usb while we own the device; libusb reattaches on release.
            let _ = handle.set_auto_detach_kernel_driver(true);
            handle
                .claim_interface(0)
                .map_err(|e| usb_err("claim interface 0", e))?;

            let mut bus = GsUsbBus {
                handle,
                rx: VecDeque::new(),
            };
            let t = Duration::from_millis(500);

            bus.ctrl(REQ_MODE, &mode_payload(MODE_RESET), t, "reset")?;
            sleep(Duration::from_millis(50));
            bus.ctrl(
                REQ_HOST_FORMAT,
                &0x0000_BEEFu32.to_le_bytes(),
                t,
                "host format",
            )?;

            let mut timing = Vec::with_capacity(20);
            for v in [1u32, 12, 2, 1, 3] {
                timing.extend_from_slice(&v.to_le_bytes());
            }
            bus.ctrl(REQ_BITTIMING, &timing, t, "bit timing")?;
            bus.ctrl(REQ_MODE, &mode_payload(MODE_START), t, "start")?;
            sleep(Duration::from_millis(50));

            // Drop anything queued before we started.
            while bus.recv(Duration::from_millis(2))?.is_some() {}
            Ok(bus)
        }

        fn ctrl(&self, request: u8, payload: &[u8], t: Duration, what: &str) -> Result<()> {
            self.handle
                .write_control(REQUEST_TYPE_OUT, request, 0, 0, payload, t)
                .map(|_| ())
                .map_err(|e| usb_err(what, e))
        }
    }

    fn mode_payload(mode: u32) -> [u8; 8] {
        let mut p = [0u8; 8];
        p[..4].copy_from_slice(&mode.to_le_bytes());
        p
    }

    impl CanBus for GsUsbBus {
        fn send(&mut self, frame: &Frame) -> Result<()> {
            let mut pkt = [0u8; FRAME_LEN];
            pkt[0..4].copy_from_slice(&1u32.to_le_bytes()); // echo id
            pkt[4..8].copy_from_slice(&(frame.id | CAN_EFF_FLAG).to_le_bytes());
            pkt[8] = 8; // dlc
            pkt[12..20].copy_from_slice(&frame.data);
            self.handle
                .write_bulk(EP_OUT, &pkt, Duration::from_millis(200))
                .map(|_| ())
                .map_err(|e| usb_err("bulk write", e))
        }

        fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>> {
            if let Some(f) = self.rx.pop_front() {
                return Ok(Some(f));
            }
            let mut buf = [0u8; 64];
            let n =
                match self
                    .handle
                    .read_bulk(EP_IN, &mut buf, timeout.max(Duration::from_millis(1)))
                {
                    Ok(n) => n,
                    Err(rusb::Error::Timeout) => return Ok(None),
                    Err(e) => return Err(usb_err("bulk read", e)),
                };
            for chunk in buf[..n].chunks_exact(FRAME_LEN) {
                let echo = u32::from_le_bytes(chunk[0..4].try_into().unwrap());
                let can_id = u32::from_le_bytes(chunk[4..8].try_into().unwrap());
                let dlc = chunk[8];
                // Skip TX echoes, error frames, standard IDs and short frames.
                if echo != 0xFFFF_FFFF
                    || can_id & CAN_ERR_FLAG != 0
                    || can_id & CAN_EFF_FLAG == 0
                    || dlc < 8
                {
                    continue;
                }
                let mut data = [0u8; 8];
                data.copy_from_slice(&chunk[12..20]);
                self.rx.push_back(Frame {
                    id: can_id & 0x1FFF_FFFF,
                    data,
                });
            }
            Ok(self.rx.pop_front())
        }
    }

    impl Drop for GsUsbBus {
        fn drop(&mut self) {
            let _ = self.ctrl(
                REQ_MODE,
                &mode_payload(MODE_RESET),
                Duration::from_millis(500),
                "reset",
            );
            let _ = self.handle.release_interface(0);
        }
    }
}

// ---------------------------------------------------------------------------
// Runtime backend selection
// ---------------------------------------------------------------------------

pub enum AnyBus {
    Sim(SimBus),
    #[cfg(target_os = "linux")]
    SocketCan(SocketCanBus),
    #[cfg(feature = "usb")]
    Usb(GsUsbBus),
}

impl CanBus for AnyBus {
    fn send(&mut self, frame: &Frame) -> Result<()> {
        match self {
            AnyBus::Sim(b) => b.send(frame),
            #[cfg(target_os = "linux")]
            AnyBus::SocketCan(b) => b.send(frame),
            #[cfg(feature = "usb")]
            AnyBus::Usb(b) => b.send(frame),
            #[allow(unreachable_patterns)]
            _ => {
                let _ = frame;
                Err(Error::NoDevice("no CAN backend compiled in".into()))
            }
        }
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>> {
        match self {
            AnyBus::Sim(b) => b.recv(timeout),
            #[cfg(target_os = "linux")]
            AnyBus::SocketCan(b) => b.recv(timeout),
            #[cfg(feature = "usb")]
            AnyBus::Usb(b) => b.recv(timeout),
            #[allow(unreachable_patterns)]
            _ => {
                let _ = timeout;
                Err(Error::NoDevice("no CAN backend compiled in".into()))
            }
        }
    }
}
