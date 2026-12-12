//! Python extension module (`robstride_driver`), a drop-in replacement for the
//! old pure-Python `robstride_driver.py`: `CandleLightBus` and `RobStrideMotor`.
//!
//! Differences from the old module are listed in the repository README.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyFloat};

use crate::arm::{Arm, Timing};
use crate::bus::{AnyBus, SimBus};
use crate::error::Error;
use crate::model::Model;
use crate::motor::{Motor, MotorConfig, Telemetry};
use crate::protocol::{self, Frame};

fn map_err(e: Error) -> PyErr {
    match e {
        Error::Invalid(_)
        | Error::OutOfRange(_)
        | Error::UnknownMotor(_)
        | Error::DuplicateMotor(_) => PyValueError::new_err(e.to_string()),
        _ => PyRuntimeError::new_err(e.to_string()),
    }
}

fn telem_dict<'py>(py: Python<'py>, t: &Telemetry) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("motor_id", t.motor_id)?;
    d.set_item("fault_code", t.fault_code)?;
    d.set_item("fault_str", protocol::fault_string(t.fault_code))?;
    d.set_item("pos_deg", t.pos_deg)?;
    d.set_item("vel_rad", t.vel_rad)?;
    d.set_item("torque_nm", t.torque_nm)?;
    d.set_item("temp_c", t.temp_c)?;
    Ok(d)
}

fn opt_telem<'py>(py: Python<'py>, t: Option<Telemetry>) -> PyResult<Option<Bound<'py, PyDict>>> {
    t.map(|t| telem_dict(py, &t)).transpose()
}

/// Accept ints, floats and numeric strings, like Python's `float()`.
fn to_f64(obj: &Bound<'_, PyAny>) -> PyResult<f64> {
    if let Ok(v) = obj.extract::<f64>() {
        return Ok(v);
    }
    obj.py()
        .get_type::<PyFloat>()
        .call1((obj,))?
        .extract::<f64>()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Backend {
    Usb,
    SocketCan,
    Sim,
}

impl Backend {
    fn parse(s: &str) -> PyResult<Self> {
        match s.to_ascii_lowercase().as_str() {
            "usb" | "gs_usb" => Ok(Backend::Usb),
            "socketcan" => Ok(Backend::SocketCan),
            "sim" => Ok(Backend::Sim),
            other => Err(PyValueError::new_err(format!(
                "unknown backend '{other}' (use 'usb', 'socketcan' or 'sim')"
            ))),
        }
    }

    fn name(self) -> &'static str {
        match self {
            Backend::Usb => "usb",
            Backend::SocketCan => "socketcan",
            Backend::Sim => "sim",
        }
    }
}

struct BusState {
    backend: Backend,
    channel: String,
    arm: Option<Arm<AnyBus>>,
    /// Motors created before the bus was connected.
    pending: Vec<MotorConfig>,
}

impl BusState {
    fn open_bus(&self) -> Result<AnyBus, Error> {
        match self.backend {
            Backend::Sim => Ok(AnyBus::Sim(SimBus::auto())),
            #[cfg(feature = "usb")]
            Backend::Usb => Ok(AnyBus::Usb(crate::bus::GsUsbBus::open()?)),
            #[cfg(not(feature = "usb"))]
            Backend::Usb => Err(Error::Invalid("built without the `usb` feature".into())),
            #[cfg(target_os = "linux")]
            Backend::SocketCan => Ok(AnyBus::SocketCan(crate::bus::SocketCanBus::open(
                &self.channel,
            )?)),
            #[cfg(not(target_os = "linux"))]
            Backend::SocketCan => Err(Error::Invalid(
                "SocketCAN is only available on Linux".into(),
            )),
        }
    }

    fn connect(&mut self) -> Result<(), Error> {
        if self.arm.is_some() {
            return Ok(());
        }
        let mut arm = Arm::new(self.open_bus()?, Timing::hardware());
        for cfg in self.pending.drain(..) {
            arm.add_motor(cfg)?;
        }
        self.arm = Some(arm);
        Ok(())
    }

    /// Dropping the arm disables every motor and releases the adapter.
    fn close(&mut self) {
        self.arm = None;
    }

    fn register(&mut self, cfg: MotorConfig) -> Result<(), Error> {
        if let Some(arm) = &mut self.arm {
            return arm.add_motor(cfg);
        }
        if self.pending.iter().any(|c| c.id == cfg.id) {
            return Err(Error::DuplicateMotor(cfg.id));
        }
        self.pending.push(cfg);
        Ok(())
    }

    fn arm(&mut self) -> Result<&mut Arm<AnyBus>, Error> {
        self.arm.as_mut().ok_or_else(|| {
            Error::NoDevice("bus is not connected (use `with CandleLightBus() as bus:`)".into())
        })
    }
}

type Shared = Arc<Mutex<BusState>>;

fn lock(state: &Shared) -> PyResult<std::sync::MutexGuard<'_, BusState>> {
    state
        .lock()
        .map_err(|_| PyRuntimeError::new_err("driver state is poisoned by an earlier panic"))
}

fn new_state(backend: Option<&str>, channel: &str) -> PyResult<Shared> {
    let name = match backend {
        Some(b) => b.to_string(),
        None => std::env::var("ROBSTRIDE_BACKEND").unwrap_or_else(|_| "usb".to_string()),
    };
    Ok(Arc::new(Mutex::new(BusState {
        backend: Backend::parse(&name)?,
        channel: channel.to_string(),
        arm: None,
        pending: Vec::new(),
    })))
}

/// Connection to the CAN adapter. Use as a context manager.
///
/// `backend` is "usb" (candleLight adapter over libusb, the default),
/// "socketcan" (needs `channel`, e.g. "can0") or "sim" (simulated motors).
/// The `ROBSTRIDE_BACKEND` environment variable sets the default backend.
#[pyclass(name = "CandleLightBus", module = "robstride_driver")]
struct PyBus {
    state: Shared,
}

#[pymethods]
impl PyBus {
    #[new]
    #[pyo3(signature = (backend=None, channel="can0"))]
    fn new(backend: Option<&str>, channel: &str) -> PyResult<Self> {
        Ok(PyBus {
            state: new_state(backend, channel)?,
        })
    }

    fn connect(&self) -> PyResult<()> {
        lock(&self.state)?.connect().map_err(map_err)
    }

    /// Disable all motors and release the adapter.
    fn close(&self) -> PyResult<()> {
        lock(&self.state)?.close();
        Ok(())
    }

    #[getter]
    fn connected(&self) -> PyResult<bool> {
        Ok(lock(&self.state)?.arm.is_some())
    }

    #[getter]
    fn backend(&self) -> PyResult<&'static str> {
        Ok(lock(&self.state)?.backend.name())
    }

    /// Send a raw 29-bit extended frame (diagnostic tools).
    fn send_frame(&self, arb_id: u32, data: Vec<u8>) -> PyResult<()> {
        if arb_id > 0x1FFF_FFFF {
            return Err(PyValueError::new_err("arbitration ID exceeds 29 bits"));
        }
        if data.len() > 8 {
            return Err(PyValueError::new_err("CAN data is at most 8 bytes"));
        }
        let mut padded = [0u8; 8];
        padded[..data.len()].copy_from_slice(&data);
        let mut st = lock(&self.state)?;
        st.arm()
            .map_err(map_err)?
            .send_raw(&Frame {
                id: arb_id,
                data: padded,
            })
            .map_err(map_err)
    }

    /// Next received frame as `(arb_id, data)`, or None on timeout (diagnostic tools).
    #[pyo3(signature = (timeout_ms=2))]
    fn recv_frame<'py>(
        &self,
        py: Python<'py>,
        timeout_ms: u64,
    ) -> PyResult<Option<(u32, Bound<'py, PyBytes>)>> {
        let mut st = lock(&self.state)?;
        let f = st
            .arm()
            .map_err(map_err)?
            .recv_raw(Duration::from_millis(timeout_ms))
            .map_err(map_err)?;
        Ok(f.map(|f| (f.id, PyBytes::new(py, &f.data))))
    }

    /// Read queued feedback and update motor telemetry.
    fn drain_rx(&self) -> PyResult<()> {
        let mut st = lock(&self.state)?;
        st.arm().map_err(map_err)?.poll().map_err(map_err)
    }

    fn __enter__(slf: PyRef<'_, Self>) -> PyResult<PyRef<'_, Self>> {
        lock(&slf.state)?.connect().map_err(map_err)?;
        Ok(slf)
    }

    #[pyo3(signature = (*_args))]
    fn __exit__(&self, _args: &Bound<'_, pyo3::types::PyTuple>) -> PyResult<bool> {
        lock(&self.state)?.close();
        Ok(false)
    }
}

/// One RobStride actuator in position mode.
///
/// `model` is required: "rs-01", "rs-03", "rs-04" or "edulite05". It selects
/// the torque cap range and how feedback is decoded.
#[pyclass(name = "RobStrideMotor", module = "robstride_driver")]
struct PyMotor {
    state: Shared,
    id: u8,
    owns_bus: bool,
}

impl PyMotor {
    fn with_arm<T>(&self, f: impl FnOnce(&mut Arm<AnyBus>) -> Result<T, Error>) -> PyResult<T> {
        let mut st = lock(&self.state)?;
        if self.owns_bus {
            st.connect().map_err(map_err)?;
        }
        let arm = st.arm().map_err(map_err)?;
        let result = f(arm);
        for event in arm.take_events() {
            eprintln!("WARNING: {event}");
        }
        result.map_err(map_err)
    }

    fn read<T>(&self, f: impl FnOnce(&Motor) -> T) -> PyResult<Option<T>> {
        let st = lock(&self.state)?;
        Ok(st.arm.as_ref().and_then(|a| a.motor(self.id)).map(f))
    }

    fn telemetry(&self) -> PyResult<Option<Telemetry>> {
        Ok(self.read(Motor::telemetry)?.flatten())
    }
}

#[pymethods]
impl PyMotor {
    #[new]
    #[pyo3(signature = (motor_id=127, bus=None, model=None, max_torque_nm=3.0, default_speed_rad=1.5, limit_deg=(-90.0, 90.0)))]
    fn new(
        motor_id: u8,
        bus: Option<PyRef<'_, PyBus>>,
        model: Option<&str>,
        max_torque_nm: f64,
        default_speed_rad: f64,
        limit_deg: (f64, f64),
    ) -> PyResult<Self> {
        if !(1..=127).contains(&motor_id) {
            return Err(PyValueError::new_err("motor_id must be 1-127"));
        }
        let model: Model = model
            .ok_or_else(|| {
                PyValueError::new_err(
                    "model is required, e.g. model='rs-03' (rs-01, rs-03, rs-04, edulite05)",
                )
            })?
            .parse()
            .map_err(map_err)?;
        if limit_deg.0 >= limit_deg.1 {
            return Err(PyValueError::new_err(
                "limit_deg must be (min, max) with min < max",
            ));
        }
        let (state, owns_bus) = match bus {
            Some(b) => (b.state.clone(), false),
            None => (new_state(None, "can0")?, true),
        };
        let cfg = MotorConfig {
            id: motor_id,
            name: "python",
            model,
            max_torque_nm,
            default_speed_rad,
            limit_deg,
        };
        lock(&state)?.register(cfg).map_err(map_err)?;
        Ok(PyMotor {
            state,
            id: motor_id,
            owns_bus,
        })
    }

    #[getter]
    fn motor_id(&self) -> u8 {
        self.id
    }

    #[getter]
    fn model(&self) -> PyResult<Option<&'static str>> {
        self.read(|m| m.config().model.name())
    }

    #[getter]
    fn current_pos_deg(&self) -> PyResult<f64> {
        Ok(self.read(Motor::pos_deg)?.unwrap_or(0.0))
    }

    #[getter]
    fn target_deg(&self) -> PyResult<f64> {
        Ok(self.read(Motor::target_deg)?.unwrap_or(0.0))
    }

    #[getter]
    fn max_torque_nm(&self) -> PyResult<f64> {
        Ok(self.read(Motor::max_torque_nm)?.unwrap_or(0.0))
    }

    #[getter]
    fn default_speed_rad(&self) -> PyResult<f64> {
        Ok(self.read(Motor::default_speed_rad)?.unwrap_or(0.0))
    }

    #[getter]
    fn is_moving(&self) -> PyResult<bool> {
        Ok(self.read(Motor::is_moving)?.unwrap_or(false))
    }

    #[getter]
    fn is_enabled(&self) -> PyResult<bool> {
        Ok(self.read(Motor::is_enabled)?.unwrap_or(false))
    }

    /// Latest telemetry as a dict, or None before the first feedback frame.
    #[getter]
    fn last_telemetry<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        opt_telem(py, self.telemetry()?)
    }

    /// Position mode, enable, speed and torque limits, then hold position.
    /// Raises RuntimeError if the motor does not answer.
    fn init_motor<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let id = self.id;
        self.with_arm(|a| a.init_motor(id))?;
        opt_telem(py, self.telemetry()?)
    }

    fn enable<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let id = self.id;
        self.with_arm(|a| a.enable(id))?;
        opt_telem(py, self.telemetry()?)
    }

    /// Disable the motor and stop any move. Never raises.
    fn disable<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let id = self.id;
        let _ = self.with_arm(|a| a.disable(id));
        opt_telem(py, self.telemetry()?)
    }

    fn set_zero_position<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let id = self.id;
        self.with_arm(|a| a.zero(id))?;
        opt_telem(py, self.telemetry()?)
    }

    /// Clamped to [0.1 Nm, the model's peak torque].
    fn set_max_torque<'py>(
        &self,
        py: Python<'py>,
        torque_nm: f64,
    ) -> PyResult<Option<Bound<'py, PyDict>>> {
        let id = self.id;
        self.with_arm(|a| a.set_max_torque(id, torque_nm))?;
        opt_telem(py, self.telemetry()?)
    }

    fn set_default_speed(&self, speed_rad: f64) -> PyResult<()> {
        let id = self.id;
        self.with_arm(|a| a.set_default_speed(id, speed_rad).map(|_| ()))
    }

    /// Start a smooth move to `target_deg`. Raises ValueError outside the
    /// joint limits (the old driver silently clamped).
    #[pyo3(signature = (target_deg, speed_rad=None, trajectory_duration=None))]
    fn set_target(
        &self,
        target_deg: &Bound<'_, PyAny>,
        speed_rad: Option<f64>,
        trajectory_duration: Option<f64>,
    ) -> PyResult<()> {
        let id = self.id;
        let deg = to_f64(target_deg)?;
        self.with_arm(|a| a.set_target(id, deg, speed_rad, trajectory_duration, Instant::now()))
    }

    /// Send the next waypoint of an active move. Call every ~40 ms.
    fn update<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let id = self.id;
        self.with_arm(|a| a.update_motor(id, Instant::now()))?;
        opt_telem(py, self.telemetry()?)
    }

    /// Re-assert the current setpoint and return fresh telemetry.
    fn get_telemetry<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let id = self.id;
        let t = self.with_arm(|a| a.status(id))?;
        opt_telem(py, t)
    }

    /// Disable the motor; also releases the adapter if this motor created it.
    fn close(&self) -> PyResult<()> {
        let mut st = lock(&self.state)?;
        if let Some(arm) = st.arm.as_mut() {
            let _ = arm.disable(self.id);
        }
        if self.owns_bus {
            st.close();
        }
        Ok(())
    }

    fn __enter__<'py>(slf: PyRef<'py, Self>, py: Python<'py>) -> PyResult<PyRef<'py, Self>> {
        slf.init_motor(py)?;
        Ok(slf)
    }

    #[pyo3(signature = (*_args))]
    fn __exit__(&self, _args: &Bound<'_, pyo3::types::PyTuple>) -> PyResult<bool> {
        self.close()?;
        Ok(false)
    }
}

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<PyBus>()?;
    m.add_class::<PyMotor>()?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}
