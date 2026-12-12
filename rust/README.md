# Robstride Dynamics Rust Controller

The CAN driver that `main.py` in the parent repository uses, plus a standalone interactive
controller. It replaces the former `robstride_driver.py`. Everything else (scan scripts,
experiments) stays in Python.

## Layout

- `src/protocol.rs`: frame encoding and decoding. Pure functions.
- `src/model.rs`: per-model torque and velocity limits (RS01, RS03, RS04, EduLite 05).
- `src/motor.rs`: one motor's state machine: trajectory, limits, fault handling. No I/O.
- `src/arm.rs`: owns the bus and the motors; sequencing and feedback routing.
- `src/bus.rs`: CAN backends: SocketCAN, direct candleLight over USB, and a simulator.
- `src/config.rs`: the arm's motor table. Edit this when the hardware changes.
- `src/cli.rs`, `src/main.rs`: the standalone interactive controller (`robstride-rs`).
- `src/python.rs`, `python/robstride_driver/`, `pyproject.toml`: Python bindings built with maturin; exposes `CandleLightBus` and `RobStrideMotor`.
- `tests/test_driver.py`: Python-side tests on the simulated bus.

## Installation

Install the Rust toolchain (https://rustup.rs) and a C compiler (`sudo apt install build-essential` on Jetson or Ubuntu).

Python module, used by `main.py` (run from the repository root):

```bash
pip install maturin
pip install ./rust
```

Standalone controller:

```bash
cd rust
cargo build --release          # binary: target/release/robstride-rs
```

Backends: direct USB over libusb (`--usb`, no kernel module; needs the udev rule) and SocketCAN (`--can can0`, Linux only; needs the `gs_usb` kernel module and the interface up at 1 Mbit/s). From Python, choose with `CandleLightBus(backend="usb" | "socketcan" | "sim")` or the `ROBSTRIDE_BACKEND` environment variable.

For the kernel module and udev rule, follow the Python repository's README.

## Usage

Support the arm and keep clear before enabling any motor.

```bash
sudo ip link set can0 up type can bitrate 1000000     # SocketCAN only

./target/release/robstride-rs --list                  # configured motors
./target/release/robstride-rs --id 2 6 7              # control selected motors
./target/release/robstride-rs --all                   # control every configured motor
./target/release/robstride-rs --id 6 --can can1       # a different interface
./target/release/robstride-rs --id 6 --usb            # direct USB backend
./target/release/robstride-rs --id 2 6 --dry-run      # simulated motors, no hardware
```

Commands at the prompt:

- `<id> <deg> [rad/s]`: move to an angle
- `v <id> <rad/s>`: default travel speed
- `t <id> <Nm>`: torque limit (clamped to the model's peak)
- `status [id]`: telemetry
- `zero <id>`: save the current angle as 0 degrees
- `q`: disable all motors and exit

Motors are disabled on quit, Ctrl-C, SIGTERM, SIGHUP, closed stdin and any bus error.

## Configuration

`src/config.rs` lists each motor's ID, model, torque cap, default speed and joint limits.
Rebuild after editing. The torque cap defaults to each model's rated torque, which is
deliberately conservative; raise it at runtime with `t <id> <Nm>` once the arm is supported.

| Model | Rated | Peak | Feedback velocity range |
|---|---|---|---|
| RS01 | 6 Nm | 17 Nm | +-44 rad/s |
| RS03 | 20 Nm | 60 Nm | +-20 rad/s |
| RS04 | 40 Nm | 120 Nm | +-15 rad/s |
| EduLite 05 | 1.8 Nm | 6 Nm | +-50 rad/s |

## Differences from the Python controller

- Telemetry is decoded with each motor's own ranges (Python used RS01 ranges for all).
- The torque cap is clamped to the motor's own peak (Python clamped to 17 Nm for all).
- Angles outside a joint's limits are rejected, not silently clamped.
- A motor ID missing from `config.rs` is an error at start-up, not a silent skip.
- Start-up aborts if a motor does not answer the enable command, instead of holding position 0.
- Overcurrent, overtemperature, undervoltage and encoder faults disable that motor automatically.
- `status` and hold re-assert the last commanded angle, not the measured one, so a sagging joint is not re-zeroed.
- Not ported: the `goal` command, scan and ID tools, and the serial-adapter scripts.

## Testing

```bash
cargo test                       # 26 unit tests, no hardware needed
pytest tests                     # after `pip install ./rust` and `pip install pytest`
cargo clippy --all-targets -- -D warnings
```

Frame encoding, the init and zero sequences, telemetry decoding and the trajectory are
checked byte for byte against values produced by `robstride_driver.py`. Tests run on any
OS: the SocketCAN backend is compiled on Linux only.

## Status

Verified: unit tests, and the full interactive controller against the simulator.
Not verified on hardware: the SocketCAN backend, the direct USB backend, and the
default torque caps against the arm's real load. Treat the first run with motors as a test.

## Troubleshooting

**`cannot open can0: No such device`**
The adapter may have come up as `can1` (the Jetson has its own CAN controller). Check
`ip -details link show type can` and pass `--can <name>`.

**`write to can0 failed ... Network is down`**
Bring the interface up: `sudo ip link set can0 up type can bitrate 1000000`. This does not
persist across reboots.

**`motor N did not answer the enable command`**
Check motor power, CANH/CANL wiring, 120 ohm termination at both bus ends, the 1 Mbit/s
bitrate, and that the ID matches. Run `scan.py` from the Python repository to list the IDs
that respond.

**`candleLight adapter (1d50:606f) not found` (with `--usb`)**
Check `lsusb` and the udev rule. With `--usb` the adapter is detached from the kernel driver
while running and handed back on exit; `can0` reappears afterwards.

**`motor ID N is not in src/config.rs`**
Add the motor to the table in `src/config.rs` and rebuild.

**`unknown argument` or no motors selected**
Run `robstride-rs --help`.

**Build fails in `libusb1-sys` (with ``)**
Install a C compiler (`build-essential`). The USB feature builds libusb from source.
