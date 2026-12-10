# Robstride Dynamics Python SDK
 
A backup of the code used to drive RobStride actuators over CAN for a robot arm. It is based on the [Robstride Dynamics Python SDK](https://github.com/ROBSTRIDE-DYNAMICS/Robstride-Dynamics-Python-SDK), with local control and test scripts added.
 
## What is here
 
- `main.py`, `robstride_driver.py`: interactive position control. Talks to the USB-CAN adapter directly through pyusb.
- `robstride_dynamics/`: the SDK package. Talks through SocketCAN (`can0`).
- `DiagnosticUtilities/scan.py`, `DiagnosticUtilities/scan_motors.py`, `DiagnosticUtilities/scan_bus.py`: find motor IDs on the bus.
- `DiagnosticUtilities/set_motor_id.py` (pyusb), `change_motor_id.py` (SocketCAN): change a motor's CAN ID.
- `vel_control.py`, `scripts/`: SDK usage examples.
- `jetson-gs_usb-kernel-builder.sh`, `config`: build the `gs_usb` kernel module on a Jetson.
 
The other scripts (`test*.py`, `position_control*.py`, `move_position*.py` and similar) are experiments kept for reference. Read one before running it.
 
## Hardware
 
- Jetson Orin Nano (L4T R39.2, Ubuntu 24.04, kernel 6.8.12-tegra)
- candleLight/CANable USB-CAN adapter (USB ID `1d50:606f`), such as the DSD TECH SH-C30A
- RobStride motors on a daisy-chained CAN bus at 1 Mbit/s, each with a unique ID
 
Some older scripts expect a serial (CH340/CH341) adapter instead and will not work with the one above.
 
## Installation
 
Install from this repository. `pip install robstride-dynamics` installs the published package, not the code here.
 
```bash
git clone https://github.com/ahuang200616/Robstride-Dynamics-Python-SDK.git
cd Robstride-Dynamics-Python-SDK
 
conda create -n robs python=3.12
conda activate robs
 
pip install -e .
pip install pyusb
```
 
`pyusb` is needed by `main.py` but is not listed in `pyproject.toml`. It also needs the system library `libusb-1.0-0`.
 
Install these only if you run the scripts that use them:
 
- `pip install robstride` for `DiagnosticUtilities/scan.py` (a separate third-party library with its own API)
- `pip install gs-usb` for scripts using the `gs_usb` interface
- `pip install pyserial` for the serial adapter scripts
- `pip install loop-rate-limiters` for `scripts/move_to_zero.py`
 
### USB permissions
 
To use the adapter without `sudo`, create `/etc/udev/rules.d/99-candlelight.rules`:
 
```
SUBSYSTEM=="usb", ATTR{idVendor}=="1d50", ATTR{idProduct}=="606f", MODE="0666"
```
 
Then run `sudo udevadm control --reload-rules` and replug the adapter. This gives every local user access to the adapter.
 
### SocketCAN driver (Jetson)
 
SocketCAN needs the `gs_usb` kernel module. Check for it with `modinfo gs_usb`.
 
If it is missing, note that `jetson-gs_usb-kernel-builder.sh` was written for L4T R36.4.3. It downloads R36.4.3 sources, so do not run it unchanged on R39.2. The `config` file is a 6.8.12 kernel configuration with `gs_usb` not yet enabled. The exact R39.2 build steps are not recorded here.
 
A kernel update will require rebuilding the module.
 
## Usage
 
Support the arm and keep clear before running anything that enables a motor.
 
### Bring up SocketCAN
 
Needed for SDK-based scripts, not for `main.py`.
 
```bash
ip -details link show type can        # find the adapter's interface name
sudo ip link set can0 up type can bitrate 1000000
```
 
### Find motors
 
```bash
python3 scan.py          # or: python3 scan.py can1
```
 
### Interactive control
 
```bash
python3 main.py --id 2 6 7
```
 
Always pass `--id`. Only IDs 2, 6 and 7 are currently handled; others are ignored.
 
Commands at the prompt:
 
- `<id> <deg> [rad/s]`: move to an angle (clamped to -90 to 90 degrees)
- `v <id> <rad/s>`: set default speed
- `t <id> <Nm>`: set torque limit
- `status <id>`: print telemetry
- `zero <id>`: set the current position as zero
- `q`: disable motors and quit
 
## Troubleshooting
 
**`candleLight adapter (1d50:606f) not found`**
Check `lsusb`, the cable, and VM USB passthrough if you are using a virtual machine.
 
**`Access denied` or `Resource busy` from pyusb**
Check the udev rule above, and that no other script is using the adapter.
 
**`can0` is missing after running `main.py`**
`main.py` detaches the kernel driver and does not reattach it. Replug the adapter.
 
**`No such device` for `can0`**
The adapter may be `can1` (the Jetson has its own onboard CAN). Run `ip -details link show type can`. Many scripts hardcode `can0`, while `scripts/` defaults to `can1`.
 
**`Network is down`**
Bring the interface up as shown above. This is not persistent across reboots.
 
**`No buffer space available`, or no motors respond**
Check motor power, CANH/CANL wiring, 120 ohm termination at both ends of the bus, the 1 Mbit/s bitrate, and that no two motors share an ID. A motor set to the CANopen or MIT protocol may not answer the scan.
 
**`ModuleNotFoundError`**
Activate the environment (`conda activate robs`) and check the optional packages above. `test1.py` also hardcodes a path to the repository.
 
## Known issues
 
- `main.py` compares the typed ID (text) with the numeric motor ID, so commands that select a motor fail.
- The base motor limit check in `main.py` never triggers. The driver still clamps move targets to -90 to 90 degrees.
- `robstride_driver.py` uses RS01 torque and velocity ranges for every motor, so telemetry and torque limits are wrong for other models.
 
## License
 
See `LICENSE`.
 