#!/usr/bin/env python3
import math
import signal
import struct
import sys
import time
import can
import usb.util

INTERFACE = "gs_usb"
CHANNEL = 0
BITRATE = 1000000

MOTOR_ID = 127
MASTER_ID = 0xFD

# --- Safety & Scaling Constants (Standard RS-01 / RS-00) ---
P_MIN, P_MAX = -12.57, 12.57     # Position range: ±4π rad (±720°)
V_MIN, V_MAX = -44.0, 44.0       # Velocity telemetry range: ±44 rad/s
T_MIN, T_MAX = -17.0, 17.0       # Torque telemetry range: ±17 Nm

DEFAULT_MAX_TORQUE_NM = 3.0      # Safe startup torque cap (Nm)
HARDWARE_MAX_TORQUE_NM = 17.0    # Ceiling clamp (14 for RS-00, 17 for RS-01/02, 60 for RS-03, 120 for RS-04)

DEFAULT_MAX_SPEED_RAD = 2.0      # Safe startup velocity limit (rad/s)
HARDWARE_MAX_SPEED_RAD = 30.0    # Safe upper speed ceiling (rad/s)

FAULT_NAMES = {
    0: "UNDERVOLTAGE",
    1: "OVERCURRENT",
    2: "OVERTEMP",
    3: "ENCODER_ERR",
    4: "HALL_ERR",
    5: "UNCALIBRATED",
}

def uint_to_float(x_int, x_min, x_max, bits):
    span = x_max - x_min
    return (float(x_int) * span / float((1 << bits) - 1)) + x_min

def decode_faults(fault_mask):
    if fault_mask == 0:
        return "0x00 (OK)"
    active = [name for bit, name in FAULT_NAMES.items() if fault_mask & (1 << bit)]
    return f"0x{fault_mask:02X} ({', '.join(active)})"

def parse_telemetry(msg):
    comm_type = (msg.arbitration_id >> 24) & 0x1F
    if comm_type != 2 or len(msg.data) < 8:
        return None

    fault_mask = (msg.arbitration_id >> 16) & 0x3F
    pos_raw, vel_raw, torq_raw, temp_raw = struct.unpack(">HHHH", bytes(msg.data[:8]))

    return {
        "fault_str": decode_faults(fault_mask),
        "pos_deg": math.degrees(uint_to_float(pos_raw, P_MIN, P_MAX, 16)),
        "vel_rad": uint_to_float(vel_raw, V_MIN, V_MAX, 16),
        "torque_nm": uint_to_float(torq_raw, T_MIN, T_MAX, 16),
        "temp_c": temp_raw / 10.0,
    }

def connect_bus(retries=3):
    for attempt in range(retries):
        try:
            return can.interface.Bus(
                interface=INTERFACE,
                channel=CHANNEL,
                bitrate=BITRATE,
                receive_own_messages=False
            )
        except Exception as e:
            if attempt < retries - 1:
                print(f"⚠️ USB busy ({e}), retrying in 0.5s...")
                time.sleep(0.5)
            else:
                raise e

def drain_rx(bus):
    latest_telem = None
    while True:
        try:
            reply = bus.recv(timeout=0.0)
            if reply is None:
                break
            parsed = parse_telemetry(reply)
            if parsed is not None:
                latest_telem = parsed
        except Exception:
            break
    return latest_telem

def send_and_read_telemetry(bus, msg):
    bus.send(msg)
    time.sleep(0.003)
    return drain_rx(bus)

def write_param_uint8(bus, index, val):
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHBBBB", index, 0x0000, val, 0x00, 0x00, 0x00))
    return send_and_read_telemetry(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

def write_param_float(bus, index, val):
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHf", index, 0x0000, float(val)))
    return send_and_read_telemetry(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

def set_max_torque(bus, torque_nm):
    """Writes parameter 0x700B (limit_torque) in Nm."""
    clamped = max(0.1, min(HARDWARE_MAX_TORQUE_NM, float(torque_nm)))
    telem = write_param_float(bus, 0x700B, clamped)
    print(f"🛡️ Max torque limit set to {clamped:.2f} Nm (0x700B)")
    return telem

def set_velocity_limit(bus, speed_rad):
    """Writes parameter 0x7017 (limit_spd) in rad/s."""
    clamped = max(0.05, min(HARDWARE_MAX_SPEED_RAD, float(speed_rad)))
    telem = write_param_float(bus, 0x7017, clamped)
    deg_per_sec = math.degrees(clamped)
    print(f"⚡ Velocity limit set to {clamped:.2f} rad/s (~{deg_per_sec:.1f} deg/s) (0x7017)")
    return telem

def enable_motor(bus):
    arb_id = (0x03 << 24) | (MASTER_ID << 8) | MOTOR_ID
    return send_and_read_telemetry(bus, can.Message(arbitration_id=arb_id, data=[0x00] * 8, is_extended_id=True))

def disable_motor(bus):
    arb_id = (0x04 << 24) | (MASTER_ID << 8) | MOTOR_ID
    try:
        return send_and_read_telemetry(bus, can.Message(arbitration_id=arb_id, data=[0x00] * 8, is_extended_id=True))
    except Exception as e:
        print(f"Disable warning: {e}")
        return None

def clean_shutdown(bus):
    if bus is None:
        return

    print(f"5. Safely disabling Motor {MOTOR_ID}...")
    telem = disable_motor(bus)
    print_telemetry(telem)

    time.sleep(0.05)
    drain_rx(bus)

    try:
        if hasattr(bus, "gs_usb") and bus.gs_usb is not None:
            raw_dev = getattr(bus.gs_usb, "gs_usb", None)
            bus.gs_usb.stop()
            if raw_dev is not None:
                usb.util.release_interface(raw_dev, 0)
                usb.util.dispose_resources(raw_dev)
    except Exception:
        pass

    try:
        bus.shutdown()
    except Exception:
        pass

    time.sleep(0.15)
    print("Done.")

def print_telemetry(telem, target_deg=None):
    if telem is None:
        return
    target_str = f"Target: {target_deg:+6.1f}° | " if target_deg is not None else ""
    print(
        f"📊 {target_str}"
        f"Pos: {telem['pos_deg']:+6.1f}° | "
        f"Vel: {telem['vel_rad']:+5.2f} rad/s | "
        f"Torque: {telem['torque_nm']:+5.2f} Nm | "
        f"Temp: {telem['temp_c']:4.1f}°C | "
        f"Fault: {telem['fault_str']}"
    )

def move_and_monitor(bus, target_deg, monitor_seconds=1.5):
    target_rad = math.radians(target_deg)
    start_time = time.time()
    last_print = -1.0

    while (time.time() - start_time) < monitor_seconds:
        elapsed = time.time() - start_time
        telem = write_param_float(bus, 0x7016, target_rad)
        if (elapsed - last_print) >= 0.25:
            print_telemetry(telem, target_deg)
            last_print = elapsed
        time.sleep(0.04)

def main():
    def handle_signal(signum, frame):
        sys.exit(0)

    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGHUP, handle_signal)

    print(f"🔌 Connecting to {INTERFACE} on channel {CHANNEL}...")
    bus = None
    try:
        bus = connect_bus()
    except Exception as e:
        print(f"❌ Connection Error: {e}")
        return

    try:
        drain_rx(bus)

        print(f"1. Setting Motor {MOTOR_ID} to Position Mode (run_mode = 1)...")
        write_param_uint8(bus, 0x7005, 1)
        time.sleep(0.05)

        print(f"2. Setting initial velocity limit ({DEFAULT_MAX_SPEED_RAD} rad/s)...")
        set_velocity_limit(bus, DEFAULT_MAX_SPEED_RAD)
        time.sleep(0.05)

        print(f"3. Setting initial max torque limit ({DEFAULT_MAX_TORQUE_NM} Nm)...")
        set_max_torque(bus, DEFAULT_MAX_TORQUE_NM)
        time.sleep(0.05)

        print(f"4. Enabling Motor {MOTOR_ID}...")
        telem = enable_motor(bus)
        print_telemetry(telem)
        time.sleep(0.1)

        print("\n✅ Ready! Available Commands:")
        print("   • <deg>              -> Move to angle using current velocity limit (e.g., 45)")
        print("   • <deg> <rad/s>      -> Set velocity & move to angle in one step (e.g., 90 1.5)")
        print(f"   • v <rad/s>          -> Set persistent velocity limit (0.05 to {HARDWARE_MAX_SPEED_RAD} rad/s)")
        print(f"   • t <Nm>             -> Set persistent max torque limit (0.1 to {HARDWARE_MAX_TORQUE_NM} Nm)")
        print("   • q                  -> Disable motor and exit\n")

        while True:
            user_in = input("👉 Command [<deg> | <deg> <rad/s> | v <rad/s> | t <Nm> | q]: ").strip().lower()
            if user_in in ("q", "quit", "exit"):
                break
            if not user_in:
                continue

            # Persistent torque limit: "t 5.0"
            if user_in.startswith("t"):
                val_str = user_in[1:].replace("=", "").strip()
                try:
                    set_max_torque(bus, float(val_str))
                except ValueError:
                    print("⚠️ Invalid torque command. Example: t 4.5")
                continue

            # Persistent velocity limit: "v 3.5"
            if user_in.startswith("v"):
                val_str = user_in[1:].replace("=", "").strip()
                try:
                    set_velocity_limit(bus, float(val_str))
                except ValueError:
                    print("⚠️ Invalid velocity command. Example: v 3.5")
                continue

            # Angle only ("45") OR Angle + Velocity ("45 1.5")
            parts = user_in.replace(",", " ").split()
            try:
                target_deg = float(parts[0])
                custom_vel = float(parts[1]) if len(parts) >= 2 else None
            except ValueError:
                print("⚠️ Invalid input. Enter '<deg>', '<deg> <rad/s>', 'v <rad/s>', 't <Nm>', or 'q'.")
                continue

            if not (-720.0 <= target_deg <= 720.0):
                print("⚠️ Angle out of safe range (-720° to +720°).")
                continue

            if custom_vel is not None:
                set_velocity_limit(bus, custom_vel)
                time.sleep(0.02)

            # Scale monitor duration so slow moves have enough time to finish reporting
            monitor_time = max(1.5, min(6.0, 2.5 / max(0.2, custom_vel if custom_vel else DEFAULT_MAX_SPEED_RAD)))
            move_and_monitor(bus, target_deg, monitor_seconds=monitor_time)
            print("")

    except (KeyboardInterrupt, SystemExit):
        print("\n⚠️ Interrupted by user.")
    except Exception as e:
        print(f"\n❌ Runtime error: {e}")
    finally:
        clean_shutdown(bus)

if __name__ == "__main__":
    main()

