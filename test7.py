#!/usr/bin/env python3
import math
import struct
import time
import can

INTERFACE = "gs_usb"
CHANNEL = 0
BITRATE = 1000000

MOTOR_ID = 127
MASTER_ID = 0xFD

# --- RobStride Telemetry Scaling Limits (Standard RS-01 / RS-00) ---
P_MIN, P_MAX = -12.57, 12.57   # Position range: ±4π rad
V_MIN, V_MAX = -44.0, 44.0     # Velocity range: ±44 rad/s
T_MIN, T_MAX = -17.0, 17.0     # Torque range: ±17 Nm (Adjust to ±120 for RS-04)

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
    """Extracts fault code, position, velocity, torque, and temperature from Comm Type 2 frames."""
    comm_type = (msg.arbitration_id >> 24) & 0x1F
    if comm_type != 2 or len(msg.data) < 8:
        return None

    fault_mask = (msg.arbitration_id >> 16) & 0x3F
    pos_raw, vel_raw, torq_raw, temp_raw = struct.unpack(">HHHH", bytes(msg.data[:8]))

    pos_rad = uint_to_float(pos_raw, P_MIN, P_MAX, 16)
    vel_rad = uint_to_float(vel_raw, V_MIN, V_MAX, 16)
    torque_nm = uint_to_float(torq_raw, T_MIN, T_MAX, 16)
    temp_c = temp_raw / 10.0

    return {
        "fault_str": decode_faults(fault_mask),
        "pos_deg": math.degrees(pos_rad),
        "vel_rad": vel_rad,
        "torque_nm": torque_nm,
        "temp_c": temp_c,
    }

def connect_bus(retries=2):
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

def send_and_read_telemetry(bus, msg):
    """Sends a frame, drains the USB RX buffer, and returns the latest telemetry dict."""
    bus.send(msg)
    time.sleep(0.003)
    latest_telem = None
    while True:
        reply = bus.recv(timeout=0.0)
        if reply is None:
            break
        parsed = parse_telemetry(reply)
        if parsed is not None:
            latest_telem = parsed
    return latest_telem

def write_param_uint8(bus, index, val):
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHBBBB", index, 0x0000, val, 0x00, 0x00, 0x00))
    return send_and_read_telemetry(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

def write_param_float(bus, index, val):
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHf", index, 0x0000, float(val)))
    return send_and_read_telemetry(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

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

def main():
    print(f"🔌 Connecting to {INTERFACE} on channel {CHANNEL}...")
    try:
        bus = connect_bus()
    except Exception as e:
        print(f"❌ Connection Error: {e}")
        return

    try:
        while bus.recv(timeout=0.01) is not None:
            pass

        print(f"1. Setting Motor {MOTOR_ID} to Position Mode (run_mode = 1)...")
        write_param_uint8(bus, 0x7005, 1)
        time.sleep(0.05)

        print("2. Setting safe velocity limit (2.0 rad/s)...")
        write_param_float(bus, 0x7017, 2.0)
        time.sleep(0.05)

        print(f"3. Enabling Motor {MOTOR_ID}...")
        telem = enable_motor(bus)
        print_telemetry(telem)
        time.sleep(0.1)

        print("4. Running 10s Position Mode sway (±45°)... Press Ctrl+C to stop.")
        start_time = time.time()
        last_print = 0.0

        while (time.time() - start_time) < 10.0:
            elapsed = time.time() - start_time
            target_deg = 45.0 * math.sin(2 * math.pi * 0.25 * elapsed)
            telem = write_param_float(bus, 0x7016, math.radians(target_deg))

            # Print live telemetry at 5 Hz so the terminal stays clean and readable
            if (elapsed - last_print) >= 0.2:
                print_telemetry(telem, target_deg)
                last_print = elapsed

            time.sleep(0.04)  # 25 Hz control loop

        print("Returning smoothly to 0.0°...")
        telem = write_param_float(bus, 0x7016, 0.0)
        time.sleep(1.0)
        print_telemetry(telem, 0.0)

    except KeyboardInterrupt:
        print("\n⚠️ Stopped by user.")
    except Exception as e:
        print(f"\n❌ Runtime error: {e}")
    finally:
        print(f"5. Safely disabling Motor {MOTOR_ID}...")
        telem = disable_motor(bus)
        print_telemetry(telem)
        try:
            bus.shutdown()
        except Exception:
            pass
        print("Done.")

if __name__ == "__main__":
    main()

