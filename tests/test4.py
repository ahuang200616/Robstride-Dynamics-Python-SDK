#!/usr/bin/env python3
import math
import struct
import time
import usb.core
import can

INTERFACE = "gs_usb"
CHANNEL = 0
BITRATE = 1000000

MOTOR_ID = 127
MASTER_ID = 0xFD

def reset_usb():
    dev = usb.core.find(idVendor=0x1D50, idProduct=0x606F)
    if dev is not None:
        try:
            dev.reset()
            time.sleep(0.3)
        except Exception:
            pass

def send_and_receive(bus, msg):
    bus.send(msg)
    return bus.recv(timeout=0.05)

def write_param_uint8(bus, index, val):
    """Comm Type 18 (0x12): Write a uint8 parameter (e.g., run_mode 0x7005)."""
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHBBBB", index, 0x0000, val, 0x00, 0x00, 0x00))
    return send_and_receive(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

def write_param_float(bus, index, val):
    """Comm Type 18 (0x12): Write a 32-bit float parameter (e.g., limit_spd 0x7017, loc_ref 0x7016)."""
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHf", index, 0x0000, float(val)))
    return send_and_receive(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

def enable_motor(bus):
    arb_id = (0x03 << 24) | (MASTER_ID << 8) | MOTOR_ID
    return send_and_receive(bus, can.Message(arbitration_id=arb_id, data=[0x00] * 8, is_extended_id=True))

def disable_motor(bus):
    arb_id = (0x04 << 24) | (MASTER_ID << 8) | MOTOR_ID
    try:
        return send_and_receive(bus, can.Message(arbitration_id=arb_id, data=[0x00] * 8, is_extended_id=True))
    except Exception:
        return None

def main():
    reset_usb()
    print(f"🔌 Connecting to {INTERFACE} on channel {CHANNEL}...")
    try:
        bus = can.interface.Bus(
            interface=INTERFACE,
            channel=CHANNEL,
            bitrate=BITRATE,
            receive_own_messages=False
        )
    except Exception as e:
        print(f"❌ Connection Error: {e}")
        return

    try:
        # Step 1: Set run_mode (0x7005) = 1 (Position Mode)
        print(f"1. Setting Motor {MOTOR_ID} to Position Mode (run_mode = 1)...")
        write_param_uint8(bus, 0x7005, 1)
        time.sleep(0.05)

        # Step 2: Set safe speed limit (0x7017 = 2.0 rad/s)
        print("2. Setting safe velocity limit (2.0 rad/s)...")
        write_param_float(bus, 0x7017, 2.0)
        time.sleep(0.05)

        # Step 3: Enable the motor
        print(f"3. Enabling Motor {MOTOR_ID}...")
        enable_motor(bus)
        time.sleep(0.1)

        # Step 4: Smooth 10-second sway (-45° to +45°) via loc_ref (0x7016)
        print("4. Running 10s Position Mode sway (±45°)... Press Ctrl+C to stop.")
        start_time = time.time()
        while (time.time() - start_time) < 10.0:
            elapsed = time.time() - start_time
            target_deg = 45.0 * math.sin(2 * math.pi * 0.25 * elapsed)
            write_param_float(bus, 0x7016, math.radians(target_deg))
            time.sleep(0.03)

        # Return smoothly to 0°
        print("Returning to 0.0°...")
        write_param_float(bus, 0x7016, 0.0)
        time.sleep(1.0)

    except KeyboardInterrupt:
        print("\n⚠️ Stopped by user.")
    except Exception as e:
        print(f"\n❌ Runtime error: {e}")
    finally:
        print(f"5. Safely disabling Motor {MOTOR_ID}...")
        disable_motor(bus)
        bus.shutdown()
        print("Done.")

if __name__ == "__main__":
    main()

