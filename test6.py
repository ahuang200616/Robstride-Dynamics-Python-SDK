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

def connect_bus(retries=2):
    """Connects to the gs_usb adapter with an automatic retry on transient USB errors."""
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

def send_and_drain(bus, msg):
    """Sends a frame and drains BOTH the candleLight TX-echo and motor reply."""
    bus.send(msg)
    time.sleep(0.003)
    while bus.recv(timeout=0.0) is not None:
        pass

def write_param_uint8(bus, index, val):
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHBBBB", index, 0x0000, val, 0x00, 0x00, 0x00))
    send_and_drain(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

def write_param_float(bus, index, val):
    arb_id = (0x12 << 24) | (MASTER_ID << 8) | MOTOR_ID
    data = list(struct.pack("<HHf", index, 0x0000, float(val)))
    send_and_drain(bus, can.Message(arbitration_id=arb_id, data=data, is_extended_id=True))

def enable_motor(bus):
    arb_id = (0x03 << 24) | (MASTER_ID << 8) | MOTOR_ID
    send_and_drain(bus, can.Message(arbitration_id=arb_id, data=[0x00] * 8, is_extended_id=True))

def disable_motor(bus):
    arb_id = (0x04 << 24) | (MASTER_ID << 8) | MOTOR_ID
    try:
        send_and_drain(bus, can.Message(arbitration_id=arb_id, data=[0x00] * 8, is_extended_id=True))
    except Exception as e:
        print(f"Disable warning: {e}")

def main():
    print(f"🔌 Connecting to {INTERFACE} on channel {CHANNEL}...")
    try:
        bus = connect_bus()
    except Exception as e:
        print(f"❌ Connection Error: {e}")
        print("💡 Unplug the candleLight USB adapter for 3 seconds, plug it back in, and re-run.")
        return

    try:
        # Flush any leftover frames before starting
        while bus.recv(timeout=0.01) is not None:
            pass

        print(f"1. Setting Motor {MOTOR_ID} to Position Mode (run_mode = 1)...")
        write_param_uint8(bus, 0x7005, 1)
        time.sleep(0.05)

        print("2. Setting safe velocity limit (2.0 rad/s)...")
        write_param_float(bus, 0x7017, 2.0)
        time.sleep(0.05)

        print(f"3. Enabling Motor {MOTOR_ID}...")
        enable_motor(bus)
        time.sleep(0.1)

        print("4. Running 10s Position Mode sway (±45°)... Press Ctrl+C to stop.")
        start_time = time.time()
        while (time.time() - start_time) < 10.0:
            elapsed = time.time() - start_time
            target_deg = 45.0 * math.sin(2 * math.pi * 0.25 * elapsed)
            write_param_float(bus, 0x7016, math.radians(target_deg))
            time.sleep(0.04)  # 25 Hz steady stream

        print("Returning smoothly to 0.0°...")
        write_param_float(bus, 0x7016, 0.0)
        time.sleep(1.0)

    except KeyboardInterrupt:
        print("\n⚠️ Stopped by user.")
    except Exception as e:
        print(f"\n❌ Runtime error: {e}")
    finally:
        print(f"5. Safely disabling Motor {MOTOR_ID}...")
        disable_motor(bus)
        try:
            bus.shutdown()
        except Exception:
            pass
        print("Done.")

if __name__ == "__main__":
    main()

