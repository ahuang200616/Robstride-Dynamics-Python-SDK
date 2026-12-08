#!/usr/bin/env python3
import time
import can

INTERFACE = "gs_usb"
CHANNEL = 0
BITRATE = 1000000
MASTER_ID = 0xFD  # Standard host master ID for Robstride Private Protocol

def main():
    print(f"🔌 Opening {INTERFACE} connection (local echo disabled)...")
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
        print("📡 Scanning 29-bit Private Protocol IDs 1 through 15...")
        found = False

        for target_id in range(1, 130):
            # Robstride Comm Type 0 (Get Device ID):
            # Bits 28..24 = 0x00 | Bits 23..8 = Master ID (0x00FD) | Bits 7..0 = Target Motor ID
            arb_id = (0x00 << 24) | (MASTER_ID << 8) | target_id
            ping_msg = can.Message(
                arbitration_id=arb_id,
                data=[0x00] * 8,
                is_extended_id=True
            )
            bus.send(ping_msg)

            # Listen briefly for a genuine hardware reply
            reply = bus.recv(timeout=0.08)
            if reply is not None:
                # Ignore any stray local echo if the driver ignores receive_own_messages
                if reply.arbitration_id == arb_id and list(reply.data) == [0x00] * 8:
                    continue

                data_hex = " ".join(f"{b:02X}" for b in reply.data)
                # In a genuine Robstride Type 0 reply, the responding motor's ID is in bits 15..8
                real_motor_id = (reply.arbitration_id >> 8) & 0xFF
                print("\n==================================================")
                print("🎉 GENUINE MOTOR REPLY CAPTURED!")
                print(f"Confirmed Motor ID : {real_motor_id} (0x{real_motor_id:02X})")
                print(f"Raw Reply Header   : 0x{reply.arbitration_id:08X}")
                print(f"MCU Serial Payload : [{data_hex}]")
                print("==================================================\n")
                found = True
                break

        if not found:
            print("\n❌ No genuine hardware reply received (only local echo existed).")
            print("💡 Check that the motor is powered on and CAN_H / CAN_L are not swapped.")

    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()

