#!/usr/bin/env python3
import struct
import time
import usb.core
from robstride_driver import CandleLightBus

MASTER_ID = 0xFD


def scan_motors(bus, id_range=range(1, 128)):
    """Polls Comm Type 0 (Get Device ID) and returns {motor_id: mcu_uid}."""
    found = {}

    while True:
        try:
            bus.dev.read(bus.ep_in, 64, timeout=2)
        except usb.core.USBTimeoutError:
            break

    print("Scanning CAN bus (IDs 1 to 127)...")
    for candidate_id in id_range:
        arb_id = (0x00 << 24) | (MASTER_ID << 8) | candidate_id
        bus.send_frame(arb_id, [0x00] * 8)
        time.sleep(0.002)

        while True:
            try:
                print("I am running!")
                raw = bus.dev.read(bus.ep_in, 64, timeout=2)
                for offset in range(0, len(raw) - 19, 20):
                    echo_id, can_id_raw, dlc, _, _, _, data = struct.unpack(
                        "<IIBBBB8s", bytes(raw[offset : offset + 20])
                    )
                    if echo_id != 0xFFFFFFFF:
                        continue
                    resp_arb = can_id_raw & 0x1FFFFFFF
                    comm_type = (resp_arb >> 24) & 0x1F
                    if comm_type == 0:
                        motor_id = (resp_arb >> 8) & 0xFF
                        if motor_id != 0:  # Ignore broadcast ID 0
                            found[motor_id] = data.hex().upper()
            except usb.core.USBTimeoutError:
                break
    return found


def change_motor_id(bus, current_id, new_id):
    """Disables the motor and assigns a new persistent CAN ID via Comm Type 7."""
    disable_arb = (0x04 << 24) | (MASTER_ID << 8) | current_id
    bus.send_frame(disable_arb, [0x00] * 8)
    time.sleep(0.05)

    set_id_arb = (0x07 << 24) | (new_id << 16) | (MASTER_ID << 8) | current_id
    bus.send_frame(set_id_arb, [0x00] * 8)
    time.sleep(0.1)


def main():
    with CandleLightBus() as bus:
        print("I am running! (at least)")

        motors = scan_motors(bus)
        if not motors:
            print("No RobStride motors found on the bus. Check power and CAN H/L wiring.")
            return

        print("\nScan Results:")
        for mid, uid in sorted(motors.items()):
            print(f"  - CAN ID: {mid} (0x{mid:02X}) | MCU UID: {uid}")

        default_id = 127 if 127 in motors else next(iter(motors))
        sel_in = input(f"\nWhich CAN ID do you want to change? [Press Enter for {default_id}]: ").strip()
        if sel_in.lower() in ("q", "quit", "exit"):
            return

        try:
            current_id = int(sel_in) if sel_in else default_id
            if current_id not in motors:
                print(f"ID {current_id} was not found.")
                return
        except ValueError:
            print("Invalid ID.")
            return

        new_in = input(f"Enter NEW CAN ID (1-126) for Motor {current_id} (or 'q' to cancel): ").strip()
        if new_in.lower() in ("q", "quit", "exit", ""):
            return

        try:
            new_id = int(new_in)
            if not (1 <= new_id <= 126):
                raise ValueError
        except ValueError:
            print("Invalid ID. Enter an integer between 1 and 126.")
            return

        change_motor_id(bus, current_id, new_id)
        print(f"Sent ID change command ({current_id} -> {new_id}). Re-scanning bus...")
        time.sleep(0.2)

        updated = scan_motors(bus)
        if new_id in updated:
            print(f"\nSuccess! Motor is now responding on CAN ID {new_id} (0x{new_id:02X}).")
            print("Power-cycle the motor once to confirm it persists in flash.")
        else:
            print("\nPower-cycle the motor and run this script again to confirm the new ID.")


if __name__ == "__main__":
    main()
