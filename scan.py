#!/usr/bin/env python3
"""Scan a SocketCAN bus for RobStride motors (sirwart's `robstride` library).

Usage: python3 scan.py [channel]    (default: can0)
Only reads a parameter; it does not enable or move any motor.
"""
import sys

import can
import robstride

NO_REPLY = "No response from motor received"


def main():
    channel = sys.argv[1] if len(sys.argv) > 1 else "can0"
    found = []

    with can.Bus(interface="socketcan", channel=channel) as bus:
        client = robstride.Client(bus, recv_timeout=0.1)
        print(f"Scanning IDs 1-127 on {channel}...")

        for motor_id in range(1, 128):
            try:
                mode = client.read_param(motor_id, "run_mode")
            except Exception as e:
                # Silence is expected for unused IDs; show everything else.
                if str(e) != NO_REPLY:
                    print(f"ID {motor_id}: {type(e).__name__}: {e}")
                continue
            print(f"ID {motor_id}: found (run_mode={mode})")
            found.append(motor_id)

    print(f"Motors found: {found}" if found else "No valid replies.")


if __name__ == "__main__":
    main()
