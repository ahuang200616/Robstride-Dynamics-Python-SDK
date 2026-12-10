#!/usr/bin/env python3
import time
from robstride_dynamics import RobstrideBus

def scan_motors():
    print("Initializing CAN interface (can0)...")
    # Change 'can0' to your specific interface name if different
    bus = RobstrideBus(channel='can0',)
    
    print("Scanning bus for RobStride motor IDs. Please wait...")
    try:
        # Scans the channel for responding motor IDs
        found_motors = bus.scan_channel()
        
        if found_motors:
            print(f"\n[SUCCESS] Found {len(found_motors)} motor(s) on the bus!")
            for motor_id in found_motors:
                print(f" -> Detected Motor ID: {motor_id} (Hex: {hex(motor_id)})")
        else:
            print("\n[WARNING] No motors responded. Check power, 120Ω resistors, and wiring.")
            
    except Exception as e:
        print(f"[ERROR] Scan failed: {e}")
    finally:
        bus.disconnect(disable_torque=True)

if __name__ == "__main__":
    scan_motors()

