#!/usr/bin/env python3
import time
import can

P_MIN, P_MAX = -12.5, 12.5
V_MIN, V_MAX = -30.0, 30.0
KP_MIN, KP_MAX = 0.0, 500.0
KD_MIN, KD_MAX = 0.0, 5.0

def float_to_uint(x, v_min, v_max, bits=16):
    x = max(min(x, v_max), v_min)
    span = v_max - v_min
    return int((x - v_min) * ((1 << bits) - 1) / span)

def build_position_payload(target_pos, kp=40.0, kd=1.0):
    p_raw = float_to_uint(target_pos, P_MIN, P_MAX)
    v_raw = float_to_uint(0.0, V_MIN, V_MAX)
    kp_raw = float_to_uint(kp, KP_MIN, KP_MAX)
    kd_raw = float_to_uint(kd, KD_MIN, KD_MAX)
    
    return [
        (p_raw >> 8) & 0xFF, p_raw & 0xFF,
        (v_raw >> 8) & 0xFF, v_raw & 0xFF,
        (kp_raw >> 8) & 0xFF, kp_raw & 0xFF,
        (kd_raw >> 8) & 0xFF, kd_raw & 0xFF
    ]

def drive_motor():
    motor_id = 4
    print("Connecting to Candlelight interface automatically using native gs_usb backend...")
    
    try:
        # Pass channel='0' to tell python-can to scan and auto-bind the first open 
        # Geschwister Schneider (gs_usb) hardware device regardless of its system Bus/Address index!
        bus = can.Bus(
            interface="gs_usb",
            channel="0",
            bitrate=1000000
        )
        print("[SUCCESS] Connected to hardware. Rebuilding communication pipeline...")
        
        # Standard bitfield mapping layout for your specific motor firmware target
        zero_id    = (6 << 24) | motor_id
        enable_id  = (3 << 24) | motor_id
        control_id = (1 << 24) | motor_id
        disable_id = (4 << 24) | motor_id

        # 1. Clear any latched errors and establish absolute home coordinate alignment
        print("Sending absolute zero index calibration...")
        bus.send(can.Message(arbitration_id=zero_id, data=[0x00]*8, is_extended_id=True))
        time.sleep(0.3)

        # 2. Activate the internal high-voltage motor driver inverter stage
        print("Waking up motor power inverter stages...")
        bus.send(can.Message(arbitration_id=enable_id, data=[0x00]*8, is_extended_id=True))
        time.sleep(0.2)
        
        # 3. Target command angle: +1.57 radians (~90 degrees)
        target_angle = 1.57  
        payload = build_position_payload(target_pos=target_angle, kp=60.0, kd=1.2)
        
        print(f"Streaming position tracking loops to angle: {target_angle} rad...")
        for i in range(25):
            bus.send(can.Message(arbitration_id=control_id, data=payload, is_extended_id=True))
            time.sleep(0.04) # 25Hz safety stream to reset the motor's watchdog timer
            
        print("Trajectory stream finished successfully.")
        
    except KeyboardInterrupt:
        print("\nEmergency stop triggered by developer keyboard command.")
    except Exception as e:
        print(f"[ERROR] Connection or transaction failed: {e}")
    finally:
        print("Disabling motor holding torque output safely...")
        try:
            # Always safely drop the motor into an un-energized free-spinning state on exit
            disable_id = (4 << 24) | motor_id
            bus.send(can.Message(arbitration_id=disable_id, data=[0x00]*8, is_extended_id=True))
            time.sleep(0.05)
            bus.shutdown() # Forces libusb to safely release the hardware interface completely
        except Exception:
            pass
        print("Closed cleanly.")

if __name__ == "__main__":
    drive_motor()

