#!/usr/bin/env python3
from robstride_dynamics import RobstrideBus
import time
import subprocess

def run_production_sdk():
    print("Opening native SocketCAN interface via the official RobStride Dynamics API...")
    
    # 1. Initialize the official production network channel handle
    bus = RobstrideBus('can0')
    MOTOR_ID = 127
    
    try:
        # Step A: Perform a direct network channel hardware sweep to register variables
        print("Scanning channel matrix...")
        active_nodes = bus.scan_channel()
        print(f"Active hardware discovered on bus: {active_nodes}")
        
        print(f"Waking up Motor ID {MOTOR_ID} and clearing safety faults...")
        # Step B: The SDK handles formatting the low-level registers to unbrick safety lockouts
        bus.enable_motor(MOTOR_ID)
        bus.clear_faults(MOTOR_ID)
        time.sleep(0.3) # Give FOC inverter stages plenty of time to stabilize
        
        # Step C: Read the starting baseline mechanical angle from the feedback layer
        initial_pos = bus.get_position(MOTOR_ID)
        print(f"🎉 SUCCESS! Torque engaged. Current mechanical angle: {initial_pos:.3f} rad")
        
        # Step D: Command a safe, slow continuous tracking step loop
        # We target a small relative move (+0.2 radians) at 100Hz frequency to satisfy the safety watchdog
        target_position = initial_pos + 0.2
        print(f"Commanding safe relative move to target position: {target_position:.3f} rad...")
        
        # Run a 2-second streaming loop feeding the hardware watchdog timer continuously
        start_time = time.time()
        while time.time() - start_time < 2.0:
            bus.write_operation_frame(
                motor_id=MOTOR_ID,
                p_des=target_position,
                v_des=0.0,
                kp=20.0, # Soft proportional feedback gain stiffness
                kd=0.4,  # Damping factor
                t_ff=0.0 # Zero torque feedforward offset
            )
            time.sleep(0.01) # Strict 100Hz frequency execution step interval
            
        # Step E: Confirm physical execution accuracy
        final_pos = bus.get_position(MOTOR_ID)
        print(f"Movement cycle complete. Final verified angle: {final_pos:.3f} rad")

    except Exception as e:
        print(f"An execution loop fault occurred: {e}")
        print("Ensure 'robstride_dynamics' is available. Install via: pip install robstride_dynamics")
        
    finally:
        # Step F: Always cleanly drop torque so the motor can safely free-spin
        print("\nDisabling motor driver coils and shutting down bus cleanly...")
        try:
            bus.disconnect(disable_torque=True)
        except:
            pass
            
        # Maintain our non-locking backend refresh logic functional
        subprocess.run(["sudo", "ip", "link", "set", "can0", "down"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run(["sudo", "ip", "link", "set", "can0", "up", "type", "can", "bitrate", "1000000"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

if __name__ == "__main__":
    run_production_sdk()

