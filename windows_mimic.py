import serial
import time
import sys

ADAPTER_PORT = '/dev/ttyCH341USB0'
MOTOR_ID = 127  # Factory default target ID

def run_robstride_native_loop():
    print(f"[*] Opening direct hardware serial bridge to {ADAPTER_PORT}...")
    try:
        # Open the physical serial channel at the chip's default baud rate
        ser = serial.Serial(ADAPTER_PORT, baudrate=921600, timeout=1.0)
    except Exception as e:
        print(f"❌ Failed to open port: {e}")
        sys.exit(1)

    # Clean the device memory buffers
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    print("[*] Verifying hardware module communication state...")
    # Send a standard test ping to see if the adapter answers
    ser.write(b"AT\r\n")
    time.sleep(0.05)
    echo = ser.read(ser.in_waiting)
    print(f"-> Hardware Response: {echo.decode('utf-8', errors='ignore').strip()}")

    # --- NATIVE ROBSTRIDE AT WRAPPING ---
    # The official Robstride board expects messages formatted as:
    # AT+CAN_SEND=[Extended_Flag],[HEX_ID],[DLC],[HEX_DATA]\r\n
    # Extended_Flag: 1 = 29-bit Extended, 0 = 11-bit Standard
    # Extended ID for ID 127: 0000FD7F (Calculated as 0x0000FD00 | 127)
    extended_id = f"0000FD{MOTOR_ID:02X}"
    
    # Command Type 3 = Operational State Enable (Engages rotor power)
    enable_payload = "0300000000000000"
    disable_payload = "0400000000000000" # Command Type 4 = Safe torque drop

    enable_cmd = f"AT+CAN_SEND=1,{extended_id},8,{enable_payload}\r\n".encode('utf-8')
    disable_cmd = f"AT+CAN_SEND=1,{extended_id},8,{disable_payload}\r\n".encode('utf-8')

    print(f"\n[*] Transmitting native hardware torque ENABLE sequence...")
    ser.write(enable_cmd)
    ser.flush()
    time.sleep(0.1)

    # Read back if the adapter processed or acknowledged the string parameters
    feedback = ser.read(ser.in_waiting)
    if feedback:
        print(f"-> Adapter Feedback Block: {feedback.decode('utf-8', errors='ignore').strip()}")

    print("\n🔥 NATIVE AT CONTROL LINK RUNNING.")
    print("👉 Action: Try turning the motor shaft with your hand right now.")
    print("[*] Holding active power field for 5 seconds... Press Ctrl+C to safely abort.")

    try:
        # Stream standard moderate tracking impedance position frames to maintain hold state
        # Values map a standard null hold: Pos=0, Vel=0, Kp=30, Kd=1
        tracking_data = "7FFF7FFF0BB80333"
        tracking_cmd = f"AT+CAN_SEND=1,{extended_id},8,{tracking_data}\r\n".encode('utf-8')
        
        start_time = time.time()
        while time.time() - start_time < 5.0:
            ser.write(tracking_cmd)
            ser.flush()
            time.sleep(0.02) # 50Hz maintenance stream

    except KeyboardInterrupt:
        print("\n[*] Execution stopped by user.")
    finally:
        print("\n[*] Releasing motor current fields safely...")
        ser.write(disable_cmd)
        ser.flush()
        time.sleep(0.05)
        ser.close()
        print("✅ Motor safe. Pipeline disconnected.")

if __name__ == "__main__":
    run_robstride_native_loop()

