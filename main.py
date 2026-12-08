#!/usr/bin/env python3

import argparse
import select
import signal
import sys
import time
import math
import traceback

from robstride_driver import CandleLightBus, RobStrideMotor


def print_telemetry(telem):
    if telem is None:
        return

    for motors in telem:
        print(
            f"\rTelemetry [ID {motors['motor_id']}] -> "
            f"Pos: {motors['pos_deg']:+6.1f} deg | "
            f"Vel: {motors['vel_rad']:+5.2f} rad/s | "
            f"Torque: {motors['torque_nm']:+5.2f} Nm | "
            f"Temp: {motors['temp_c']:4.1f} C | "
            f"Fault: {motors['fault_str']}"
        )


def handle_command(user_in, robotMotors):
    robotMotors = robotMotors.copy()

    parts = user_in.strip().lower().replace(",", " ").replace("=", " ").split()
    if not parts:
        return True
    BASE_LIMIT = 90.0  # deg, protects the daisy-chain cable


    def get_motor(id_str):

        for motor_z in robotMotors:
            if id_str == motor_z.motor_id:
                return motor_z

        return None

    # Right now, this only applies to the base motor.
    def check_limit(motor, deg):
        if motor is motor.motor_id == 6 and not (-BASE_LIMIT <= deg <= BASE_LIMIT):
            raise ValueError(f"Base angle {deg} out of safe range (-90 to 90 deg).")

    cmd = parts[0]

    try:
        if cmd in ("q", "quit", "exit"):
            return False

        elif cmd == "zero":  # zero <id>
            m = get_motor(parts[1])
            print_telemetry(m.set_zero_position())
            print(f"Permanent zero saved for Motor {m.motor_id}.")

        elif cmd == "status":  # status <id>
            targets = [get_motor(parts[1])] if len(parts) > 1 else robotMotors.values()
            for m in targets:
                print_telemetry(m.get_telemetry())

        elif cmd == "v":  # v <id> <rad/s>
            m = get_motor(parts[1])
            m.set_default_speed(float(parts[2]))
            print(f"Motor {m.motor_id} default speed: {m.default_speed_rad:.2f} rad/s")

        elif cmd == "t":  # t <id> <Nm>
            m = get_motor(parts[1])
            telem = m.set_max_torque(float(parts[2]))
            print(f"Motor {m.motor_id} max torque: {m.max_torque_nm:.2f} Nm")
            print_telemetry(telem)

        # As of now, the goal command only works on the joint space and not in "real" space.

        # elif cmd == "goal" & len(robotMotors) > 1 :  # goal <base deg> <tilt deg>
        #     base_deg, tilt_deg = float(parts[1]), float(parts[2])
        #     check_limit(base_m, base_deg)
        #
        #     delta_1 = base_deg - base_m.current_pos_deg
        #     delta_2 = tilt_deg - motor_o4.current_pos_deg
        #
        #     # Leave as 1.0 rad / s for now.
        #
        #     duration = (math.pi / 2) * (max(delta_1, delta_2) / 57.2958)
        #
        #     base_m.set_target(base_deg, trajectory_duration=duration)
        #     motor_o4.set_target(tilt_deg, trajectory_duration=duration)

        else:  # <id> <deg> [rad/s]
            m = get_motor(parts[0])

            target_deg = float(parts[1])
            speed = float(parts[2]) if len(parts) > 2 else None
            check_limit(m, target_deg)

            m.set_target(target_deg, speed_rad=speed)

    except IndexError:
        print("Missing argument. Type a command like: 1 45, v 1 0.5, goal 30 -20")
    except (ValueError, KeyError) as e:
        print(f"Invalid command: {e}")
    return True


def main():
    parser = argparse.ArgumentParser(description="RobStride Motor Controller")
    parser.add_argument("--id", type=int, nargs="+", default=127, help="Target Motor CAN ID (1-127, default: 127)")
    args = parser.parse_args()

    for motor_id in args.id:
        if not (1 <= motor_id <= 127):
            print("Motor ID is out of range.")
            return

    def handle_signal(signum, frame):
        sys.exit(0)

    signal.signal(signal.SIGTERM, handle_signal)
    signal.signal(signal.SIGHUP, handle_signal)

    for motor_id in args.id:
        print(f"Connecting to Motor {motor_id} via non-blocking pyusb driver...")

    try:
        with CandleLightBus() as bus:

            robotMotors = []

            #TODO increase the amount of cases until we have all 6 motors
            for motor_id in args.id:
                match motor_id:
                    case 6:
                         robotMotors.append(RobStrideMotor(motor_id=motor_id, bus=bus, max_torque_nm=3.0, default_speed_rad=1.5))
                    case 2:
                        robotMotors.append(RobStrideMotor(motor_id=motor_id, bus=bus, max_torque_nm=3.0, default_speed_rad=1.5))
                    case 7:
                        robotMotors.append(RobStrideMotor(motor_id=motor_id, bus=bus,max_torque_nm=3.0, default_speed_rad=1.5))
                    case _:
                        pass

            telem = []

            for robot in robotMotors:
                if robot is not None:
                    telem.append(robot)

            if len(telem) > 0:
                for motor in telem:
                    telem.remove(motor)
                    telem.append(motor.init_motor())

            for motors in telem:
                if motors is None:
                    telem.remove(motors)
            
 
            print(f"\nReady! Controlling Motor {args.id} (Commands can be entered mid-move):")

            print(
                f"  - <motor id> <deg>            -> Move to angle at current speed (rad/s)")
            print("  - <motor id> <deg> <rad/s>    -> Move to angle at custom speed (e.g., 180 0.5)")
            print(
                f"  - v <motor id> <rad/s>        -> Set default travel speed ")
            print(f"  - t <motor id> <Nm>           -> Set max torque limit (Nm)")
            print("  - status <motor id>          -> Print current telemetry")
            print("  - zero <motor id>            -> Save current mechanical angle as permanent 0.0 deg")
            print("  - q                -> Disable motor and exit\n")
            print(" - goal <angle 1> <angle 2>             -> Set goal angle for base and tilt, respectively")

            sys.stdout.write(f"[Motor {args.id}] Command> ")
            sys.stdout.flush()

            last_print = 0.0
            was_moving = False

            PROMPT = "<Command> "

            # Warning: Both motors MUST be instantiated at the same time! There is no checks done for undeclared references.
            while True:
                ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                if ready:
                    line = sys.stdin.readline()
                    if not line:
                        break
                    if not handle_command(line, robotMotors):
                        break
                    sys.stdout.write(PROMPT)
                    sys.stdout.flush()

                for motor in robotMotors:
                    motor.update()

                now = time.monotonic()
                any_moving = any(m.is_moving for m in robotMotors)

                if any_moving:
                    was_moving = True
                    if (now - last_print) >= 0.25:
                        print_telemetry(telem)
                        sys.stdout.write(PROMPT)
                        sys.stdout.flush()
                        last_print = now

                elif was_moving:  # the last moving motor just stopped
                    was_moving = False
                    print_telemetry(telem)  # print the final resting positions once
                    sys.stdout.write(PROMPT)
                    sys.stdout.flush()

                time.sleep(0.04)

    except (KeyboardInterrupt, EOFError, SystemExit):
        print("\nInterrupted by user.")
    except Exception as e:
        print(f"\nError: {e}")
        traceback.print_exc()  # shows the exact file/line of any future error

    print("Motor disabled and USB adapter closed cleanly.")
    
if __name__ == "__main__":
    main()