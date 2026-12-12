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
    if isinstance(telem, dict):
        telem = [telem]

    for motors in telem:
        if motors is None:
            continue
        print(
            f"\rTelemetry [ID {motors['motor_id']}] -> "
            f"Pos: {motors['pos_deg']:+6.1f} deg | "
            f"Vel: {motors['vel_rad']:+5.2f} rad/s | "
            f"Torque: {motors['torque_nm']:+5.2f} Nm | "
            f"Temp: {motors['temp_c']:4.1f} C | "
            f"Fault: {motors['fault_str']}"
        )


def handle_command(user_in, robotMotors):
    parts = user_in.strip().lower().replace(",", " ").replace("=", " ").split()

    if not parts:
        return True

    BASE_LIMIT = 90.0

    def get_motor(id_str):
        motor_id = int(id_str)
        for motor_z in robotMotors:
            if motor_id == motor_z.motor_id:
                return motor_z
        raise ValueError(f"No active motor with ID {motor_id}")

    # Right now, this only applies to the base motor.
    # TODO implement a dynamic system for determining limits.
    def check_limit(motor, deg):
        if motor.motor_id == 6 and not (-BASE_LIMIT <= deg <= BASE_LIMIT):
            raise ValueError(f"Base angle {deg} out of safe range (-90 to 90 deg).")

    cmd = parts[0]

    try:
        if cmd in ("q", "quit", "exit"):
            return False

        elif cmd == "zero":  # zero <id>
            m = get_motor(parts[1])
            print_telemetry(m.set_zero_position())
            print(f"Permanent zero saved for Motor {m.motor_id}.")

        elif cmd == "status":  # status [id]
            targets = [get_motor(parts[1])] if len(parts) > 1 else robotMotors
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

        elif cmd =="h":
            print("  - <motor id> <deg>            -> Move to angle at current speed (rad/s)")
            print("  - <motor id> <deg> <rad/s>    -> Move to angle at custom speed (e.g., 2 45 0.5)")
            print("  - v <motor id> <rad/s>        -> Set default travel speed")
            print("  - t <motor id> <Nm>           -> Set max torque limit (Nm)")
            print("  - status [motor id]           -> Print current telemetry")
            print("  - zero <motor id>             -> Save current mechanical angle as permanent 0.0 deg")
            print("  - goal <motor id 1> <deg> <motor id 2> <deg> ... <motor id n> <deg>  -> Set a goal position in JOINT space (deg).")
            print("  - q                           -> Disable motor and exit\n")

        elif cmd == "goal":
            if len(parts) < 5: raise ValueError("The goal command requires at least two motors.")

            # Motor IDs are the ODD element (incl > 0 -> After "goal" kwarg) of the parts array
            # Goal deg are the EVEN element of the parts array.
            for i in range(len(parts) - 1):
                if i % 2 != 0:
                    for motorID in robotMotors:
                        if parts[i] == motorID.motor_id:
                            motorID.set_target(parts[i + 1])  #omg please dont get OOB error
                        else:
                            print(f"Please note that motor {i} is not valid motor ID. Skipping over.")
                            continue

        else:  # <id> <deg> [rad/s]
            m = get_motor(parts[0])

            target_deg = float(parts[1])
            speed = float(parts[2]) if len(parts) > 2 else None
            check_limit(m, target_deg)

            m.set_target(target_deg, speed_rad=speed)

    except IndexError:
        print("Missing argument. Type a command like: 2 45, v 2 0.5, t 2 3")
    except (ValueError, KeyError) as e:
        print(f"Invalid command: {e}")
    return True


def main():
    parser = argparse.ArgumentParser(description="RobStride Motor Controller")
    parser.add_argument("--id", type=int, nargs="+", default=[127], help="Target Motor CAN ID(s) (1-127, default: 127)")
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
        print(f"Connecting to Motor {motor_id}...")

    try:
        with CandleLightBus() as bus:

            robotMotors = []

            #TODO modify max_torque, default_speed_rad to match motor specs

            # RobStride per-model limits
            #
            # Model       | hw_max_torque_nm | t_min / t_max (Nm) | v_min / v_max (rad/s)
            # ------------+------------------+--------------------+----------------------
            # RS01        |               17 |               ±17  |                 ±44
            # RS03        |               60 |               ±60  |                 ±20
            # RS04        |              120 |              ±120  |                 ±15
            # EduLite 05  |                6 |                ±6  |                 ±50
            #

            # Motor assignments:

            # ID        | Motor | Purpose
            # ----------+-------+--------
            # 2         | Tilt  | Shoulder Tilt M2 O4 - Confirmed
            # 16        | Base  | Rotates the entire assembly M1 O4 - Confirmed
            # 7         | EndE  | End Effector M6 EduLite O5 - Confirmed
            # 9         | EndE2 | Wristroll M5 EduLite O5 - Confirmed
            # 11        | ETilt | Elbow Tilt M3 O3 - Confirmed
            # 14        | WTilt | Wrist tilt M4 O1 - Confirmed
            #

            for motor_id in args.id:
                match motor_id:
                    case 6:
                        robotMotors.append(
                            RobStrideMotor(motor_id=motor_id, bus=bus, model="rs-03", max_torque_nm=17.0, default_speed_rad=1.5))
                    case 2:
                        robotMotors.append(
                            RobStrideMotor(motor_id=motor_id, bus=bus, model="rs-04", max_torque_nm=17.0, default_speed_rad=1.5))
                    case 7 | 9:
                        robotMotors.append(
                            RobStrideMotor(motor_id=motor_id, bus=bus, model="edulite05", max_torque_nm=3.0, default_speed_rad=1.5))
                    case 11:
                        robotMotors.append(
                            RobStrideMotor(motor_id=motor_id, bus=bus, model="rs-03", max_torque_nm=3.0, default_speed_rad=1.5))
                    case 14:
                        robotMotors.append(
                            RobStrideMotor(motor_id=motor_id, bus=bus, model="rs-01", max_torque_nm=3.0, default_speed_rad=1.5))
                    case _:
                        print(f"Warning: no configuration for motor ID {motor_id}; skipping.")

            if not robotMotors:
                print("No configured motors selected. Exiting.")
                return

            for motor in robotMotors:
                motor.init_motor()

            active_ids = [m.motor_id for m in robotMotors]
            print(f"\nReady! Controlling Motor {active_ids} (Commands can be entered mid-move):")

            print("  - h            -> Lists commands")

            print("  - <motor id> <deg>            -> Move to angle at current speed (rad/s)")
            print("  - <motor id> <deg> <rad/s>    -> Move to angle at custom speed (e.g., 2 45 0.5)")
            print("  - v <motor id> <rad/s>        -> Set default travel speed")
            print("  - t <motor id> <Nm>           -> Set max torque limit (Nm)")
            print("  - status [motor id]           -> Print current telemetry")
            print("  - zero <motor id>             -> Save current mechanical angle as permanent 0.0 deg")
            print("  - goal <motor id 1> <deg> <motor id 2> <deg> ... <motor id n> <deg>  -> Set a goal position in JOINT space (deg).")
            print("  - q                           -> Disable motor and exit\n")

            last_print = 0.0
            was_moving = False

            PROMPT = "<Command> "
            sys.stdout.write(PROMPT)
            sys.stdout.flush()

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
                        print_telemetry([m.last_telemetry for m in robotMotors])
                        sys.stdout.write(PROMPT)
                        sys.stdout.flush()
                        last_print = now

                elif was_moving:  # the last moving motor just stopped
                    was_moving = False
                    print_telemetry([m.last_telemetry for m in robotMotors])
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
