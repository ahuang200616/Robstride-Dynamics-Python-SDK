#!/usr/bin/env python3
import math
import struct
import time
import usb.core
import usb.util


class CandleLightBus:
    """Manages a single shared pyusb connection to the candleLight USB-to-CAN adapter."""

    VENDOR_ID = 0x1D50
    PRODUCT_ID = 0x606F

    _BREQ_HOST_FORMAT = 0
    _BREQ_BITTIMING = 1
    _BREQ_MODE = 2

    _MODE_RESET = 0
    _MODE_START = 1
    _CAN_EFF_FLAG = 0x80000000

    def __init__(self):
        self.dev = None
        self.ep_out = 0x02
        self.ep_in = 0x81
        self.motors = {}

    def register_motor(self, motor):
        self.motors[motor.motor_id] = motor

    def connect(self):
        if self.dev is not None:
            return

        self.dev = usb.core.find(idVendor=self.VENDOR_ID, idProduct=self.PRODUCT_ID)
        if self.dev is None:
            raise RuntimeError("candleLight adapter (1d50:606f) not found on USB bus.")

        if self.dev.is_kernel_driver_active(0):
            try:
                self.dev.detach_kernel_driver(0)
            except Exception:
                pass

        self.dev.set_configuration()
        usb.util.claim_interface(self.dev, 0)

        reset_payload = struct.pack("<II", self._MODE_RESET, 0)
        self.dev.ctrl_transfer(0x41, self._BREQ_MODE, 0, 0, reset_payload, timeout=500)
        time.sleep(0.05)

        host_fmt = struct.pack("<I", 0x0000BEEF)
        self.dev.ctrl_transfer(0x41, self._BREQ_HOST_FORMAT, 0, 0, host_fmt, timeout=500)

        bittiming = struct.pack("<IIIII", 1, 12, 2, 1, 3)
        self.dev.ctrl_transfer(0x41, self._BREQ_BITTIMING, 0, 0, bittiming, timeout=500)

        start_payload = struct.pack("<II", self._MODE_START, 0)
        self.dev.ctrl_transfer(0x41, self._BREQ_MODE, 0, 0, start_payload, timeout=500)
        time.sleep(0.05)
        self.drain_rx()

    def send_frame(self, arb_id, data_bytes):
        can_id = arb_id | self._CAN_EFF_FLAG
        padded_data = bytes(data_bytes) + bytes(8 - len(data_bytes))
        packet = struct.pack(
            "<IIBBBB8s",
            0x00000001,
            can_id,
            len(data_bytes),
            0,
            0,
            0,
            padded_data,
        )
        self.dev.write(self.ep_out, packet, timeout=200)

    def drain_rx(self):
        """Reads all queued 20-byte frames and routes telemetry to the matching motor ID."""
        if self.dev is None:
            return
        while True:
            try:
                raw = self.dev.read(self.ep_in, 64, timeout=2)
                for offset in range(0, len(raw) - 19, 20):
                    echo_id, can_id_raw, dlc, _, _, _, data = struct.unpack(
                        "<IIBBBB8s", bytes(raw[offset : offset + 20])
                    )
                    if echo_id != 0xFFFFFFFF:
                        continue
                    arb_id = can_id_raw & 0x1FFFFFFF
                    comm_type = (arb_id >> 24) & 0x1F
                    if comm_type == 2 and dlc >= 8:
                        sender_id = (arb_id >> 8) & 0xFF
                        motor = self.motors.get(sender_id)
                        if motor is not None:
                            motor._handle_telemetry(arb_id, data)
            except usb.core.USBTimeoutError:
                break
            except Exception:
                break

    def close(self):
        if self.dev is None:
            return

        for motor in list(self.motors.values()):
            try:
                motor.disable()
            except Exception:
                pass

        dev = self.dev
        self.dev = None

        try:
            reset_payload = struct.pack("<II", self._MODE_RESET, 0)
            dev.ctrl_transfer(0x41, self._BREQ_MODE, 0, 0, reset_payload, timeout=500)
        except Exception:
            pass

        try:
            usb.util.release_interface(dev, 0)
        except Exception:
            pass
        try:
            usb.util.dispose_resources(dev)
        except Exception:
            pass

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()


class RobStrideMotor:
    """Non-blocking RobStride actuator controller supporting single or shared CAN buses."""

    FAULT_NAMES = {
        0: "UNDERVOLTAGE",
        1: "OVERCURRENT",
        2: "OVERTEMP",
        3: "ENCODER_ERR",
        4: "HALL_ERR",
        5: "UNCALIBRATED",
    }

    def __init__(
        self,
        motor_id=127,
        bus=None,
        master_id=0xFD,
        max_torque_nm=3.0,
        default_speed_rad=1.5,
        hw_max_torque_nm=17.0,
        hw_max_speed_rad=5.0,
    ):
        self.motor_id = motor_id
        self.master_id = master_id
        self._owns_bus = bus is None
        self.bus = bus if bus is not None else CandleLightBus()
        self.bus.register_motor(self)

        self.hw_max_torque_nm = hw_max_torque_nm
        self.hw_max_speed_rad = hw_max_speed_rad
        self.default_speed_rad = self._clamp(default_speed_rad, 0.05, hw_max_speed_rad)
        self.max_torque_nm = self._clamp(max_torque_nm, 0.1, hw_max_torque_nm)

        self.p_min, self.p_max = -4.0 * math.pi, 4.0 * math.pi
        self.v_min, self.v_max = -44.0, 44.0
        self.t_min, self.t_max = -17.0, 17.0

        self.current_pos_deg = 0.0
        self.last_telemetry = None

        self._traj_active = False
        self._traj_start_deg = 0.0
        self._traj_target_deg = 0.0
        self._traj_start_time = 0.0
        self._traj_duration = 0.0
        self._settle_count = 0

    @staticmethod
    def _clamp(val, low, high):
        return max(low, min(high, float(val)))

    @staticmethod
    def _uint_to_float(x_int, x_min, x_max, bits):
        span = x_max - x_min
        return (float(x_int) * span / float((1 << bits) - 1)) + x_min

    def _decode_faults(self, fault_mask):
        if fault_mask == 0:
            return "0x00 (OK)"
        active = [name for bit, name in self.FAULT_NAMES.items() if fault_mask & (1 << bit)]
        return f"0x{fault_mask:02X} ({', '.join(active)})"

    def _handle_telemetry(self, arb_id, data):
        fault_mask = (arb_id >> 16) & 0x3F
        pos_raw, vel_raw, torq_raw, temp_raw = struct.unpack(">HHHH", data)

        telem = {
            "motor_id": self.motor_id,
            "fault_code": fault_mask,
            "fault_str": self._decode_faults(fault_mask),
            "pos_deg": math.degrees(self._uint_to_float(pos_raw, self.p_min, self.p_max, 16)),
            "vel_rad": self._uint_to_float(vel_raw, self.v_min, self.v_max, 16),
            "torque_nm": self._uint_to_float(torq_raw, self.t_min, self.t_max, 16),
            "temp_c": temp_raw / 10.0,
        }
        self.current_pos_deg = telem["pos_deg"]
        self.last_telemetry = telem

    def _send_and_drain(self, arb_id, data_bytes):
        self.bus.send_frame(arb_id, data_bytes)
        time.sleep(0.003)
        self.bus.drain_rx()
        return self.last_telemetry

    def _write_param_uint8(self, index, val):
        arb_id = (0x12 << 24) | (self.master_id << 8) | self.motor_id
        data = list(struct.pack("<HHBBBB", index, 0x0000, int(val), 0x00, 0x00, 0x00))
        return self._send_and_drain(arb_id, data)

    def _write_param_float(self, index, val):
        arb_id = (0x12 << 24) | (self.master_id << 8) | self.motor_id
        data = list(struct.pack("<HHf", index, 0x0000, float(val)))
        return self._send_and_drain(arb_id, data)

    def init_motor(self):
        if self._owns_bus:
            self.bus.connect()
        self._write_param_uint8(0x7005, 1)
        time.sleep(0.03)
        telem = self.enable()
        time.sleep(0.03)
        self._write_param_float(0x7017, 10.0)
        time.sleep(0.02)
        self.set_max_torque(self.max_torque_nm)
        time.sleep(0.02)
        return self.get_telemetry() or telem

    def enable(self):
        arb_id = (0x03 << 24) | (self.master_id << 8) | self.motor_id
        self.bus.send_frame(arb_id, [0x00] * 8)
        time.sleep(0.05)
        self.bus.drain_rx()
        self._traj_target_deg = self.current_pos_deg
        return self.last_telemetry

    def disable(self):
        self._traj_active = False
        if self.bus is None or self.bus.dev is None:
            return None
        arb_id = (0x04 << 24) | (self.master_id << 8) | self.motor_id
        try:
            return self._send_and_drain(arb_id, [0x00] * 8)
        except Exception:
            return None

    def set_zero_position(self):
        self.disable()
        time.sleep(0.05)
        arb_id = (0x06 << 24) | (self.master_id << 8) | self.motor_id
        self._send_and_drain(arb_id, [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        time.sleep(0.1)
        return self.enable()

    def set_max_torque(self, torque_nm):
        self.max_torque_nm = self._clamp(torque_nm, 0.1, self.hw_max_torque_nm)
        return self._write_param_float(0x700B, self.max_torque_nm)

    def set_default_speed(self, speed_rad):
        self.default_speed_rad = self._clamp(speed_rad, 0.05, self.hw_max_speed_rad)

    def set_target(self, target_deg, speed_rad=None, trajectory_duration = None):
        target_deg = self._clamp(target_deg, -90, 90)

        active_speed = self._clamp(
            speed_rad if speed_rad is not None else self.default_speed_rad,
            0.05,
            self.hw_max_speed_rad,
        )

        self._traj_start_deg = self.current_pos_deg
        self._traj_target_deg = target_deg
        self._traj_start_time = time.monotonic()

        speed_deg_s = math.degrees(active_speed)
        # Scale duration by pi/2 so peak velocity of the S-curve matches active_speed

        if (trajectory_duration is not None) and (trajectory_duration > 0):
            self._traj_duration = float(trajectory_duration)
        else:
            self._traj_duration = (abs(target_deg - self._traj_start_deg) / max(1.0, speed_deg_s)) * (math.pi / 2.0)

        self._traj_active = True
        self._settle_count = 0

    @property
    def is_moving(self):
        return self._traj_active

    def update(self):
        if self._traj_active:
            elapsed = time.monotonic() - self._traj_start_time
            if self._traj_duration > 0.0 and elapsed < self._traj_duration:
                alpha = elapsed / self._traj_duration
                smooth_alpha = 0.5 * (1.0 - math.cos(math.pi * alpha))
                waypoint_deg = self._traj_start_deg + (self._traj_target_deg - self._traj_start_deg) * smooth_alpha
                self._write_param_float(0x7016, math.radians(waypoint_deg))
            else:
                self._write_param_float(0x7016, math.radians(self._traj_target_deg))
                self._settle_count += 1
                if self._settle_count >= 4:
                    self._traj_active = False
        return self.last_telemetry

    def get_telemetry(self):
        hold_deg = self._traj_target_deg if self._traj_active else self.current_pos_deg
        return self._write_param_float(0x7016, math.radians(hold_deg))

    def close(self):
        self.disable()
        if self._owns_bus:
            self.bus.close()

    def __enter__(self):
        self.init_motor()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
