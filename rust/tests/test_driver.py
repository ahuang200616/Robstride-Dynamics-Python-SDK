"""Smoke tests for the Rust driver through its Python API, on the simulated bus."""
import time

import pytest

from robstride_driver import CandleLightBus, RobStrideMotor


@pytest.fixture
def bus():
    with CandleLightBus(backend="sim") as b:
        yield b


def make(bus, motor_id=6, model="rs-03", **kw):
    return RobStrideMotor(motor_id=motor_id, bus=bus, model=model, **kw)


def test_model_required(bus):
    with pytest.raises(ValueError):
        RobStrideMotor(motor_id=6, bus=bus)


def test_unknown_model(bus):
    with pytest.raises(ValueError):
        RobStrideMotor(motor_id=6, bus=bus, model="rs-99")


def test_init_and_telemetry(bus):
    m = make(bus)
    t = m.init_motor()
    assert t["motor_id"] == 6
    assert t["fault_code"] == 0
    assert set(t) >= {"fault_str", "pos_deg", "vel_rad", "torque_nm", "temp_c"}
    assert m.last_telemetry["motor_id"] == 6


def test_move_completes(bus):
    m = make(bus, default_speed_rad=3.0)
    m.init_motor()
    m.set_target(30)
    assert m.is_moving
    deadline = time.time() + 5
    while m.is_moving and time.time() < deadline:
        m.update()
        time.sleep(0.02)
    assert not m.is_moving
    assert abs(m.get_telemetry()["pos_deg"] - 30) < 1.0


def test_numeric_string_target(bus):
    m = make(bus)
    m.init_motor()
    m.set_target("10")
    assert m.is_moving


def test_out_of_range_rejected(bus):
    m = make(bus)
    m.init_motor()
    with pytest.raises(ValueError):
        m.set_target(500)


def test_torque_clamped_to_model_peak(bus):
    m = make(bus, model="edulite05")
    m.init_motor()
    m.set_max_torque(100)
    assert m.max_torque_nm == pytest.approx(6.0)


def test_disable_never_raises(bus):
    m = make(bus)
    m.disable()


def test_unconnected_bus_raises():
    b = CandleLightBus(backend="sim")
    m = RobStrideMotor(motor_id=6, bus=b, model="rs-03")
    with pytest.raises(RuntimeError):
        m.init_motor()


def test_duplicate_id(bus):
    make(bus, 6)
    with pytest.raises(ValueError):
        make(bus, 6)


def test_unknown_backend():
    with pytest.raises(ValueError):
        CandleLightBus(backend="bogus")


def test_raw_frames(bus):
    bus.send_frame(0x00FD0006, [])  # type 0 get-device-id broadcast-style probe
    bus.recv_frame(5)
