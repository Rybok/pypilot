import math
import struct
from types import SimpleNamespace

import pytest

import boatimu
from pypilot import quaternion, sense_hat


class FakeBus:
    def __init__(self, regs):
        self.regs = dict(regs)
        self.writes = []

    def read_byte_data(self, addr, reg):
        key = (addr, reg)
        if key not in self.regs:
            raise OSError(addr, reg)
        return self.regs[key]

    def write_byte_data(self, addr, reg, val):
        self.writes.append((addr, reg, val))
        self.regs[(addr, reg)] = val

    def read_i2c_block_data(self, addr, reg, length):
        return [self.regs.get((addr, reg + i), 0) for i in range(length)]


def hat_registers(accel=(0, 0, 16384), gyro=(0, 0, 0), mag=(200, 0, 0), who=0x05):
    regs = {
        (0x6B, 0x00): who,
        (0x0C, 0x00): 0x48,
        (0x0C, 0x01): 0x0C,
        (0x0C, 0x10): 0x01,
    }
    for i, byte in enumerate(struct.pack('<hhhhhh', *(accel + gyro))):
        regs[(0x6B, 0x35 + i)] = byte
    for i, byte in enumerate(struct.pack('<hhhBB', mag[0], mag[1], mag[2], 0, 0)):
        regs[(0x0C, 0x11 + i)] = byte
    return regs


def test_decode_qmi8658_scales_and_sign():
    block = struct.pack('<hhhhhh', 0, 0, 16384, 0, 0, -128)
    accel, gyro = sense_hat.decode_qmi8658(block)
    assert accel == pytest.approx([0, 0, 1])
    # Chip -128 is clockwise about Z-up; heading rate is positive clockwise.
    assert gyro[2] == pytest.approx(math.radians(1))


def test_decode_ak09918_microtesla_and_overflow():
    block = struct.pack('<hhhBB', 200, -100, 0, 0, 0)
    assert sense_hat.decode_ak09918(block) == pytest.approx([30, -15, 0])
    overflow = struct.pack('<hhhBB', 1, 2, 3, 0, 0x08)
    assert sense_hat.decode_ak09918(overflow) is None


def test_probe_requires_both_chips():
    assert sense_hat.probe(FakeBus(hat_registers())) == 0x6B
    assert sense_hat.probe(FakeBus(hat_registers(who=0x71))) is None
    regs = hat_registers()
    del regs[(0x0C, 0x01)]
    assert sense_hat.probe(FakeBus(regs)) is None


def test_euler_roundtrip():
    pose = (0.3, -0.2, 1.2)
    assert quaternion.toeuler(sense_hat.from_euler(*pose)) == pytest.approx(pose)


def _fuse(accel, gyro, mag, **kwargs):
    fusion = sense_hat.RTQFFusion()
    fusion.slerp_power = kwargs.pop('slerp', 1)
    settings = kwargs.pop('settings', sense_hat.IMUSettings())
    if not kwargs.get('compass', True):
        fusion.compass_enable = False
    data, _cal = fusion.update(accel, gyro, mag, True, 0.0, settings)
    data2, cal = fusion.update(accel, gyro, mag, True, kwargs.get('dt', 0.05), settings)
    return data, data2, cal, fusion


def test_level_north_is_identity_pose():
    _first, data, _cal, _fusion = _fuse([0, 0, 1], [0, 0, 0], [30, 0, 40])
    roll, pitch, heading = quaternion.toeuler(data['fusionQPose'])
    assert (roll, pitch, heading) == pytest.approx((0, 0, 0), abs=1e-6)


def test_mag_to_the_east_is_heading_ninety():
    # Body Y is east. A field on -Y is north when the bow points east.
    _first, data, _cal, _fusion = _fuse([0, 0, 1], [0, 0, 0], [0, -30, 10])
    _roll, _pitch, heading = quaternion.toeuler(data['fusionQPose'])
    assert heading == pytest.approx(math.pi / 2, abs=1e-6)


def test_accel_tilt_sets_roll():
    roll = math.radians(20)
    accel = [0, math.sin(roll), math.cos(roll)]
    _first, data, _cal, _fusion = _fuse(accel, [0, 0, 0], [30, 0, 0])
    got = quaternion.toeuler(data['fusionQPose'])
    assert got[0] == pytest.approx(roll, abs=1e-6)
    assert got[1] == pytest.approx(0, abs=1e-6)


def test_gyro_yaw_is_integrated_in_radians():
    fusion = sense_hat.RTQFFusion()
    fusion.compass_enable = False
    fusion.slerp_power = 0
    settings = sense_hat.IMUSettings()
    fusion.update([0, 0, 1], [0, 0, 0], [0, 0, 0], False, 0.0, settings)
    data, _cal = fusion.update([0, 0, 1], [0, 0, 0.2], [0, 0, 0], False, 0.5, settings)
    heading = quaternion.toeuler(data['fusionQPose'])[2]
    # RTQF integrates the quaternion to first order, same as RTIMU, so the
    # heading is gyro * dt minus a fraction of a milliradian.
    assert heading == pytest.approx(0.1, abs=1e-3)


def test_calibration_is_applied_to_fusion_only():
    settings = sense_hat.IMUSettings()
    settings.AccelCalMin = (0.3 - 1, -1, -1)
    settings.AccelCalMax = (0.3 + 1, 1, 1)
    settings.CompassCalEllipsoidOffset = (10, 0, 0)
    settings.GyroBiasValid = True
    settings.GyroBias = (0, 0, 0.2)

    fusion = sense_hat.RTQFFusion()
    fusion.slerp_power = 1
    raw_accel = [0.3, 0, 1]
    raw_mag = [10, 30, 0]
    data, cal = fusion.update(raw_accel, [0, 0, 0.2], raw_mag, True, 1.0, settings)

    assert data['accel'] == raw_accel
    assert data['compass'] == raw_mag
    assert data['gyro'][2] == pytest.approx(0, abs=1e-9)
    assert cal == pytest.approx([0, 0, 1])
    _roll, pitch, heading = quaternion.toeuler(data['fusionQPose'])
    assert pitch == pytest.approx(0, abs=1e-6)
    assert heading == pytest.approx(-math.pi / 2, abs=1e-6)
    assert sense_hat.accel_residuals(cal, data['fusionQPose']) == pytest.approx((0, 0, 0), abs=1e-6)


def _bare_imu():
    imu = boatimu.IMU.__new__(boatimu.IMU)
    imu.client = SimpleNamespace(watch=lambda *_a, **_k: None, register=lambda value: value)
    return imu


def test_boatimu_selects_sense_hat_when_present(monkeypatch):
    hat = sense_hat.SenseHatIMU(FakeBus(hat_registers()), 0x6B)
    monkeypatch.setattr(boatimu.sense_hat, 'open_sense_hat', lambda: hat)
    monkeypatch.setattr(boatimu, 'RTIMU', None)
    imu = _bare_imu()
    imu.setup()
    assert imu.sense is hat
    assert imu.rtimu is hat
    assert imu.s.IMUType == 1
    assert hat.fusion.slerp_power == pytest.approx(0.01)


def test_boatimu_reports_missing_driver(monkeypatch):
    monkeypatch.setattr(boatimu.sense_hat, 'open_sense_hat', lambda: None)
    monkeypatch.setattr(boatimu, 'RTIMU', None)
    imu = _bare_imu()
    imu.setup()
    assert imu.s is None
    assert imu.sense is None
    assert imu.read() is False


def test_driver_read_reports_level_board():
    bus = FakeBus(hat_registers())
    imu = sense_hat.SenseHatIMU(bus, 0x6B)
    assert imu.IMUName() == 'Sense HAT (C)'
    assert imu.IMUInit()
    assert (0x6B, 0x02, sense_hat.QMI8658_CTRL1) in bus.writes
    assert (0x6B, 0x08, sense_hat.QMI8658_CTRL7) in bus.writes
    assert (0x0C, sense_hat.AK09918_CNTL2, sense_hat.AK09918_CONTINUOUS_100HZ) in bus.writes
    assert imu.IMURead()
    data = imu.getIMUData()
    assert data['accel'] == pytest.approx([0, 0, 1])
    assert data['compass'] == pytest.approx([30, 0, 0])
    roll, pitch, heading = quaternion.toeuler(data['fusionQPose'])
    assert (roll, pitch, heading) == pytest.approx((0, 0, 0), abs=1e-5)
    assert imu.getAccelResiduals() == pytest.approx((0, 0, 0), abs=1e-5)
