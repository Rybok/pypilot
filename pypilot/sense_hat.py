#!/usr/bin/env python
#
#   Copyright (C) 2026 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

"""Waveshare Sense HAT (C) as the pypilot inertial sensor.

The autopilot needs a 9-axis IMU in the same shape RTIMU produces:
accelerometer in g (about +1 on Z when the board is level), gyroscope in
rad/s, magnetometer in microteslas, and a fusion quaternion. This module
reads the HAT's QMI8658C (accel + gyro, I2C 0x6B) and AK09918C (magnetometer,
I2C 0x0C) and runs the same RTQF fusion RTIMU uses.

The HAT's barometer (LPS22HB), humidity sensor (SHTC3), color sensor and
ADC are not used here. Steering does not read them. pypilot_sense_environment
publishes the barometer and humidity sensor to Signal K.

Requires I2C enabled and the python3-smbus package on the Pi.
"""

import math
import struct
import time

try:
    import quaternion
    import vector
except ImportError:
    from pypilot import quaternion, vector


QMI8658_ADDRS = (0x6B, 0x6A)
QMI8658_WHO_AM_I = 0x05
AK09918_ADDR = 0x0C
AK09918_WIA1 = 0x48
AK09918_WIA2 = 0x0C

# Vendor demo for this board writes CTRL1 = 0x60 (address auto-increment)
# and then reads the sample registers little-endian.
QMI8658_CTRL1 = 0x60
# 6-axis output rate code 0x06 is about 112 Hz. pypilot consumes 10 or 20 Hz.
QMI8658_ODR = 0x06
# ±2 g, same full scale RTIMU uses for the MPU-9250 path.
ACCEL_FS_CODE = 0
ACCEL_LSB_PER_G = (16384.0, 8192.0, 4096.0, 2048.0)[ACCEL_FS_CODE]
QMI8658_CTRL2 = (ACCEL_FS_CODE << 4) | QMI8658_ODR
# ±256 dps is the step nearest RTIMU's ±250 dps range.
GYRO_FS_CODE = 4
GYRO_LSB_PER_DPS = (2048.0, 1024.0, 512.0, 256.0, 128.0, 64.0, 32.0)[GYRO_FS_CODE]
QMI8658_CTRL3 = (GYRO_FS_CODE << 4) | QMI8658_ODR
# SyncSample plus accelerometer and gyroscope, matching the vendor demo.
QMI8658_CTRL7 = 0x83

MAG_UT_PER_LSB = 0.15

QMI8658_AX_L = 0x35
AK09918_ST1 = 0x10
AK09918_HXL = 0x11
AK09918_CNTL2 = 0x31
AK09918_CNTL3 = 0x32
AK09918_CONTINUOUS_100HZ = 0x08
AK09918_HOFL = 0x08


class IMUSettings:
    """Fields boatimu already writes into the RTIMU settings object."""

    def __init__(self):
        self.IMUType = 0
        self.CompassCalValid = False
        self.CompassCalEllipsoidOffset = (0, 0, 0)
        self.CompassCalEllipsoidValid = True
        self.AccelCalValid = True
        self.AccelCalMin = (-1, -1, -1)
        self.AccelCalMax = (1, 1, 1)
        self.GyroBiasValid = False
        self.GyroBias = (0, 0, 0)
        self.CompassAdjDeclination = 0


def _i16_le(block):
    return struct.unpack('<' + 'h' * (len(block) // 2), bytes(block[:len(block) // 2 * 2]))


def decode_qmi8658(block):
    """12-byte accel+gyro sample to g and rad/s.

    The chip's +Z points up and its rate is right-handed, so +gz is
    counter-clockwise viewed from above. Compass heading increases
    clockwise, so the yaw rate is negated.
    """
    ax, ay, az, gx, gy, gz = _i16_le(block[:12])
    g = 1.0 / ACCEL_LSB_PER_G
    rad = math.radians(1.0 / GYRO_LSB_PER_DPS)
    return [ax * g, ay * g, az * g], [gx * rad, gy * rad, -gz * rad]


def decode_ak09918(block):
    """8 bytes from HXL through ST2. None when the sample overflowed."""
    if block[7] & AK09918_HOFL:
        return None
    x, y, z = _i16_le(block[:6])
    return [x * MAG_UT_PER_LSB, y * MAG_UT_PER_LSB, z * MAG_UT_PER_LSB]


def calibrated_accel(raw, settings):
    """RTIMU CalibratedAccel: sphere center and radius from min/max."""
    if not settings.AccelCalValid:
        return list(raw)
    out = []
    for i in range(3):
        bias = (settings.AccelCalMin[i] + settings.AccelCalMax[i]) / 2.0
        scale = (settings.AccelCalMax[i] - settings.AccelCalMin[i]) / 2.0
        if scale == 0:
            out.append(raw[i] - bias)
        else:
            out.append((raw[i] - bias) / scale)
    return out


def calibrated_compass(raw, settings):
    """Hard-iron offset only. Published compass stays raw for the fitter."""
    if not raw or not settings.CompassCalEllipsoidValid:
        return list(raw) if raw else raw
    offset = settings.CompassCalEllipsoidOffset
    return [raw[i] - offset[i] for i in range(3)]


def calibrated_gyro(raw, settings):
    if not settings.GyroBiasValid:
        return list(raw)
    bias = settings.GyroBias
    return [raw[i] - bias[i] for i in range(3)]


def from_euler(roll, pitch, yaw):
    """RTIMU quaternion from roll, pitch, yaw. Inverse of quaternion.toeuler."""
    cx, sx = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cy, sy = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cz, sz = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return quaternion.normalize([
        cx * cy * cz + sx * sy * sz,
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz,
    ])


def _accel_to_euler(accel):
    ax, ay, az = vector.normalize(accel)
    roll = math.atan2(ay, az)
    pitch = -math.atan2(ax, math.sqrt(ay * ay + az * az))
    return roll, pitch


def _same_hemisphere(measured, state):
    index = max(range(4), key=lambda i: abs(measured[i]))
    if measured[index] * state[index] < 0:
        return [-c for c in measured]
    return measured


def _integrate(q, gyro, dt):
    x2, y2, z2 = gyro[0] / 2.0, gyro[1] / 2.0, gyro[2] / 2.0
    qs, qx, qy, qz = q
    return quaternion.normalize([
        qs + (-x2 * qx - y2 * qy - z2 * qz) * dt,
        qx + (x2 * qs + z2 * qy - y2 * qz) * dt,
        qy + (y2 * qs - z2 * qx + x2 * qz) * dt,
        qz + (z2 * qs + y2 * qx - x2 * qy) * dt,
    ])


def _fractional_rotation(delta, power):
    theta = math.acos(max(-1.0, min(1.0, delta[0])))
    if theta < 1e-8 or power == 0:
        return [1.0, 0.0, 0.0, 0.0]
    axis = [delta[1], delta[2], delta[3]]
    length = vector.norm(axis)
    if length < 1e-8:
        return [1.0, 0.0, 0.0, 0.0]
    axis = [c / length for c in axis]
    step = theta * power
    return [math.cos(step),
            axis[0] * math.sin(step),
            axis[1] * math.sin(step),
            axis[2] * math.sin(step)]


class RTQFFusion:
    """RTIMU RTQF: integrate the gyro, then slerp toward accel/mag pose."""

    def __init__(self):
        self.slerp_power = 0.01
        self.gyro_enable = True
        self.accel_enable = True
        self.compass_enable = True
        self.reset()

    def reset(self):
        self.q = None
        self.last_t = None

    def update(self, accel, gyro, mag, mag_valid, t, settings):
        declination = getattr(settings, 'CompassAdjDeclination', 0) or 0
        gyro = calibrated_gyro(gyro, settings)
        fused_accel = calibrated_accel(accel, settings)
        fused_mag = calibrated_compass(mag, settings) if mag_valid else None

        if self.accel_enable and vector.norm(fused_accel) > 1e-6:
            roll, pitch = _accel_to_euler(fused_accel)
        elif self.q is not None:
            roll, pitch, _yaw = quaternion.toeuler(self.q)
        else:
            roll, pitch = 0.0, 0.0

        previous_yaw = quaternion.toeuler(self.q)[2] if self.q is not None else 0.0
        if self.compass_enable and fused_mag and vector.norm(fused_mag) > 0:
            level = from_euler(roll, pitch, 0.0)
            rotated = quaternion.rotvecquat(fused_mag, level)
            yaw = -math.atan2(rotated[1], rotated[0]) - declination
        else:
            yaw = previous_yaw

        measured = _same_hemisphere(from_euler(roll, pitch, yaw), self.q or [1, 0, 0, 0])
        if self.q is None:
            self.q = measured
            self.last_t = t
        else:
            dt = t - self.last_t
            self.last_t = t
            if dt > 0:
                if self.gyro_enable:
                    self.q = _integrate(self.q, gyro, dt)
                delta = quaternion.multiply(quaternion.conjugate(self.q), measured)
                step = _fractional_rotation(delta, self.slerp_power)
                self.q = quaternion.normalize(quaternion.multiply(self.q, step))

        return {
            'accel': list(accel),
            'gyro': gyro,
            'compass': list(mag) if mag else [0.0, 0.0, 0.0],
            'fusionQPose': tuple(self.q),
            'timestamp': t,
        }, fused_accel


def accel_residuals(accel, q):
    """RTIMU getAccelResiduals: gravity removed, then negated."""
    rotated = quaternion.rotvecquat((0, 0, 1), quaternion.conjugate(q))
    return tuple(-(accel[i] - rotated[i]) for i in range(3))


def probe(bus, addresses=QMI8658_ADDRS):
    """Return the QMI8658 address when this HAT's IMU and magnetometer answer."""
    for addr in addresses:
        try:
            who = bus.read_byte_data(addr, 0x00)
        except OSError:
            continue
        if who != QMI8658_WHO_AM_I:
            continue
        try:
            company = bus.read_byte_data(AK09918_ADDR, 0x00)
            device = bus.read_byte_data(AK09918_ADDR, 0x01)
        except OSError:
            return None
        if company == AK09918_WIA1 and device == AK09918_WIA2:
            return addr
        return None
    return None


class SenseHatIMU:
    """RTIMU-shaped driver so boatimu can use the HAT without a second code path."""

    def __init__(self, bus, qmi_addr):
        self.bus = bus
        self.qmi_addr = qmi_addr
        self.settings = IMUSettings()
        self.fusion = RTQFFusion()
        self._data = None
        self._cal_accel = [0.0, 0.0, 1.0]
        self._mag = [0.0, 0.0, 0.0]

    def IMUName(self):
        return 'Sense HAT (C)'

    def IMUInit(self):
        try:
            who = self.bus.read_byte_data(self.qmi_addr, 0x00)
            if who != QMI8658_WHO_AM_I:
                return False
            # Sensors must be off before the output rate changes.
            self.bus.write_byte_data(self.qmi_addr, 0x08, 0x00)
            self.bus.write_byte_data(self.qmi_addr, 0x02, QMI8658_CTRL1)
            self.bus.write_byte_data(self.qmi_addr, 0x03, QMI8658_CTRL2)
            self.bus.write_byte_data(self.qmi_addr, 0x04, QMI8658_CTRL3)
            self.bus.write_byte_data(self.qmi_addr, 0x06, 0x00)
            self.bus.write_byte_data(self.qmi_addr, 0x08, QMI8658_CTRL7)

            if self.bus.read_byte_data(AK09918_ADDR, 0x01) != AK09918_WIA2:
                return False
            self.bus.write_byte_data(AK09918_ADDR, AK09918_CNTL3, 0x01)
            time.sleep(0.01)
            self.bus.write_byte_data(AK09918_ADDR, AK09918_CNTL2, AK09918_CONTINUOUS_100HZ)
            time.sleep(0.02)
        except OSError as e:
            print('Sense HAT (C) init failed', e)
            return False
        self.fusion.reset()
        self.settings.IMUType = 1
        return True

    def IMURead(self):
        try:
            block = self.bus.read_i2c_block_data(self.qmi_addr, QMI8658_AX_L, 12)
            if len(block) < 12:
                return False
            accel, gyro = decode_qmi8658(block)
            mag_valid = False
            status = self.bus.read_byte_data(AK09918_ADDR, AK09918_ST1)
            if status & 0x01:
                mag_block = self.bus.read_i2c_block_data(AK09918_ADDR, AK09918_HXL, 8)
                if len(mag_block) >= 8:
                    sample = decode_ak09918(mag_block)
                    if sample:
                        self._mag = sample
                        mag_valid = True
        except OSError as e:
            print('Sense HAT (C) read failed', e)
            return False

        # Keep correcting yaw with the last good field between 100 Hz samples.
        have_mag = mag_valid or vector.norm(self._mag) > 0
        self._data, self._cal_accel = self.fusion.update(
            accel, gyro, self._mag, have_mag, time.monotonic(), self.settings)
        return True

    def getIMUData(self):
        return self._data

    def getAccelResiduals(self):
        if not self._data:
            return (0.0, 0.0, 0.0)
        return accel_residuals(self._cal_accel, self._data['fusionQPose'])

    def resetFusion(self):
        self.fusion.reset()

    def setSlerpPower(self, power):
        self.fusion.slerp_power = power

    def setGyroEnable(self, enable):
        self.fusion.gyro_enable = enable

    def setAccelEnable(self, enable):
        self.fusion.accel_enable = enable

    def setCompassEnable(self, enable):
        self.fusion.compass_enable = enable


def _close_bus(bus):
    close = getattr(bus, 'close', None)
    if close:
        try:
            close()
        except OSError:
            pass


def open_sense_hat():
    """Open the HAT on I2C bus 1, then bus 0. None when it is not connected."""
    try:
        import smbus
    except ImportError:
        return None
    for number in (1, 0):
        try:
            bus = smbus.SMBus(number)
        except OSError:
            continue
        try:
            addr = probe(bus)
        except Exception:
            addr = None
        if addr is None:
            _close_bus(bus)
            continue
        print('Sense HAT (C) on i2c-%d at 0x%02x' % (number, addr))
        return SenseHatIMU(bus, addr)
    return None
